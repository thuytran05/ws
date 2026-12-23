#!/usr/bin/env python3
"""Master reproducible experiment runner for Predictive FOV Cost Weight Survey.

Executes all 5 phases strictly in order without test-set leakage:
  Phase A: Mathematical & implementation equivalence verification (J_old vs J_norm)
  Phase B: Offline survey across 66 simplex + old_equiv (1,000 reproducible cases)
  Phase C: Closed-loop DEV survey (67 configs Stage 1 + 0.05 refinement Stage 2
           + sensitivity + cross-profile check on 22_10_c7 & corridor_turns)
  Phase D: Independent TEST evaluation (unseen routes/seeds, no retuning)
  Phase E: Compute latency benchmark (5,000 iterations) & safety invariants check

Outputs CSV/JSON artifacts into ./results/ for plotting and Chương 4 reporting.
Does NOT modify any production source code.
"""

import csv
import json
import math
import os
import statistics
import sys
import time
from typing import Dict, List, Tuple

import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.abspath(os.path.join(THIS_DIR, "..", ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from person_tracking.velocity_guard import GuardLimits, VelocityGuard
from cost_eval_core import (
    ClosedLoopScenario,
    NormalizedCostVelocityGuard,
    OccupancyGridMap,
    compute_old_equivalent_weights,
    generate_simplex_weights,
    run_closed_loop_episode,
)

RESULTS_DIR = os.path.join(THIS_DIR, "results")
os.makedirs(RESULTS_DIR, exist_ok=True)

MAP_22_10_YAML = "/home/ws/src/linorobot2/linorobot2_navigation/maps/22_10_c7.yaml"
MAP_CORRIDOR_YAML = "/home/ws/src/person_tracking/maps/corridor_turns.yaml"
PLACES_JSON = "/home/ws/src/airport_robot_voice/config/places.json"


def make_profile_limits(profile_name: str) -> GuardLimits:
    if profile_name == "guard_default":
        # Default GuardLimits in velocity_guard.py (vx_max=0.50, wz_max=0.40, allow_lateral_y=True for Mecanum Omni)
        return GuardLimits(
            predictive_fov_enabled=True,
            camera_hfov_deg=60.0,
            camera_x_offset=0.20,
            max_linear_x=0.50,
            max_linear_y=0.20,
            allow_lateral_y=True,
            max_angular_z=0.40,
        )
    elif profile_name == "escort_real_launch":
        # Conservative physical hardware launch in escort_navigation_real.launch.py (vx_max=0.30, wz_max=0.20)
        return GuardLimits(
            predictive_fov_enabled=True,
            camera_hfov_deg=60.0,
            camera_x_offset=0.20,
            max_linear_x=0.30,
            max_linear_y=0.20,
            allow_lateral_y=True,
            max_angular_z=0.20,
        )
    raise ValueError(f"Unknown profile: {profile_name}")


def generate_offline_cases(n_cases: int, seed: int, limits: GuardLimits) -> List[Dict]:
    """Generate diverse, reproducible offline input cases covering all Section 6.1 categories."""
    rng = np.random.default_rng(seed)
    cases = []

    # 1. Explicit edge & boundary cases (first 60 cases)
    edge_specs = [
        # V = 0 and tiny V
        {"cat": "zero_v", "vx": 0.0, "vy": 0.0, "wz": 0.20, "d": 1.5, "off": 0.20, "pvx": 0.0, "pvy": 0.0},
        {"cat": "zero_v", "vx": 0.0, "vy": 0.0, "wz": -0.20, "d": 1.2, "off": -0.35, "pvx": 0.0, "pvy": 0.0},
        {"cat": "tiny_v", "vx": 1e-5, "vy": 0.0, "wz": 0.18, "d": 1.6, "off": 0.10, "pvx": 0.0, "pvy": 0.0},
        {"cat": "tiny_v", "vx": 5e-5, "vy": 0.0, "wz": 0.15, "d": 1.4, "off": 0.40, "pvx": 0.0, "pvy": 0.0},
        {"cat": "zero_v_zero_w", "vx": 0.0, "vy": 0.0, "wz": 0.01, "d": 1.5, "off": 0.0, "pvx": 0.0, "pvy": 0.0},
        # Exact boundary soft_zone / 0.88 / 0.95 / infeasible
        {"cat": "near_055", "vx": limits.max_linear_x, "vy": 0.0, "wz": 0.12, "d": 1.5, "off": 0.55, "pvx": 0.0, "pvy": 0.0},
        {"cat": "near_088", "vx": limits.max_linear_x, "vy": 0.0, "wz": 0.20, "d": 1.3, "off": 0.87, "pvx": 0.0, "pvy": 0.0},
        {"cat": "outer_band_recover", "vx": limits.max_linear_x, "vy": 0.0, "wz": -0.10, "d": 1.5, "off": 0.91, "pvx": 0.0, "pvy": 0.0},
        {"cat": "outer_band_fail", "vx": 0.0, "vy": 0.0, "wz": limits.max_angular_z, "d": 1.2, "off": 0.93, "pvx": 0.0, "pvy": 0.0},
        {"cat": "infeasible_close", "vx": limits.max_linear_x, "vy": 0.0, "wz": 0.20, "d": 0.42, "off": 0.50, "pvx": 0.40, "pvy": 0.0},
        # Symmetry / tie-prone cases (e0=0, wz=0)
        {"cat": "tie_center", "vx": limits.max_linear_x, "vy": 0.0, "wz": 0.0, "d": 1.5, "off": 0.0, "pvx": 0.0, "pvy": 0.0},
        {"cat": "tie_sym_left", "vx": limits.max_linear_x, "vy": 0.0, "wz": 0.0, "d": 1.5, "off": -0.45, "pvx": 0.0, "pvy": 0.0},
        {"cat": "tie_sym_right", "vx": limits.max_linear_x, "vy": 0.0, "wz": 0.0, "d": 1.5, "off": 0.45, "pvx": 0.0, "pvy": 0.0},
        # Near distance boundaries (1.2, 2.0, 2.45)
        {"cat": "dist_close", "vx": limits.max_linear_x, "vy": 0.0, "wz": 0.20, "d": 0.75, "off": 0.30, "pvx": 0.20, "pvy": 0.0},
        {"cat": "dist_far", "vx": limits.max_linear_x * 0.15, "vy": 0.0, "wz": 0.20, "d": 2.45, "off": -0.60, "pvx": 0.0, "pvy": 0.0},
    ]
    cases.extend(edge_specs)

    # 2. Stratified random cases across all remaining slots
    categories = [
        "center_turn", "left_offset_turn", "right_offset_turn",
        "near_edge_left", "near_edge_right", "outer_band_recovery",
        "moving_passenger", "lateral_omni_turn", "near_distance_boundary", "pure_rotation",
    ]
    while len(cases) < n_cases:
        cat = categories[len(cases) % len(categories)]
        d = float(rng.uniform(0.75, 2.45))
        pvx = float(rng.uniform(-0.35, 0.50))
        pvy = float(rng.uniform(-0.35, 0.35))
        vx = float(rng.uniform(0.08, limits.max_linear_x))
        vy = float(rng.uniform(-limits.max_linear_y, limits.max_linear_y)) if limits.allow_lateral_y else 0.0
        wz = float(rng.uniform(-1.5 * limits.max_angular_z, 1.5 * limits.max_angular_z))

        if cat == "center_turn":
            off = float(rng.uniform(-0.10, 0.10))
            wz = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.10, limits.max_angular_z * 1.4))
        elif cat == "left_offset_turn":
            off = float(rng.uniform(-0.70, -0.15))
        elif cat == "right_offset_turn":
            off = float(rng.uniform(0.15, 0.70))
        elif cat == "near_edge_left":
            off = float(rng.uniform(-0.88, -0.70))
        elif cat == "near_edge_right":
            off = float(rng.uniform(0.70, 0.88))
        elif cat == "outer_band_recovery":
            off = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.885, 0.945))
        elif cat == "moving_passenger":
            off = float(rng.uniform(-0.80, 0.80))
            pvx = float(rng.uniform(-0.55, 0.55))
            pvy = float(rng.uniform(-0.45, 0.45))
        elif cat == "lateral_omni_turn":
            off = float(rng.uniform(-0.75, 0.75))
            vy = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.06, limits.max_linear_y)) if limits.allow_lateral_y else 0.0
        elif cat == "near_distance_boundary":
            d = float(rng.choice([rng.uniform(0.65, 1.15), rng.uniform(2.05, 2.48)]))
            off = float(rng.uniform(-0.85, 0.85))
        elif cat == "pure_rotation":
            vx = 0.0
            vy = 0.0
            off = float(rng.uniform(-0.92, 0.92))
            wz = float(rng.choice([-1.0, 1.0]) * rng.uniform(0.05, limits.max_angular_z * 1.2))
        else:
            off = float(rng.uniform(-0.85, 0.85))

        cases.append({
            "cat": cat, "vx": vx, "vy": vy, "wz": wz,
            "d": d, "off": off, "pvx": pvx, "pvy": pvy,
        })
    return cases


# ==============================================================================
# PHASE A: Equivalence & Bounds Verification
# ==============================================================================

def run_phase_a_equivalence() -> Dict:
    print("\n=== PHASE A: Equivalence & [0,1] Bounds Verification ===")
    summary = {}
    for pname in ("guard_default", "escort_real_launch"):
        limits = make_profile_limits(pname)
        w_eq = compute_old_equivalent_weights(limits.max_angular_z)
        cases = generate_offline_cases(2500, seed=202600, limits=limits)

        g_prod = VelocityGuard(limits=limits)
        g_leg = NormalizedCostVelocityGuard(limits=limits, weights=w_eq, use_legacy_cost=True)
        g_norm = NormalizedCostVelocityGuard(limits=limits, weights=w_eq, use_legacy_cost=False)

        exact_prod_match = 0
        exact_choice_match = 0
        exact_ranking_match = 0
        tie_cases = 0
        fp_diff_cases = []
        j_bounds = {"j1_min": 1e9, "j1_max": -1e9, "j2_min": 1e9, "j2_max": -1e9, "j3_min": 1e9, "j3_max": -1e9}
        total_valid_evals = 0

        a_sum = 2.0 + 5.0 * (2.0 * limits.max_angular_z) + 1.5 * 0.40

        for idx, c in enumerate(cases):
            g_prod._person_vel_base = (c["pvx"], c["pvy"])
            g_leg._person_vel_base = (c["pvx"], c["pvy"])
            g_norm._person_vel_base = (c["pvx"], c["pvy"])

            res_prod = g_prod._select_predictive_twist(c["vx"], c["wz"], c["d"], c["off"], c["vy"])
            res_leg = g_leg._select_predictive_twist(c["vx"], c["wz"], c["d"], c["off"], c["vy"])
            res_norm = g_norm._select_predictive_twist(c["vx"], c["wz"], c["d"], c["off"], c["vy"])

            if res_prod == res_leg:
                exact_prod_match += 1

            choice_same = (
                abs(res_leg[0] - res_norm[0]) < 1e-12
                and abs(res_leg[1] - res_norm[1]) < 1e-12
                and abs(res_leg[2] - res_norm[2]) < 1e-12
                and res_leg[4] == res_norm[4]
            )
            if choice_same:
                exact_choice_match += 1

            recs_l = g_leg.last_eval_debug["valid_records"]
            recs_n = g_norm.last_eval_debug["valid_records"]
            for rn in recs_n:
                total_valid_evals += 1
                for k in ("j1", "j2", "j3"):
                    j_bounds[f"{k}_min"] = min(j_bounds[f"{k}_min"], rn[k])
                    j_bounds[f"{k}_max"] = max(j_bounds[f"{k}_max"], rn[k])

            # Check affine relation and ranking
            order_l = [i for i, _ in sorted(enumerate(recs_l), key=lambda x: (round(x[1]["cost"], 12), x[0]))]
            order_n = [i for i, _ in sorted(enumerate(recs_n), key=lambda x: (round(x[1]["cost"], 12), x[0]))]
            if order_l == order_n:
                exact_ranking_match += 1

            # Detect ties among valid candidates
            if len(recs_n) >= 2:
                sc = sorted(r["cost"] for r in recs_n)
                if abs(sc[1] - sc[0]) < 1e-12:
                    tie_cases += 1

            if not choice_same:
                fp_diff_cases.append({
                    "case_idx": idx, "cat": c["cat"],
                    "legacy_choice": res_leg[:3], "legacy_reason": res_leg[4],
                    "norm_choice": res_norm[:3], "norm_reason": res_norm[4],
                    "cost_diff_scaled": abs(
                        (g_leg.last_eval_debug["selected"]["cost"] + 2.0) / a_sum
                        - g_norm.last_eval_debug["selected"]["cost"]
                    ) if g_leg.last_eval_debug["selected"] and g_norm.last_eval_debug["selected"] else None,
                })

        # Verify invalid omega_max handling
        invalid_omega_rejected = False
        try:
            NormalizedCostVelocityGuard(limits=GuardLimits(max_angular_z=0.0))
        except ValueError:
            invalid_omega_rejected = True

        summary[pname] = {
            "omega_max": limits.max_angular_z,
            "old_equiv_weights": [round(x, 6) for x in w_eq],
            "scale_factor_a_sum": round(a_sum, 4),
            "n_cases": len(cases),
            "total_valid_candidate_evals": total_valid_evals,
            "prod_vs_legacy_wrapper_exact_match": exact_prod_match,
            "legacy_vs_norm_choice_match": exact_choice_match,
            "legacy_vs_norm_ranking_match": exact_ranking_match,
            "tie_cases_detected": tie_cases,
            "fp_diff_count": len(fp_diff_cases),
            "fp_diff_examples": fp_diff_cases[:5],
            "j_bounds": {k: round(v, 6) for k, v in j_bounds.items()},
            "all_j_in_0_1": (
                j_bounds["j1_min"] >= -1e-12 and j_bounds["j1_max"] <= 1.0 + 1e-12
                and j_bounds["j2_min"] >= -1e-12 and j_bounds["j2_max"] <= 1.0 + 1e-12
                and j_bounds["j3_min"] >= -1e-12 and j_bounds["j3_max"] <= 1.0 + 1e-12
            ),
            "invalid_omega_max_rejected": invalid_omega_rejected,
        }
        print(
            f"  [{pname}] w_eq={[round(x,4) for x in w_eq]} | "
            f"prod==wrap: {exact_prod_match}/{len(cases)} | "
            f"leg==norm choice: {exact_choice_match}/{len(cases)}, rank: {exact_ranking_match}/{len(cases)} | "
            f"ties={tie_cases}, fp_diffs={len(fp_diff_cases)} | "
            f"J bounds OK={summary[pname]['all_j_in_0_1']}"
        )

    with open(os.path.join(RESULTS_DIR, "phase_a_equivalence.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    return summary


# ==============================================================================
# PHASE B: Offline Survey (66 Simplex + old_equiv = 67 configs)
# ==============================================================================

def run_phase_b_offline_survey() -> List[Dict]:
    print("\n=== PHASE B: Offline Survey (66 simplex + old_equiv = 67 configs) ===")
    limits = make_profile_limits("guard_default")
    w_eq = compute_old_equivalent_weights(limits.max_angular_z)
    cases = generate_offline_cases(1000, seed=202601, limits=limits)

    weight_list = [("simplex", w) for w in generate_simplex_weights(10)]
    weight_list.append(("old_equiv", w_eq))

    rows = []
    for tag, (w1, w2, w3) in weight_list:
        g = NormalizedCostVelocityGuard(limits=limits, weights=(w1, w2, w3))
        vx_ratios = []
        yaw_devs = []
        pred_offs = []
        j1_list, j2_list, j3_list = [], [], []
        n_valid_list = []
        wait_cnt = 0
        pass_cnt = 0
        slow_cnt = 0
        vel_viol = 0
        fov_viol = 0
        times_ms = []

        for c in cases:
            g._person_vel_base = (c["pvx"], c["pvy"])
            t0 = time.perf_counter()
            vc, vyc, wc, max_off, reason = g._select_predictive_twist(c["vx"], c["wz"], c["d"], c["off"], c["vy"])
            times_ms.append((time.perf_counter() - t0) * 1000.0)

            dbg = g.last_eval_debug
            n_valid_list.append(dbg["num_valid"])
            if reason == "ESCORT_PREDICTIVE_FOV_WAIT":
                wait_cnt += 1
            else:
                if reason == "ESCORT_PREDICTIVE_PASS":
                    pass_cnt += 1
                else:
                    slow_cnt += 1
                sel = dbg["selected"]
                vx_ratios.append(1.0 - sel["j1"])
                yaw_devs.append(abs(wc - dbg["w_nav"]))
                pred_offs.append(max_off)
                j1_list.append(sel["j1"])
                j2_list.append(sel["j2"])
                j3_list.append(sel["j3"])
                if vc < -1e-6 or vc > limits.max_linear_x + 1e-6 or abs(wc) > limits.max_angular_z + 1e-6:
                    vel_viol += 1
                lim_chk = 0.95 if dbg["in_outer_band"] else limits.predictive_fov_limit
                if max_off > lim_chk + 1e-6:
                    fov_viol += 1

        po = np.array(pred_offs) if pred_offs else np.array([0.0])
        tm = np.array(times_ms)
        rows.append({
            "config_id": f"W_{int(round(w1*100)):02d}_{int(round(w2*100)):02d}_{int(round(w3*100)):02d}" if tag == "simplex" else "OLD_EQUIV",
            "tag": tag,
            "w1": round(w1, 6), "w2": round(w2, 6), "w3": round(w3, 6),
            "n_cases": len(cases),
            "pass_rate": round(pass_cnt / len(cases), 4),
            "slow_rate": round(slow_cnt / len(cases), 4),
            "wait_rate": round(wait_cnt / len(cases), 4),
            "mean_vx_ratio": round(float(np.mean(vx_ratios)), 4),
            "mean_yaw_dev_rads": round(float(np.mean(yaw_devs)), 5),
            "mean_pred_max_off": round(float(np.mean(po)), 4),
            "p95_pred_max_off": round(float(np.percentile(po, 95)), 4),
            "max_pred_max_off": round(float(np.max(po)), 4),
            "mean_j1": round(float(np.mean(j1_list)), 4),
            "mean_j2": round(float(np.mean(j2_list)), 4),
            "mean_j3": round(float(np.mean(j3_list)), 4),
            "mean_valid_candidates": round(float(np.mean(n_valid_list)), 2),
            "compute_ms_mean": round(float(np.mean(tm)), 4),
            "compute_ms_p95": round(float(np.percentile(tm, 95)), 4),
            "vel_violations": vel_viol,
            "fov_violations": fov_viol,
        })

    csv_path = os.path.join(RESULTS_DIR, "phase_b_offline_67.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(f"  Saved {len(rows)} offline configs -> {csv_path}")
    return rows


# ==============================================================================
# Scenario Builders (DEV vs TEST — Strictly Disjoint)
# ==============================================================================

def build_dev_scenarios(places: Dict) -> List[ClosedLoopScenario]:
    """12 DEV scenario types (16 episodes total with 3 noise seeds for noisy scenarios).
    Covers straight, left 90, right 90, multi-turn, slow passenger, sudden stop,
    lateral swerve, near-edge start, move-while-turn, and noisy sensor/odom."""
    P = lambda k: (places[k]["x"], places[k]["y"])
    devs = [
        ClosedLoopScenario(
            "dev_01_straight_22_10", "dev", "22_10_c7",
            "Thẳng trên hành lang chính 22_10_c7 (toilet_1 -> gate_b2)",
            P("toilet_1"), P("gate_b2"), passenger_behavior="follow", passenger_speed=0.40, max_time_sec=95.0, seed=11,
        ),
        ClosedLoopScenario(
            "dev_02_left90_22_10", "dev", "22_10_c7",
            "Rẽ trái vào nhánh trên 22_10_c7 (toilet_1 -> gate_b1)",
            P("toilet_1"), P("gate_b1"), passenger_behavior="follow", passenger_speed=0.40, max_time_sec=75.0, seed=12,
        ),
        ClosedLoopScenario(
            "dev_03_right90_22_10", "dev", "22_10_c7",
            "Rẽ phải 90 độ xuống nhánh lab 22_10_c7 (gate_b2 -> checkin)",
            P("gate_b2"), P("checkin"), passenger_behavior="follow", passenger_speed=0.40, max_time_sec=110.0, seed=13,
        ),
        ClosedLoopScenario(
            "dev_04_multiturn_22_10", "dev", "22_10_c7",
            "Rẽ liên tiếp ~189 độ trên 22_10_c7 (food_court -> baggage)",
            P("food_court"), P("baggage"), passenger_behavior="follow", passenger_speed=0.40, max_time_sec=95.0, seed=14,
        ),
        ClosedLoopScenario(
            "dev_05_slow_passenger", "dev", "22_10_c7",
            "Khách đi chậm (0.19 m/s < robot 0.30 m/s) trên rẽ trái (toilet_1 -> gate_b1)",
            P("toilet_1"), P("gate_b1"), passenger_behavior="slow", passenger_speed=0.19, max_time_sec=95.0, seed=15,
        ),
        ClosedLoopScenario(
            "dev_06_sudden_stop", "dev", "22_10_c7",
            "Khách dừng đột ngột 2.5 s khi chuẩn bị rẽ (toilet_2 -> food_court)",
            P("toilet_2"), P("food_court"), passenger_behavior="sudden_stop", passenger_speed=0.42,
            stop_window_sec=(10.0, 12.5), max_time_sec=85.0, seed=16,
        ),
        ClosedLoopScenario(
            "dev_07_lateral_swerve", "dev", "22_10_c7",
            "Khách đổi hướng lắc ngang trên hành lang chính (toilet_1 -> gate_b2)",
            P("toilet_1"), P("gate_b2"), passenger_behavior="lateral_swerve", passenger_speed=0.42,
            swerve_amp_m=0.45, swerve_freq_hz=0.14, max_time_sec=95.0, seed=17,
        ),
        ClosedLoopScenario(
            "dev_08_near_edge_left90_sim", "dev", "corridor_turns",
            "Hành lang chữ T mô phỏng rẽ trái 90°, khách xuất phát gần mép phải (e0=+0.62)",
            (0.0, 0.0), (5.7, 5.2), start_yaw=0.0, passenger_behavior="follow", passenger_speed=0.42,
            init_offset_norm=0.62, max_time_sec=85.0, seed=18,
        ),
        ClosedLoopScenario(
            "dev_09_offcenter_right90_sim", "dev", "corridor_turns",
            "Hành lang chữ T mô phỏng rẽ phải 90°, khách lệch tâm trái (e0=-0.45)",
            (0.0, 0.0), (5.7, -5.2), start_yaw=0.0, passenger_behavior="follow", passenger_speed=0.42,
            init_offset_norm=-0.45, max_time_sec=85.0, seed=19,
        ),
        ClosedLoopScenario(
            "dev_10_move_while_turn", "dev", "22_10_c7",
            "Khách vừa di chuyển vừa lệch ngang khi robot quay (toilet_2 -> baggage)",
            P("toilet_2"), P("baggage"), passenger_behavior="move_while_turn", passenger_speed=0.40,
            max_time_sec=115.0, seed=20,
        ),
    ]
    for s in (101, 102, 103):
        devs.append(ClosedLoopScenario(
            f"dev_11_noisy_left_s{s}", "dev", "22_10_c7",
            f"Rẽ trái 22_10_c7 có nhiễu camera/odom (seed={s})",
            P("toilet_1"), P("gate_b1"), passenger_behavior="follow", passenger_speed=0.38,
            noise_depth_std=0.04, noise_offset_std=0.03, noise_odom_v_std=0.02, noise_odom_w_std=0.03,
            max_time_sec=80.0, seed=s,
        ))
        devs.append(ClosedLoopScenario(
            f"dev_12_noisy_right_s{s}", "dev", "22_10_c7",
            f"Rẽ phải 90° 22_10_c7 có nhiễu camera/odom (seed={s})",
            P("gate_b2"), P("checkin"), passenger_behavior="follow", passenger_speed=0.38,
            noise_depth_std=0.04, noise_offset_std=0.03, noise_odom_v_std=0.02, noise_odom_w_std=0.03,
            max_time_sec=115.0, seed=s + 1000,
        ))
    return devs


def build_test_scenarios(places: Dict) -> List[ClosedLoopScenario]:
    """8 INDEPENDENT TEST scenario types (16 episodes total with 5 noise seeds for noisy scenarios).
    Uses unseen routes/directions/perturbations/seeds — NEVER inspected during weight selection."""
    P = lambda k: (places[k]["x"], places[k]["y"])
    tests = [
        ClosedLoopScenario(
            "test_01_straight_security", "test", "22_10_c7",
            "Độc lập: Hành lang đông (gate_b2 -> security) khách lệch nhẹ",
            P("gate_b2"), P("security"), passenger_behavior="follow", passenger_speed=0.38,
            init_offset_norm=0.32, max_time_sec=95.0, seed=31,
        ),
        ClosedLoopScenario(
            "test_02_multiturn_long", "test", "22_10_c7",
            "Độc lập: Rẽ liên tiếp dài 26 m (gate_b1 -> checkin)",
            P("gate_b1"), P("checkin"), passenger_behavior="follow", passenger_speed=0.40,
            max_time_sec=145.0, seed=32,
        ),
        ClosedLoopScenario(
            "test_03_slow_west_turn", "test", "22_10_c7",
            "Độc lập: Tuyến tây 25.6 m rẽ phải (info_desk -> food_court), khách chậm 0.20 m/s",
            P("info_desk"), P("food_court"), passenger_behavior="slow", passenger_speed=0.20,
            max_time_sec=165.0, seed=33,
        ),
        ClosedLoopScenario(
            "test_04_sudden_stop_turn_sim", "test", "corridor_turns",
            "Độc lập: Hành lang chữ T rẽ trái 90°, khách dừng đột ngột 2.0 s ngay trước cua",
            (0.0, 0.0), (5.7, 5.2), start_yaw=0.0, passenger_behavior="sudden_stop", passenger_speed=0.42,
            stop_window_sec=(12.0, 14.0), max_time_sec=85.0, seed=34,
        ),
        ClosedLoopScenario(
            "test_05_near_edge_right_sim", "test", "corridor_turns",
            "Độc lập: Hành lang chữ T rẽ phải 90°, khách xuất phát sát mép trái (e0=-0.68)",
            (0.0, 0.0), (5.7, -5.2), start_yaw=0.0, passenger_behavior="follow", passenger_speed=0.42,
            init_offset_norm=-0.68, max_time_sec=85.0, seed=35,
        ),
        ClosedLoopScenario(
            "test_06_zigzag_main", "test", "22_10_c7",
            "Độc lập: Hành khách lắc ngang liên tục trên (info_desk -> toilet_1)",
            P("info_desk"), P("toilet_1"), passenger_behavior="zigzag", passenger_speed=0.42,
            swerve_amp_m=0.42, swerve_freq_hz=0.18, max_time_sec=90.0, seed=36,
        ),
    ]
    for s in (201, 202, 203, 204, 205):
        tests.append(ClosedLoopScenario(
            f"test_07_noisy_multiturn_s{s}", "test", "22_10_c7",
            f"Độc lập: Rẽ liên tiếp food_court -> baggage, nhiễu mạnh + drop 2% frame (seed={s})",
            P("food_court"), P("baggage"), passenger_behavior="follow", passenger_speed=0.38,
            noise_depth_std=0.05, noise_offset_std=0.035, noise_odom_v_std=0.025, noise_odom_w_std=0.035,
            frame_drop_prob=0.02, max_time_sec=100.0, seed=s,
        ))
        tests.append(ClosedLoopScenario(
            f"test_08_noisy_slow_right_s{s}", "test", "22_10_c7",
            f"Độc lập: Rẽ phải gate_b2 -> checkin, khách chậm 0.21 m/s + nhiễu (seed={s})",
            P("gate_b2"), P("checkin"), passenger_behavior="slow", passenger_speed=0.21,
            noise_depth_std=0.045, noise_offset_std=0.03, noise_odom_v_std=0.02, noise_odom_w_std=0.03,
            max_time_sec=130.0, seed=s + 2000,
        ))
    return tests


def aggregate_episodes(
    config_id: str, tag: str, weights: Tuple[float, float, float], eps: List[Dict]
) -> Dict:
    n = len(eps)
    succ_eps = [e for e in eps if e["succeeded"]]
    fail_eps = [e for e in eps if not e["succeeded"]]
    n_succ = len(succ_eps)

    return {
        "config_id": config_id,
        "tag": tag,
        "w1": round(weights[0], 6),
        "w2": round(weights[1], 6),
        "w3": round(weights[2], 6),
        "n_episodes": n,
        "n_succeeded": n_succ,
        "n_failed": len(fail_eps),
        "completion_rate": round(n_succ / max(1, n), 4),
        "mean_completion_time_succ_s": round(float(np.mean([e["completion_time_s"] for e in succ_eps])), 3) if succ_eps else float("nan"),
        "mean_all_time_s": round(float(np.mean([e["completion_time_s"] for e in eps])), 3),
        "mean_dist_traveled_m": round(float(np.mean([e["dist_traveled_m"] for e in eps])), 3),
        "mean_in_fov_ratio": round(float(np.mean([e["in_fov_ratio"] for e in eps])), 6),
        "total_out_of_fov_events": int(sum(e["out_of_fov_events"] for e in eps)),
        "mean_out_of_fov_time_s": round(float(np.mean([e["out_of_fov_time_s"] for e in eps])), 4),
        "mean_abs_offset": round(float(np.mean([e["mean_abs_offset"] for e in eps])), 5),
        "max_abs_offset": round(float(np.max([e["max_abs_offset"] for e in eps])), 5),
        "mean_p95_abs_offset": round(float(np.mean([e["p95_abs_offset"] for e in eps])), 5),
        "mean_recovery_time_s": round(float(np.mean([e["mean_recovery_time_s"] for e in eps if e["mean_recovery_time_s"] > 0])), 4) if any(e["mean_recovery_time_s"] > 0 for e in eps) else 0.0,
        "mean_vx_mps": round(float(np.mean([e["mean_vx_mps"] for e in eps])), 5),
        "mean_stop_events": round(float(np.mean([e["stop_events"] for e in eps])), 3),
        "mean_stop_time_s": round(float(np.mean([e["stop_time_s"] for e in eps])), 3),
        "mean_yaw_dev_rads": round(float(np.mean([e["mean_yaw_dev_rads"] for e in eps])), 5),
        "mean_vx_dev_mps": round(float(np.mean([e["mean_vx_dev_mps"] for e in eps])), 5),
        "mean_dv_step": round(float(np.mean([e["mean_dv_step"] for e in eps])), 5),
        "mean_dw_step": round(float(np.mean([e["mean_dw_step"] for e in eps])), 5),
        "total_vel_violations": int(sum(e["vel_limit_violations"] for e in eps)),
        "total_fov_violations": int(sum(e["fov_constraint_violations"] for e in eps)),
        "total_collisions": int(sum(e["collision_count"] for e in eps)),
        "failed_scenarios": ";".join(f"{e['scenario_id']}:{e['terminal_status']}" for e in fail_eps),
    }


def compute_pareto_flags(rows: List[Dict]) -> List[bool]:
    """Identify non-dominated configs wrt:
    maximize completion_rate, maximize mean_in_fov_ratio,
    minimize mean_completion_time_succ_s, minimize mean_p95_abs_offset,
    minimize mean_stop_time_s, minimize mean_yaw_dev_rads."""
    safe_idx = [
        i for i, r in enumerate(rows)
        if r["total_vel_violations"] == 0 and r["total_fov_violations"] == 0 and r["total_collisions"] == 0
        and not math.isnan(r["mean_completion_time_succ_s"])
    ]
    is_pareto = [False] * len(rows)

    def vec(r):
        # All minimized
        return (
            -r["completion_rate"],
            -r["mean_in_fov_ratio"],
            r["mean_completion_time_succ_s"],
            r["mean_p95_abs_offset"],
            r["mean_stop_time_s"],
            r["mean_yaw_dev_rads"],
        )

    vecs = {i: vec(rows[i]) for i in safe_idx}
    for i in safe_idx:
        vi = vecs[i]
        dominated = False
        for j in safe_idx:
            if i == j:
                continue
            vj = vecs[j]
            if all(vj[k] <= vi[k] + 1e-9 for k in range(len(vi))) and any(vj[k] < vi[k] - 1e-9 for k in range(len(vi))):
                dominated = True
                break
        if not dominated:
            is_pareto[i] = True
    return is_pareto


def select_balanced_config_on_dev(rows: List[Dict]) -> Tuple[Dict, List[Dict]]:
    """Apply pre-registered selection rule strictly on DEV results (no TEST leakage)."""
    eligible = [
        r for r in rows
        if r["total_vel_violations"] == 0
        and r["total_fov_violations"] == 0
        and r["total_collisions"] == 0
        and r["completion_rate"] >= 0.90
        and r["mean_in_fov_ratio"] >= 0.95
        and r["mean_out_of_fov_time_s"] <= 0.50
        and not math.isnan(r["mean_completion_time_succ_s"])
    ]
    if not eligible:
        eligible = [
            r for r in rows
            if r["total_vel_violations"] == 0 and r["total_fov_violations"] == 0
            and not math.isnan(r["mean_completion_time_succ_s"])
        ]

    # Normalize each objective to [0, 1] over eligible set (0 = best / utopia, 1 = worst)
    metrics = [
        ("completion_rate", True),
        ("mean_in_fov_ratio", True),
        ("mean_p95_abs_offset", False),
        ("mean_completion_time_succ_s", False),
        ("mean_stop_time_s", False),
        ("mean_yaw_dev_rads", False),
    ]
    bounds = {}
    for m, hi_best in metrics:
        vals = [r[m] for r in eligible]
        bounds[m] = (min(vals), max(vals), hi_best)

    scored = []
    for r in eligible:
        sq_dist = 0.0
        comp = {}
        for m, hi_best in metrics:
            lo, hi, _ = bounds[m]
            span = hi - lo
            if span < 1e-12:
                norm = 0.0
            else:
                norm = ((hi - r[m]) / span) if hi_best else ((r[m] - lo) / span)
            comp[m] = round(norm, 4)
            sq_dist += norm * norm
        # Equal-weight Euclidean compromise distance to DEV utopia point (no pre-bias toward any objective)
        d_utopia = math.sqrt(sq_dist / len(metrics))
        r_copy = dict(r)
        r_copy["utopia_dist"] = round(d_utopia, 5)
        r_copy["norm_components"] = comp
        scored.append(r_copy)

    scored.sort(key=lambda x: (x["utopia_dist"], -x["completion_rate"], -x["mean_in_fov_ratio"], x["mean_completion_time_succ_s"]))
    return scored[0], scored


# ==============================================================================
# PHASE C: Closed-Loop DEV Survey (Stage 1 + Stage 2 Refinement + Sensitivity)
# ==============================================================================

def run_phase_c_dev_survey(maps: Dict[str, OccupancyGridMap], places: Dict) -> Dict:
    print("\n=== PHASE C: Closed-Loop DEV Survey (Stage 1: 67 configs + Stage 2: 0.05 refinement) ===")
    limits = make_profile_limits("guard_default")
    w_eq = compute_old_equivalent_weights(limits.max_angular_z)
    dev_scenarios = build_dev_scenarios(places)
    print(f"  DEV scenarios: {len(dev_scenarios)} episodes (across 12 scenario types)")

    weight_list = [("simplex", w) for w in generate_simplex_weights(10)]
    weight_list.append(("old_equiv", w_eq))

    stage1_rows = []
    t_s1 = time.perf_counter()
    for idx, (tag, w) in enumerate(weight_list):
        cid = f"W_{int(round(w[0]*100)):02d}_{int(round(w[1]*100)):02d}_{int(round(w[2]*100)):02d}" if tag == "simplex" else "OLD_EQUIV"
        eps = [
            run_closed_loop_episode(sc, maps[sc.map_name], limits, w, use_legacy_cost=False)
            for sc in dev_scenarios
        ]
        stage1_rows.append(aggregate_episodes(cid, tag, w, eps))
        if (idx + 1) % 15 == 0 or (idx + 1) == len(weight_list):
            print(f"    Stage 1 progress: {idx + 1}/{len(weight_list)} ({time.perf_counter() - t_s1:.1f}s)")

    pareto_flags = compute_pareto_flags(stage1_rows)
    for r, pf in zip(stage1_rows, pareto_flags):
        r["is_pareto"] = pf

    s1_csv = os.path.join(RESULTS_DIR, "phase_c_dev_stage1_67.csv")
    with open(s1_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(stage1_rows[0].keys()))
        writer.writeheader()
        writer.writerows(stage1_rows)

    best_s1, ranked_s1 = select_balanced_config_on_dev(stage1_rows)
    print(f"  Stage 1 top balanced on DEV: {best_s1['config_id']} w=({best_s1['w1']},{best_s1['w2']},{best_s1['w3']}) "
          f"comp={best_s1['completion_rate']:.2%}, fov={best_s1['mean_in_fov_ratio']:.4f}, "
          f"t={best_s1['mean_completion_time_succ_s']:.2f}s, p95_e={best_s1['mean_p95_abs_offset']:.4f}, utopia={best_s1['utopia_dist']:.4f}")
    print(f"  Stage 1 Pareto count: {sum(pareto_flags)}/{len(stage1_rows)}")

    # Stage 2: Refine at step=0.05 around ALL top-8 ranked DEV regions + distinct Pareto leaders
    seed_centers = []
    for r in ranked_s1[:6]:
        seed_centers.append((r["w1"], r["w2"], r["w3"]))
    # Also include distinct objective leaders among eligible configs (not just near old_equiv!)
    eligible_s1 = [r for r in stage1_rows if r["completion_rate"] >= 0.90 and r["mean_in_fov_ratio"] >= 0.95]
    if eligible_s1:
        for key_fn in (
            lambda r: -r["mean_in_fov_ratio"],
            lambda r: r["mean_p95_abs_offset"],
            lambda r: r["mean_completion_time_succ_s"],
            lambda r: r["mean_yaw_dev_rads"],
        ):
            leader = min(eligible_s1, key=key_fn)
            seed_centers.append((leader["w1"], leader["w2"], leader["w3"]))

    existing_s1_set = {(round(r["w1"], 4), round(r["w2"], 4), round(r["w3"], 4)) for r in stage1_rows}
    refine_weights = set()
    all_005 = generate_simplex_weights(20)
    for w in all_005:
        wt = (round(w[0], 4), round(w[1], 4), round(w[2], 4))
        if wt in existing_s1_set:
            continue
        # Within L1 distance <= 0.10 of any promising center
        if any(abs(wt[0] - c[0]) + abs(wt[1] - c[1]) + abs(wt[2] - c[2]) <= 0.105 for c in seed_centers):
            refine_weights.add(wt)

    refine_list = sorted(refine_weights)
    print(f"  Stage 2: Evaluating {len(refine_list)} refined (step=0.05) configs around promising DEV regions...")
    stage2_rows = []
    t_s2 = time.perf_counter()
    for idx, w in enumerate(refine_list):
        cid = f"R_{int(round(w[0]*100)):02d}_{int(round(w[1]*100)):02d}_{int(round(w[2]*100)):02d}"
        eps = [
            run_closed_loop_episode(sc, maps[sc.map_name], limits, w, use_legacy_cost=False)
            for sc in dev_scenarios
        ]
        stage2_rows.append(aggregate_episodes(cid, "refine_005", w, eps))
    print(f"    Stage 2 done ({time.perf_counter() - t_s2:.1f}s)")

    combined_dev = stage1_rows + stage2_rows
    p_comb = compute_pareto_flags(combined_dev)
    for r, pf in zip(combined_dev, p_comb):
        r["is_pareto"] = pf

    best_final, ranked_final = select_balanced_config_on_dev(combined_dev)
    s2_csv = os.path.join(RESULTS_DIR, "phase_c_dev_stage2_refine.csv")
    if stage2_rows:
        with open(s2_csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(stage2_rows[0].keys()))
            writer.writeheader()
            writer.writerows(stage2_rows)

    # Sensitivity around proposed config (neighbors within L1 <= 0.10)
    wp = (best_final["w1"], best_final["w2"], best_final["w3"])
    neighbors = [
        r for r in combined_dev
        if 0.0 < (abs(r["w1"] - wp[0]) + abs(r["w2"] - wp[1]) + abs(r["w3"] - wp[2])) <= 0.105
    ]

    # Cross-profile verification on Conservative Launch Profile (escort_navigation_real.launch.py: vx_max=0.30, wz_max=0.20)
    sec_limits = make_profile_limits("escort_real_launch")
    sec_w_eq = compute_old_equivalent_weights(sec_limits.max_angular_z)
    cross_profile = {}
    for label, w_cand in [("proposed", wp), ("old_equiv_real_launch", sec_w_eq), ("old_equiv_guard_default", w_eq)]:
        eps_sec = [
            run_closed_loop_episode(sc, maps[sc.map_name], sec_limits, w_cand, use_legacy_cost=False)
            for sc in dev_scenarios
        ]
        cross_profile[label] = aggregate_episodes(f"REAL_{label}", "escort_real_launch", w_cand, eps_sec)

    print(
        f"  FINAL SELECTED ON DEV (pre-registered rule): {best_final['config_id']} "
        f"w=({best_final['w1']}, {best_final['w2']}, {best_final['w3']}) | "
        f"comp={best_final['completion_rate']:.2%}, fov={best_final['mean_in_fov_ratio']:.4f}, "
        f"t={best_final['mean_completion_time_succ_s']:.2f}s, p95_e={best_final['mean_p95_abs_offset']:.4f}, "
        f"stop_t={best_final['mean_stop_time_s']:.2f}s, yaw_dev={best_final['mean_yaw_dev_rads']:.4f}"
    )

    return {
        "stage1_rows": stage1_rows,
        "stage2_rows": stage2_rows,
        "combined_dev": combined_dev,
        "selected": best_final,
        "top10_dev": ranked_final[:10],
        "neighbors": neighbors,
        "cross_profile_dev": cross_profile,
        "old_equiv_dev": next(r for r in stage1_rows if r["config_id"] == "OLD_EQUIV"),
    }


# ==============================================================================
# PHASE D: Independent Evaluation on TEST Set (No Retuning!)
# ==============================================================================

def run_phase_d_independent_test(
    maps: Dict[str, OccupancyGridMap], places: Dict, dev_out: Dict
) -> Dict:
    print("\n=== PHASE D: Independent Evaluation on Unseen TEST Set ===")
    limits = make_profile_limits("guard_default")
    w_eq = compute_old_equivalent_weights(limits.max_angular_z)
    sel = dev_out["selected"]
    w_prop = (sel["w1"], sel["w2"], sel["w3"])

    test_scenarios = build_test_scenarios(places)
    print(f"  TEST scenarios: {len(test_scenarios)} episodes (8 unseen scenario types, 5 noise seeds)")

    eval_configs = [
        ("PROPOSED", "proposed", w_prop, False),
        ("OLD_EQUIV", "old_equiv", w_eq, False),
        ("LEGACY_DIRECT", "legacy_direct", w_eq, True),
        ("ONLY_W1_100_0_0", "ablation", (1.0, 0.0, 0.0), False),
        ("ONLY_W2_0_100_0", "ablation", (0.0, 1.0, 0.0), False),
        ("ONLY_W3_0_0_100", "ablation", (0.0, 0.0, 1.0), False),
        ("NO_W1_0_50_50", "ablation", (0.0, 0.5, 0.5), False),
        ("NO_W2_50_0_50", "ablation", (0.5, 0.0, 0.5), False),
        ("NO_W3_50_50_0", "ablation", (0.5, 0.5, 0.0), False),
    ]

    test_rows = []
    per_episode_details = {}
    for cid, tag, w, use_leg in eval_configs:
        eps = [
            run_closed_loop_episode(sc, maps[sc.map_name], limits, w, use_legacy_cost=use_leg)
            for sc in test_scenarios
        ]
        agg = aggregate_episodes(cid, tag, w, eps)
        test_rows.append(agg)
        per_episode_details[cid] = eps
        print(
            f"  [TEST] {cid:16s} w=({w[0]:.3f},{w[1]:.3f},{w[2]:.3f}) | "
            f"comp={agg['completion_rate']:.2%} ({agg['n_succeeded']}/{agg['n_episodes']}), "
            f"fov={agg['mean_in_fov_ratio']:.4f}, out_t={agg['mean_out_of_fov_time_s']:.3f}s, "
            f"t_succ={agg['mean_completion_time_succ_s']:.2f}s, p95_e={agg['mean_p95_abs_offset']:.4f}, "
            f"stop_t={agg['mean_stop_time_s']:.2f}s, yaw_dev={agg['mean_yaw_dev_rads']:.4f}"
        )

    # Also record detailed time-series traces on representative turning scenario for plotting Fig 6, 7, 8
    trace_sc = next(sc for sc in test_scenarios if sc.scenario_id == "test_04_sudden_stop_turn_sim")
    trace_sc_real = next(sc for sc in test_scenarios if sc.scenario_id == "test_02_multiturn_long")
    traces = {}
    for label, w_cand in [
        ("PROPOSED", w_prop),
        ("OLD_EQUIV", w_eq),
        ("ONLY_W1", (1.0, 0.0, 0.0)),
        ("ONLY_W3", (0.0, 0.0, 1.0)),
    ]:
        traces[f"turn_sim_{label}"] = run_closed_loop_episode(
            trace_sc, maps[trace_sc.map_name], limits, w_cand, record_trace=True
        )
        traces[f"multiturn_22_10_{label}"] = run_closed_loop_episode(
            trace_sc_real, maps[trace_sc_real.map_name], limits, w_cand, record_trace=True
        )

    # Also cross-check proposed vs old_equiv on unseen TEST under escort_real_launch (vx=0.30, wz=0.20)
    real_limits = make_profile_limits("escort_real_launch")
    real_w_eq = compute_old_equivalent_weights(real_limits.max_angular_z)
    real_test_rows = []
    for cid, w_c, use_leg in [
        ("REAL_PROPOSED", w_prop, False),
        ("REAL_OLD_EQUIV", real_w_eq, False),
        ("REAL_LEGACY_DIRECT", real_w_eq, True),
    ]:
        eps_r = [
            run_closed_loop_episode(sc, maps[sc.map_name], real_limits, w_c, use_legacy_cost=use_leg)
            for sc in test_scenarios
        ]
        agg_r = aggregate_episodes(cid, "escort_real_launch_test", w_c, eps_r)
        real_test_rows.append(agg_r)
        print(
            f"  [TEST-REAL] {cid:18s} w=({w_c[0]:.3f},{w_c[1]:.3f},{w_c[2]:.3f}) | "
            f"comp={agg_r['completion_rate']:.2%} ({agg_r['n_succeeded']}/{agg_r['n_episodes']}), "
            f"fov={agg_r['mean_in_fov_ratio']:.4f}, t_succ={agg_r['mean_completion_time_succ_s']:.2f}s, "
            f"p95_e={agg_r['mean_p95_abs_offset']:.4f}, yaw_dev={agg_r['mean_yaw_dev_rads']:.4f}"
        )

    csv_path = os.path.join(RESULTS_DIR, "phase_d_independent_test.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(test_rows[0].keys()))
        writer.writeheader()
        writer.writerows(test_rows + real_test_rows)

    with open(os.path.join(RESULTS_DIR, "phase_d_traces.json"), "w", encoding="utf-8") as f:
        json.dump(traces, f, indent=2)
    with open(os.path.join(RESULTS_DIR, "phase_d_episodes.json"), "w", encoding="utf-8") as f:
        json.dump(per_episode_details, f, indent=2)

    return {"test_rows": test_rows, "real_test_rows": real_test_rows, "per_episode": per_episode_details}


# ==============================================================================
# PHASE E: Compute Latency Benchmark (5,000 iters) & Safety Invariants Check
# ==============================================================================

def run_phase_e_latency_and_safety(dev_out: Dict) -> Dict:
    print("\n=== PHASE E: Compute Latency Benchmark (5,000 iters) & Safety Verification ===")
    limits = make_profile_limits("guard_default")
    w_eq = compute_old_equivalent_weights(limits.max_angular_z)
    sel = dev_out["selected"]
    w_prop = (sel["w1"], sel["w2"], sel["w3"])
    cases = generate_offline_cases(5000, seed=202699, limits=limits)

    latency = {}
    raw_latencies = {}
    for label, g in [
        ("production_legacy", VelocityGuard(limits=limits)),
        ("normalized_old_equiv", NormalizedCostVelocityGuard(limits=limits, weights=w_eq)),
        ("normalized_proposed", NormalizedCostVelocityGuard(limits=limits, weights=w_prop)),
    ]:
        times_ms = []
        for c in cases:
            g._person_vel_base = (c["pvx"], c["pvy"])
            t0 = time.perf_counter()
            g._select_predictive_twist(c["vx"], c["wz"], c["d"], c["off"], c["vy"])
            times_ms.append((time.perf_counter() - t0) * 1000.0)
        arr = np.array(times_ms)
        latency[label] = {
            "n_iters": len(times_ms),
            "mean_ms": round(float(np.mean(arr)), 4),
            "median_ms": round(float(np.median(arr)), 4),
            "p95_ms": round(float(np.percentile(arr, 95)), 4),
            "p99_ms": round(float(np.percentile(arr, 99)), 4),
            "max_ms": round(float(np.max(arr)), 4),
            "over_50ms_count": int(np.sum(arr > 50.0)),
        }
        raw_latencies[label] = [round(x, 5) for x in times_ms]
        print(
            f"  [{label:22s}] mean={latency[label]['mean_ms']:.4f}ms, med={latency[label]['median_ms']:.4f}ms, "
            f"p95={latency[label]['p95_ms']:.4f}ms, p99={latency[label]['p99_ms']:.4f}ms, "
            f"max={latency[label]['max_ms']:.4f}ms, >50ms={latency[label]['over_50ms_count']}"
        )

    # Safety checks on NormalizedCostVelocityGuard(proposed)
    g_safe = NormalizedCostVelocityGuard(limits=limits, weights=w_prop)
    t = 500.0
    sess_ok = {
        "schema_version": "1.0", "stamp": {"sec": 1, "nanosec": 0}, "state": "NAVIGATING",
        "locked": True, "session_id": "s1", "person_track_id": 1, "person_distance_m": 1.5,
        "depth_proven": True, "position_valid": True, "obs_fresh": True,
        "source_session_id": "src1", "goal_attempt_id": "a1", "mission_id": "m1",
    }
    obs_ok = {
        "schema_version": "1.0", "stamp": {"sec": 1, "nanosec": 0}, "source_session_id": "src1",
        "camera_ready": True, "candidates": [{
            "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "torso_depth_m": 1.5,
            "depth_valid": True, "position_valid": True, "center_offset_x_norm": 0.1, "near_edge": False,
        }],
    }
    g_safe.update_session_state(sess_ok, now_mono=t)
    g_safe.update_observation(obs_ok, now_mono=t)
    g_safe.process_velocity(now_mono=t + 0.01)  # opens gate

    # 1. Camera not ready -> zero
    obs_bad_cam = dict(obs_ok, stamp={"sec": 1, "nanosec": 50_000_000}, camera_ready=False)
    g_safe.update_observation(obs_bad_cam, now_mono=t + 0.05)
    g_safe.update_cmd_vel(0.25, 0.0, 0.10, now_mono=t + 0.06)
    v_cam = g_safe.process_velocity(now_mono=t + 0.07)

    # 2. Recover + Distance >= 2.5m stop & hysteresis resume <= 2.2m
    g_d = NormalizedCostVelocityGuard(limits=limits, weights=w_prop)
    g_d.update_session_state(sess_ok, now_mono=t)
    g_d.update_observation(obs_ok, now_mono=t)
    g_d.process_velocity(now_mono=t + 0.01)
    sess_far = dict(sess_ok, stamp={"sec": 1, "nanosec": 50_000_000}, person_distance_m=2.55)
    obs_far = dict(obs_ok, stamp={"sec": 1, "nanosec": 50_000_000}, candidates=[dict(obs_ok["candidates"][0], torso_depth_m=2.55)])
    g_d.update_session_state(sess_far, now_mono=t + 0.05)
    g_d.update_observation(obs_far, now_mono=t + 0.05)
    g_d.update_cmd_vel(0.25, 0.0, 0.10, now_mono=t + 0.06)
    v_far = g_d.process_velocity(now_mono=t + 0.07)
    # 2.35m stays latched
    sess_mid = dict(sess_ok, stamp={"sec": 1, "nanosec": 100_000_000}, person_distance_m=2.35)
    obs_mid = dict(obs_ok, stamp={"sec": 1, "nanosec": 100_000_000}, candidates=[dict(obs_ok["candidates"][0], torso_depth_m=2.35)])
    g_d.update_session_state(sess_mid, now_mono=t + 0.10)
    g_d.update_observation(obs_mid, now_mono=t + 0.10)
    g_d.update_cmd_vel(0.25, 0.0, 0.10, now_mono=t + 0.11)
    v_latched = g_d.process_velocity(now_mono=t + 0.12)
    # 2.15m resumes
    sess_res = dict(sess_ok, stamp={"sec": 1, "nanosec": 150_000_000}, person_distance_m=2.15)
    obs_res = dict(obs_ok, stamp={"sec": 1, "nanosec": 150_000_000}, candidates=[dict(obs_ok["candidates"][0], torso_depth_m=2.15)])
    g_d.update_session_state(sess_res, now_mono=t + 0.15)
    g_d.update_observation(obs_res, now_mono=t + 0.15)
    g_d.update_cmd_vel(0.25, 0.0, 0.10, now_mono=t + 0.16)
    v_resumed = g_d.process_velocity(now_mono=t + 0.17)

    # 3. Observation timeout > 0.40s -> zero
    v_obs_timeout = g_d.process_velocity(now_mono=t + 0.70)

    # 4. Infeasible predictive FOV -> WAIT zero
    v_wait = g_d._select_predictive_twist(0.0, 0.20, 1.2, 0.93, 0.0)

    safety = {
        "camera_not_ready_zero": (v_cam[:3] == (0.0, 0.0, 0.0)),
        "distance_255_stop_zero": (v_far[:3] == (0.0, 0.0, 0.0) and v_far[3] == "DISTANCE_EXCEEDED_STOP"),
        "distance_235_stays_latched": (v_latched[:3] == (0.0, 0.0, 0.0) and v_latched[3] == "DISTANCE_STOP_LATCHED"),
        "distance_215_resumes": (v_resumed[0] > 0.0 and v_resumed[3].startswith("ESCORT_")),
        "obs_timeout_zero": (v_obs_timeout[:3] == (0.0, 0.0, 0.0)),
        "infeasible_fov_wait_zero": (v_wait[:3] == (0.0, 0.0, 0.0) and v_wait[4] == "ESCORT_PREDICTIVE_FOV_WAIT"),
    }
    print(f"  Safety checks: {safety}")

    out = {"latency": latency, "safety": safety}
    with open(os.path.join(RESULTS_DIR, "phase_e_latency_safety.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    with open(os.path.join(RESULTS_DIR, "phase_e_latency_raw.json"), "w", encoding="utf-8") as f:
        json.dump(raw_latencies, f)
    return out


def main():
    t_all = time.perf_counter()
    with open(PLACES_JSON, "r", encoding="utf-8") as f:
        places = json.load(f)["places"]

    print("Loading occupancy maps (22_10_c7.pgm & corridor_turns.pgm)...")
    maps = {
        "22_10_c7": OccupancyGridMap(MAP_22_10_YAML),
        "corridor_turns": OccupancyGridMap(MAP_CORRIDOR_YAML),
    }

    phase_a = run_phase_a_equivalence()
    phase_b = run_phase_b_offline_survey()
    phase_c = run_phase_c_dev_survey(maps, places)
    phase_d = run_phase_d_independent_test(maps, places, phase_c)
    phase_e = run_phase_e_latency_and_safety(phase_c)

    master_summary = {
        "elapsed_sec": round(time.perf_counter() - t_all, 2),
        "phase_a_equivalence": phase_a,
        "phase_c_selected": phase_c["selected"],
        "phase_c_old_equiv_dev": phase_c["old_equiv_dev"],
        "phase_c_top10_dev": phase_c["top10_dev"],
        "phase_c_neighbors_count": len(phase_c["neighbors"]),
        "phase_c_neighbors": phase_c["neighbors"],
        "phase_c_cross_profile_dev": phase_c["cross_profile_dev"],
        "phase_d_test_rows": phase_d["test_rows"],
        "phase_d_real_test_rows": phase_d["real_test_rows"],
        "phase_e_latency_safety": phase_e,
    }
    summary_path = os.path.join(RESULTS_DIR, "master_summary.json")
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(master_summary, f, indent=2, ensure_ascii=False)
    print(f"\nALL PHASES COMPLETED in {master_summary['elapsed_sec']}s -> {summary_path}")


if __name__ == "__main__":
    main()
