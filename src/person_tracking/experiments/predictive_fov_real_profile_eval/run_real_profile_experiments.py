#!/usr/bin/env python3
"""Reproducible 4-phase runner for the supplementary real-robot profile survey
(0.30 m/s, 0.20 rad/s, 0.20 m/s, allow_lateral_y=True).

Outputs all JSON/CSV artifacts into results/ without modifying production code.
"""

from collections import Counter
import csv
import json
import math
import multiprocessing as mp
import os
import sys
import time
from typing import Dict, List, Tuple

import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.path.join(THIS_DIR, "results")
os.makedirs(RESULTS_DIR, exist_ok=True)

sys.path.insert(0, THIS_DIR)
_PRIOR_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_cost_eval"))
sys.path.insert(0, _PRIOR_DIR)

import cost_eval_core as prior_core  # noqa: E402
import run_experiments as prior_run  # noqa: E402
import real_eval_core as rcore  # noqa: E402
from person_tracking.velocity_guard import GuardLimits  # noqa: E402


def load_config() -> Dict:
    with open(os.path.join(THIS_DIR, "config.json"), "r", encoding="utf-8") as f:
        return json.load(f)


def load_maps() -> Dict[str, rcore.OccupancyGridMap]:
    return {
        "22_10_c7": rcore.OccupancyGridMap(
            "/home/ws/src/linorobot2/linorobot2_navigation/maps/22_10_c7.yaml"
        ),
        "corridor_turns": rcore.OccupancyGridMap(
            "/home/ws/src/person_tracking/maps/corridor_turns.yaml"
        ),
    }


def load_places() -> Dict:
    with open("/home/ws/src/airport_robot_voice/config/places.json", "r", encoding="utf-8") as f:
        return json.load(f)["places"]


def _xy(places: Dict, key: str) -> Tuple[float, float]:
    return (float(places[key]["x"]), float(places[key]["y"]))


def build_dev_real_scenarios(places: Dict) -> List[rcore.RealProfileScenario]:
    """14 physically meaningful scenario types (18 episodes) on real map 22_10_c7
    and corridor_turns covering all 7 required physical patterns."""
    s: List[rcore.RealProfileScenario] = [
        rcore.RealProfileScenario(
            scenario_id="rdev_01_left_22c7", split="DEV_REAL", category="left_turn",
            map_name="22_10_c7", start_xy=_xy(places, "checkin"), goal_xy=_xy(places, "gate_b2"),
            init_dist_m=1.45, init_offset_norm=0.05, passenger_behavior="follow",
            passenger_speed=0.34, seed=111,
            description="Rẽ trái 103° thực nghiệm (checkin -> gate_b2), khách bám đều",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_02_right_22c7", split="DEV_REAL", category="right_turn",
            map_name="22_10_c7", start_xy=_xy(places, "gate_b2"), goal_xy=_xy(places, "checkin"),
            init_dist_m=1.45, init_offset_norm=-0.05, passenger_behavior="follow",
            passenger_speed=0.34, seed=111,
            description="Rẽ phải 103° thực nghiệm (gate_b2 -> checkin), khách bám đều",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_03_offcenter_left_22c7", split="DEV_REAL", category="offcenter_edge",
            map_name="22_10_c7", start_xy=_xy(places, "gate_b3"), goal_xy=_xy(places, "checkin"),
            init_dist_m=1.45, init_offset_norm=-0.72, passenger_behavior="lateral_bias",
            passenger_speed=0.30, lat_bias_m=-0.26, seed=111,
            description="Khách lệch tâm gần biên ảnh (-0.72, bias -0.26m) trên tuyến rẽ trái (gate_b3 -> checkin)",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_04_offcenter_right_22c7", split="DEV_REAL", category="offcenter_edge",
            map_name="22_10_c7", start_xy=_xy(places, "checkin"), goal_xy=_xy(places, "gate_b3"),
            init_dist_m=1.45, init_offset_norm=0.74, passenger_behavior="lateral_bias",
            passenger_speed=0.30, lat_bias_m=0.26, seed=111,
            description="Khách lệch tâm gần biên ảnh (+0.74, bias +0.26m) trên tuyến rẽ phải (checkin -> gate_b3)",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_05_lateral_swerve_22c7", split="DEV_REAL", category="lateral_motion",
            map_name="22_10_c7", start_xy=_xy(places, "info_desk"), goal_xy=_xy(places, "gate_b1"),
            init_dist_m=1.45, init_offset_norm=0.20, passenger_behavior="lateral_swerve",
            passenger_speed=0.32, swerve_amp_m=0.40, swerve_freq_hz=0.14, seed=111,
            description="Khách di chuyển ngang qua lại (amp 0.40m) trên tuyến rẽ chữ S (info_desk -> gate_b1)",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_06_corridor_left_lateral", split="DEV_REAL", category="lateral_motion",
            map_name="corridor_turns", start_xy=(0.0, 0.0), goal_xy=(5.7, 4.8), start_yaw=0.0,
            init_dist_m=1.50, init_offset_norm=0.62, passenger_behavior="lateral_swerve",
            passenger_speed=0.30, swerve_amp_m=0.34, swerve_freq_hz=0.16, seed=111,
            description="Hành lang chữ T rẽ trái 90°, khách gần biên + lách ngang 0.34m",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_07_slow_thresh_22c7", split="DEV_REAL", category="slow_near_threshold",
            map_name="22_10_c7", start_xy=_xy(places, "checkin"), goal_xy=_xy(places, "security"),
            init_dist_m=1.85, init_offset_norm=-0.35, passenger_behavior="follow",
            passenger_speed=0.20, seed=111,
            description="Khách đi chậm 0.20 m/s gần ngưỡng giảm tốc khoảng cách 2.0-2.5m (checkin -> security)",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_08_consec_sturn_22c7", split="DEV_REAL", category="consecutive_turns",
            map_name="22_10_c7", start_xy=_xy(places, "food_court"), goal_xy=_xy(places, "baggage"),
            init_dist_m=1.40, init_offset_norm=0.58, passenger_behavior="lateral_bias",
            passenger_speed=0.30, lat_bias_m=0.20, seed=111,
            description="Rẽ liên tiếp 2 góc chữ S 175.6° (food_court -> baggage), khách lệch tâm",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_09_consec_sturn2_22c7", split="DEV_REAL", category="consecutive_turns",
            map_name="22_10_c7", start_xy=_xy(places, "baggage"), goal_xy=_xy(places, "toilet_2"),
            init_dist_m=1.45, init_offset_norm=-0.45, passenger_behavior="lateral_swerve",
            passenger_speed=0.28, swerve_amp_m=0.28, swerve_freq_hz=0.13, seed=111,
            description="Rẽ liên tiếp 2 góc chữ S 143.3° (baggage -> toilet_2) + khách lắc ngang",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_10_var_speed_22c7", split="DEV_REAL", category="variable_speed",
            map_name="22_10_c7", start_xy=_xy(places, "gate_b1"), goal_xy=_xy(places, "info_desk"),
            init_dist_m=1.50, init_offset_norm=0.30, passenger_behavior="var_speed",
            passenger_speed=0.28, passenger_speed_min=0.16, passenger_speed_max=0.38,
            speed_mod_freq_hz=0.09, stop_window_sec=(18.0, 21.0), seed=111,
            description="Khách thay đổi vận tốc 0.16-0.38 m/s + dừng ngắn 3s (gate_b1 -> info_desk)",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_11_corridor_right_varspeed", split="DEV_REAL", category="variable_speed",
            map_name="corridor_turns", start_xy=(0.0, 0.0), goal_xy=(5.7, -4.8), start_yaw=0.0,
            init_dist_m=1.50, init_offset_norm=-0.68, passenger_behavior="combo_swerve_var",
            passenger_speed=0.27, passenger_speed_min=0.17, passenger_speed_max=0.36,
            swerve_amp_m=0.24, swerve_freq_hz=0.15, seed=111,
            description="Hành lang chữ T rẽ phải 90°, khách lệch biên -0.68 + đổi tốc độ",
        ),
        rcore.RealProfileScenario(
            scenario_id="rdev_14_close_fast_22c7", split="DEV_REAL", category="offcenter_edge",
            map_name="22_10_c7", start_xy=_xy(places, "toilet_1"), goal_xy=_xy(places, "info_desk"),
            init_dist_m=1.15, init_offset_norm=0.65, passenger_behavior="lateral_swerve",
            passenger_speed=0.36, swerve_amp_m=0.32, swerve_freq_hz=0.16, seed=111,
            description="Khách bám gần (1.15m) đi nhanh 0.36 m/s + lách ngang (toilet_1 -> info_desk)",
        ),
    ]
    # Noisy observation + odometry + frame drops + invalid_obs (3 seeds each -> 6 episodes)
    for seed in (111, 112, 113):
        s.append(rcore.RealProfileScenario(
            scenario_id=f"rdev_12_noisy_left_s{seed}", split="DEV_REAL", category="noisy_obs_odom",
            map_name="22_10_c7", start_xy=_xy(places, "security"), goal_xy=_xy(places, "checkin"),
            init_dist_m=1.55, init_offset_norm=-0.50, passenger_behavior="lateral_swerve",
            passenger_speed=0.26, swerve_amp_m=0.28, swerve_freq_hz=0.12,
            noise_depth_std=0.06, noise_offset_std=0.045, noise_odom_v_std=0.025, noise_odom_w_std=0.025,
            frame_drop_prob=0.02, invalid_obs_prob=0.015, seed=seed,
            description=f"Rẽ trái 118° + nhiễu cảm biến/odom/rơi khung/depth lỗi (security -> checkin, seed {seed})",
        ))
        s.append(rcore.RealProfileScenario(
            scenario_id=f"rdev_13_noisy_sturn_s{seed}", split="DEV_REAL", category="noisy_obs_odom",
            map_name="22_10_c7", start_xy=_xy(places, "gate_b1"), goal_xy=_xy(places, "checkin"),
            init_dist_m=1.70, init_offset_norm=0.45, passenger_behavior="combo_swerve_var",
            passenger_speed=0.22, passenger_speed_min=0.17, passenger_speed_max=0.30,
            swerve_amp_m=0.24, swerve_freq_hz=0.12,
            noise_depth_std=0.06, noise_offset_std=0.045, noise_odom_v_std=0.025, noise_odom_w_std=0.025,
            frame_drop_prob=0.02, invalid_obs_prob=0.015, seed=seed,
            description=f"Chữ S 151° + khách chậm biến tốc + nhiễu/rơi khung (gate_b1 -> checkin, seed {seed})",
        ))
    return s


def build_test_real_scenarios(places: Dict) -> List[rcore.RealProfileScenario]:
    """10 strictly unseen scenario types (18 episodes) disjoint in (route, behavior)
    and noise seeds from DEV_REAL. Never used for weight selection."""
    s: List[rcore.RealProfileScenario] = [
        rcore.RealProfileScenario(
            scenario_id="rtest_01_sturn_bag_food", split="TEST_REAL", category="consecutive_turns",
            map_name="22_10_c7", start_xy=_xy(places, "baggage"), goal_xy=_xy(places, "food_court"),
            init_dist_m=1.40, init_offset_norm=-0.62, passenger_behavior="lateral_swerve",
            passenger_speed=0.29, swerve_amp_m=0.28, swerve_freq_hz=0.15, seed=301,
            description="Chữ S ngược 175° (baggage -> food_court), khách lệch biên + lắc ngang",
        ),
        rcore.RealProfileScenario(
            scenario_id="rtest_02_sturn_chk_b1_slow", split="TEST_REAL", category="slow_near_threshold",
            map_name="22_10_c7", start_xy=_xy(places, "checkin"), goal_xy=_xy(places, "gate_b1"),
            init_dist_m=1.80, init_offset_norm=0.48, passenger_behavior="follow",
            passenger_speed=0.20, seed=301,
            description="Chữ S 151° (checkin -> gate_b1), khách đi chậm 0.20 m/s gần ngưỡng 2.0-2.5m",
        ),
        rcore.RealProfileScenario(
            scenario_id="rtest_03_t2_bag_varspeed", split="TEST_REAL", category="variable_speed",
            map_name="22_10_c7", start_xy=_xy(places, "toilet_2"), goal_xy=_xy(places, "baggage"),
            init_dist_m=1.45, init_offset_norm=0.55, passenger_behavior="var_speed",
            passenger_speed=0.28, passenger_speed_min=0.17, passenger_speed_max=0.37,
            speed_mod_freq_hz=0.10, seed=301,
            description="Chữ S 124° (toilet_2 -> baggage), khách đổi tốc độ liên tục",
        ),
        rcore.RealProfileScenario(
            scenario_id="rtest_04_info_food_edge", split="TEST_REAL", category="offcenter_edge",
            map_name="22_10_c7", start_xy=_xy(places, "info_desk"), goal_xy=_xy(places, "food_court"),
            init_dist_m=1.45, init_offset_norm=0.72, passenger_behavior="lateral_bias",
            passenger_speed=0.30, lat_bias_m=0.25, seed=301,
            description="Tuyến dài 25.2m rẽ 138° (info_desk -> food_court), khách sát biên +0.72",
        ),
        rcore.RealProfileScenario(
            scenario_id="rtest_05_food_info_swerve", split="TEST_REAL", category="lateral_motion",
            map_name="22_10_c7", start_xy=_xy(places, "food_court"), goal_xy=_xy(places, "info_desk"),
            init_dist_m=1.45, init_offset_norm=-0.30, passenger_behavior="lateral_swerve",
            passenger_speed=0.31, swerve_amp_m=0.38, swerve_freq_hz=0.15, seed=301,
            description="Tuyến 25.2m rẽ 127° (food_court -> info_desk), khách lách ngang 0.38m",
        ),
        rcore.RealProfileScenario(
            scenario_id="rtest_06_t2_info_stop", split="TEST_REAL", category="variable_speed",
            map_name="22_10_c7", start_xy=_xy(places, "toilet_2"), goal_xy=_xy(places, "info_desk"),
            init_dist_m=1.50, init_offset_norm=-0.52, passenger_behavior="sudden_stop",
            passenger_speed=0.32, stop_window_sec=(16.0, 20.0), seed=301,
            description="Tuyến 16.5m rẽ 96° (toilet_2 -> info_desk), khách dừng đột ngột 4s rồi đi tiếp",
        ),
        rcore.RealProfileScenario(
            scenario_id="rtest_07_corridor_left_combo", split="TEST_REAL", category="lateral_motion",
            map_name="corridor_turns", start_xy=(0.0, 0.0), goal_xy=(5.7, 4.8), start_yaw=0.0,
            init_dist_m=1.55, init_offset_norm=0.72, passenger_behavior="combo_swerve_var",
            passenger_speed=0.27, passenger_speed_min=0.18, passenger_speed_max=0.35,
            swerve_amp_m=0.30, swerve_freq_hz=0.14, seed=301,
            description="Hành lang chữ T rẽ trái 90°, khách lệch biên +0.72 + lắc ngang + đổi tốc",
        ),
        rcore.RealProfileScenario(
            scenario_id="rtest_08_corridor_right_slowstop", split="TEST_REAL", category="slow_near_threshold",
            map_name="corridor_turns", start_xy=(0.0, 0.0), goal_xy=(5.7, -4.8), start_yaw=0.0,
            init_dist_m=1.75, init_offset_norm=-0.58, passenger_behavior="sudden_stop",
            passenger_speed=0.20, stop_window_sec=(14.0, 17.0), seed=301,
            description="Hành lang chữ T rẽ phải 90°, khách chậm 0.20 m/s + dừng ngắn 3s",
        ),
    ]
    for seed in (301, 302, 303, 304, 305):
        s.append(rcore.RealProfileScenario(
            scenario_id=f"rtest_09_noisy_b1_sec_s{seed}", split="TEST_REAL", category="noisy_obs_odom",
            map_name="22_10_c7", start_xy=_xy(places, "gate_b1"), goal_xy=_xy(places, "security"),
            init_dist_m=1.55, init_offset_norm=0.50, passenger_behavior="lateral_swerve",
            passenger_speed=0.28, swerve_amp_m=0.32, swerve_freq_hz=0.14,
            noise_depth_std=0.065, noise_offset_std=0.05, noise_odom_v_std=0.028, noise_odom_w_std=0.028,
            frame_drop_prob=0.025, invalid_obs_prob=0.015, seed=seed,
            description=f"Tuyến 22.6m rẽ 82° + lách ngang + nhiễu mạnh (gate_b1 -> security, seed {seed})",
        ))
        s.append(rcore.RealProfileScenario(
            scenario_id=f"rtest_10_noisy_info_t2_s{seed}", split="TEST_REAL", category="noisy_obs_odom",
            map_name="22_10_c7", start_xy=_xy(places, "info_desk"), goal_xy=_xy(places, "toilet_2"),
            init_dist_m=1.70, init_offset_norm=-0.64, passenger_behavior="combo_swerve_var",
            passenger_speed=0.21, passenger_speed_min=0.16, passenger_speed_max=0.29,
            swerve_amp_m=0.22, swerve_freq_hz=0.13,
            noise_depth_std=0.065, noise_offset_std=0.05, noise_odom_v_std=0.028, noise_odom_w_std=0.028,
            frame_drop_prob=0.025, invalid_obs_prob=0.015, seed=seed,
            description=f"Tuyến 16.5m rẽ 77° + khách chậm gần biên + nhiễu mạnh (info_desk -> toilet_2, seed {seed})",
        ))
    return s


def aggregate_episodes(cfg_id: str, w: Tuple[float, float, float], eps: List[Dict]) -> Dict:
    n = len(eps)
    succ = [e for e in eps if e["succeeded"]]
    tot_steps = sum(e["total_steps"] for e in eps)
    tot_dur = tot_steps * 0.05

    all_vis_offs = []
    for e in eps:
        all_vis_offs.extend(e.get("_visible_offsets", []))
    pooled_p95_vis = float(np.percentile(all_vis_offs, 95)) if all_vis_offs else 0.0

    excl_sum: Counter = Counter()
    for e in eps:
        for k, v in e["loss_exclusive_combos_s"].items():
            excl_sum[k] += v

    def _mean(key: str) -> float:
        return float(np.mean([e[key] for e in eps]))

    return {
        "config_id": cfg_id,
        "w1": round(w[0], 6),
        "w2": round(w[1], 6),
        "w3": round(w[2], 6),
        "w3_over_w2": round(w[2] / w[1], 4) if w[1] > 1e-9 else float("inf"),
        "num_episodes": n,
        "num_succeeded": len(succ),
        "completion_rate": round(len(succ) / max(1, n), 6),
        "completion_time_s": round(float(np.mean([e["completion_time_s"] for e in succ])) if succ else _mean("completion_time_s"), 4),
        "geom_visible_ratio": round(_mean("geom_visible_ratio"), 6),
        "usable_obs_ratio": round(_mean("usable_obs_ratio"), 6),
        "total_unobs_events": int(sum(e["total_unobs_events"] for e in eps)),
        "total_unobs_time_s": round(_mean("total_unobs_time_s"), 4),
        "total_unobs_ratio": round(_mean("total_unobs_ratio"), 6),
        "geom_fov_loss_events": int(sum(e["loss_geom_fov_events"] for e in eps)),
        "geom_fov_loss_time_s": round(_mean("loss_geom_fov_time_s"), 4),
        "geom_fov_loss_ratio": round(_mean("loss_geom_fov_ratio"), 6),
        "depth_loss_events": int(sum(e["loss_depth_range_events"] for e in eps)),
        "depth_loss_time_s": round(_mean("loss_depth_range_time_s"), 4),
        "wall_occ_events": int(sum(e["loss_wall_occ_events"] for e in eps)),
        "wall_occ_time_s": round(_mean("loss_wall_occ_time_s"), 4),
        "frame_drop_events": int(sum(e["loss_frame_drop_events"] for e in eps)),
        "frame_drop_time_s": round(_mean("loss_frame_drop_time_s"), 4),
        "invalid_obs_events": int(sum(e["loss_invalid_obs_events"] for e in eps)),
        "invalid_obs_time_s": round(_mean("loss_invalid_obs_time_s"), 4),
        "p95_visible_mean_ep": round(_mean("p95_abs_offset_visible"), 5),
        "p95_visible_pooled": round(pooled_p95_vis, 5),
        "p95_all_capped2_mean_ep": round(_mean("p95_abs_offset_capped2"), 5),
        "capped_sample_ratio": round(_mean("capped_sample_ratio"), 6),
        "mean_abs_offset_visible": round(_mean("mean_abs_offset_visible"), 5),
        "max_abs_offset_visible": round(float(np.max([e["max_abs_offset_visible"] for e in eps])), 5),
        "mean_recovery_time_s": round(_mean("mean_recovery_time_s"), 4),
        "mean_vx_mps": round(_mean("mean_vx_mps"), 5),
        "stop_events_total": int(sum(e["stop_events"] for e in eps)),
        "stop_time_s": round(_mean("stop_time_s"), 4),
        "mean_yaw_dev_rads": round(_mean("mean_yaw_dev_rads"), 5),
        "mean_vx_dev_mps": round(_mean("mean_vx_dev_mps"), 5),
        "mean_dvx_step": round(_mean("mean_dvx_step"), 5),
        "p95_dvx_step": round(_mean("p95_dvx_step"), 5),
        "max_dvx_step": round(float(np.max([e["max_dvx_step"] for e in eps])), 5),
        "mean_dwz_step": round(_mean("mean_dwz_step"), 5),
        "p95_dwz_step": round(_mean("p95_dwz_step"), 5),
        "max_dwz_step": round(float(np.max([e["max_dwz_step"] for e in eps])), 5),
        "tv_vx_mean": round(_mean("tv_vx"), 4),
        "tv_vx_per_s": round(_mean("tv_vx_per_s"), 5),
        "tv_wz_mean": round(_mean("tv_wz"), 4),
        "tv_wz_per_s": round(_mean("tv_wz_per_s"), 5),
        "cand_vx_switches_total": int(sum(e["cand_vx_switches"] for e in eps)),
        "cand_wz_switches_total": int(sum(e["cand_wz_switches"] for e in eps)),
        "cand_any_switches_total": int(sum(e["cand_any_switches"] for e in eps)),
        "cand_any_switches_per_min": round(_mean("cand_any_switches_per_min"), 3),
        "pred_active_ratio": round(_mean("pred_active_ratio"), 6),
        "vel_modified_ratio": round(_mean("vel_modified_ratio"), 6),
        "pred_wait_ticks_total": int(sum(e["pred_wait_ticks"] for e in eps)),
        "pred_slow_ticks_total": int(sum(e["pred_slow_ticks"] for e in eps)),
        "vel_limit_violations": int(sum(e["vel_limit_violations"] for e in eps)),
        "fov_constraint_violations": int(sum(e["fov_constraint_violations"] for e in eps)),
        "collision_count": int(sum(e["collision_count"] for e in eps)),
        "compute_ms_mean": round(_mean("compute_ms_mean"), 4),
        "compute_ms_max": round(float(np.max([e["compute_ms_max"] for e in eps])), 4),
        "steps_over_50ms": int(sum(e["steps_over_50ms"] for e in eps)),
        "loss_exclusive_combos_total_s": {k: round(v, 3) for k, v in sorted(excl_sum.items())},
        "total_sim_dur_s": round(tot_dur, 2),
    }


def write_csv(path: str, rows: List[Dict]):
    if not rows:
        return
    # Collect union of scalar keys preserving insertion order
    keys = []
    seen_k = set()
    for r in rows:
        for k, v in r.items():
            if not isinstance(v, (dict, list)) and k not in seen_k:
                seen_k.add(k)
                keys.append(k)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in keys})


def _summarize_diag_list(eps: List[Dict], label: str) -> Dict:
    total_ticks = sum(e["total_steps"] for e in eps)
    pred_ticks = sum(e["pred_ticks"] for e in eps)
    n_cands, n_valid = [], []
    zero_valid = single_valid = 0
    j1s, j2s, j3s = [], [], []
    j3_nz = diff_any = tie_ticks = tie_dist = tie_vy = 0
    pair_diff: Counter = Counter()

    for e in eps:
        d = e["diag"]
        n_cands.extend(d["n_cands"])
        n_valid.extend(d["n_valid"])
        zero_valid += d["zero_valid"]
        single_valid += d["single_valid"]
        j1s.extend(d["j1_spread"])
        j2s.extend(d["j2_spread"])
        j3s.extend(d["j3_spread"])
        j3_nz += d["j3_nonzero_ticks"]
        diff_any += d["diff_any"]
        tie_ticks += d["tie_ticks"]
        tie_dist += d["tie_distinct_twist"]
        tie_vy += d["tie_vy_only"]
        for k, v in d["pair_diff"].items():
            pair_diff[k] += v

    def _stats(arr):
        if not arr:
            return {"mean": 0.0, "median": 0.0, "p95": 0.0, "max": 0.0}
        a = np.array(arr)
        return {
            "mean": round(float(np.mean(a)), 5),
            "median": round(float(np.median(a)), 5),
            "p95": round(float(np.percentile(a, 95)), 5),
            "max": round(float(np.max(a)), 5),
        }

    denom_multi = max(1, len(j1s))
    return {
        "dataset": label,
        "total_ticks": total_ticks,
        "pred_ticks": pred_ticks,
        "pred_active_ratio": round(pred_ticks / max(1, total_ticks), 6),
        "candidates_generated": {
            "mean": round(float(np.mean(n_cands)), 3) if n_cands else 0.0,
            "min": int(min(n_cands)) if n_cands else 0,
            "max": int(max(n_cands)) if n_cands else 0,
        },
        "candidates_valid": {
            "mean": round(float(np.mean(n_valid)), 3) if n_valid else 0.0,
            "min": int(min(n_valid)) if n_valid else 0,
            "max": int(max(n_valid)) if n_valid else 0,
        },
        "zero_valid_ticks": zero_valid,
        "single_valid_ticks": single_valid,
        "single_valid_ratio_of_pred": round(single_valid / max(1, pred_ticks), 6),
        "multi_valid_ticks": len(j1s),
        "j1_spread": _stats(j1s),
        "j2_spread": _stats(j2s),
        "j3_spread": _stats(j3s),
        "j3_nonzero_ticks": j3_nz,
        "j3_nonzero_ratio_of_multi": round(j3_nz / denom_multi, 6),
        "diff_any_weight_ticks": diff_any,
        "diff_any_weight_ratio_of_pred": round(diff_any / max(1, pred_ticks), 6),
        "pairwise_disagreement": {
            k: {"ticks": int(v), "ratio_of_pred": round(v / max(1, pred_ticks), 6)}
            for k, v in sorted(pair_diff.items())
        },
        "tie_ticks": tie_ticks,
        "tie_ratio_of_pred": round(tie_ticks / max(1, pred_ticks), 6),
        "tie_distinct_twist_ticks": tie_dist,
        "tie_vy_only_ticks": tie_vy,
    }


def run_phase1_differentiability(cfg: Dict, maps: Dict, places: Dict, dev_real: List[rcore.RealProfileScenario]) -> Dict:
    print("\n=== PHASE 1: DIFFERENTIABILITY DIAGNOSTICS ON REAL ROBOT PROFILE (0.30/0.20/0.20) ===", flush=True)
    real_lim = rcore.make_real_robot_limits(predictive_fov_enabled=True)
    w_old_real = rcore.compute_old_equivalent_weights(real_lim.max_angular_z)

    diag_weights = {
        "OLD_REAL": w_old_real,                    # w3/w2 = 0.300
        "C_05_65_30": (0.05, 0.65, 0.30),          # w3/w2 = 0.462
        "C_20_55_25": (0.20, 0.55, 0.25),          # w3/w2 = 0.455
        "C_35_45_20": (0.35, 0.45, 0.20),          # w3/w2 = 0.444
        "W_10_40_50": (0.10, 0.40, 0.50),          # w3/w2 = 1.250
        "W_10_30_60": (0.10, 0.30, 0.60),          # w3/w2 = 2.000
        "ONLY_W1": (1.0, 0.0, 0.0),
        "ONLY_W2": (0.0, 1.0, 0.0),
        "ONLY_W3": (0.0, 0.0, 1.0),
    }

    # 1A. Re-evaluate the prior study's TEST scenarios under real_lim with full diagnostics
    prior_test = prior_run.build_test_scenarios(places)
    prior_converted = []
    for psc in prior_test:
        prior_converted.append(rcore.RealProfileScenario(
            scenario_id=psc.scenario_id, split="PRIOR_TEST", category=psc.passenger_behavior,
            map_name=psc.map_name, start_xy=psc.start_xy, goal_xy=psc.goal_xy,
            start_yaw=psc.start_yaw, init_dist_m=psc.init_dist_m,
            init_offset_norm=psc.init_offset_norm,
            passenger_behavior="lateral_swerve" if psc.passenger_behavior in ("lateral_swerve", "zigzag") else psc.passenger_behavior,
            passenger_speed=psc.passenger_speed,
            swerve_amp_m=psc.swerve_amp_m, swerve_freq_hz=psc.swerve_freq_hz,
            stop_window_sec=psc.stop_window_sec,
            noise_depth_std=psc.noise_depth_std, noise_offset_std=psc.noise_offset_std,
            noise_odom_v_std=psc.noise_odom_v_std, noise_odom_w_std=psc.noise_odom_w_std,
            frame_drop_prob=psc.frame_drop_prob, invalid_obs_prob=0.0,
            enable_wall_occlusion=psc.enable_wall_occlusion,
            max_time_sec=psc.max_time_sec, seed=psc.seed,
        ))
    eps_prior = [
        rcore.run_real_profile_episode(sc, maps[sc.map_name], real_lim, w_old_real, diag_weight_sets=diag_weights)
        for sc in prior_converted
    ]
    diag_prior = _summarize_diag_list(eps_prior, "prior_TEST_on_real_profile")

    # 1B. New DEV_REAL scenarios under real_lim
    eps_dev = [
        rcore.run_real_profile_episode(sc, maps[sc.map_name], real_lim, w_old_real, diag_weight_sets=diag_weights)
        for sc in dev_real
    ]
    diag_dev = _summarize_diag_list(eps_dev, "new_DEV_REAL_on_real_profile")

    # 1C. Tie-breaking impact test on DEV_REAL (OLD_REAL vs W_10_30_60, normal '<' vs reversed vy order vs '<=')
    tie_checks = {}
    for wlabel, wvec in (("OLD_REAL", w_old_real), ("W_10_40_50", (0.10, 0.40, 0.50))):
        base_eps = [rcore.run_real_profile_episode(sc, maps[sc.map_name], real_lim, wvec) for sc in dev_real]
        rev_vy_eps = [rcore.run_real_profile_episode(sc, maps[sc.map_name], real_lim, wvec, reverse_vy_order=True) for sc in dev_real]
        last_eps = [rcore.run_real_profile_episode(sc, maps[sc.map_name], real_lim, wvec, tie_break_last=True) for sc in dev_real]
        tie_checks[wlabel] = {
            "default_lt_vy_first": {
                "time_s": aggregate_episodes("d", wvec, base_eps)["completion_time_s"],
                "p95_vis": aggregate_episodes("d", wvec, base_eps)["p95_visible_mean_ep"],
                "geom_loss_s": aggregate_episodes("d", wvec, base_eps)["geom_fov_loss_time_s"],
                "yaw_dev": aggregate_episodes("d", wvec, base_eps)["mean_yaw_dev_rads"],
                "tv_wz": aggregate_episodes("d", wvec, base_eps)["tv_wz_mean"],
            },
            "reverse_vy_zero_first": {
                "time_s": aggregate_episodes("r", wvec, rev_vy_eps)["completion_time_s"],
                "p95_vis": aggregate_episodes("r", wvec, rev_vy_eps)["p95_visible_mean_ep"],
                "geom_loss_s": aggregate_episodes("r", wvec, rev_vy_eps)["geom_fov_loss_time_s"],
                "yaw_dev": aggregate_episodes("r", wvec, rev_vy_eps)["mean_yaw_dev_rads"],
                "tv_wz": aggregate_episodes("r", wvec, rev_vy_eps)["tv_wz_mean"],
            },
            "tie_break_last_le": {
                "time_s": aggregate_episodes("l", wvec, last_eps)["completion_time_s"],
                "p95_vis": aggregate_episodes("l", wvec, last_eps)["p95_visible_mean_ep"],
                "geom_loss_s": aggregate_episodes("l", wvec, last_eps)["geom_fov_loss_time_s"],
                "yaw_dev": aggregate_episodes("l", wvec, last_eps)["mean_yaw_dev_rads"],
                "tv_wz": aggregate_episodes("l", wvec, last_eps)["tv_wz_mean"],
            },
        }

    # 1D. Offline 1,000-sample analytical switching threshold check at omega_max=0.20 vs 0.40
    offline_compare = {}
    for pname, om_max, vx_max in (("real_0.30_0.20", 0.20, 0.30), ("default_0.50_0.40", 0.40, 0.50)):
        lim_p = GuardLimits(
            max_linear_x=vx_max, max_linear_y=0.20, allow_lateral_y=True,
            max_angular_z=om_max, predictive_fov_enabled=True, camera_hfov_deg=60.0, camera_x_offset=0.20,
        )
        offline_cases = prior_run.generate_offline_cases(
            n_cases=1000, seed=cfg["survey_design"]["offline_seed"], limits=lim_p
        )
        g_p = rcore.InstrumentedNormalizedGuard(limits=lim_p, weights=rcore.compute_old_equivalent_weights(om_max))
        ratios_needed = []
        for c in offline_cases:
            g_p._person_vel_base = (c["pvx"], c["pvy"])
            g_p._select_predictive_twist(
                min(vx_max, c["vx"]), c["wz"], c["d"], c["off"], c["vy"]
            )
            vrecs = g_p.last_eval_debug.get("valid_records", [])
            # Compare sv=1.0, vy=0 (or first), w_nav vs 0.5*w_nav
            wnav_rec = next((r for r in vrecs if r["sv"] == 1.0 and r["w_tag"] == "w_nav"), None)
            half_rec = next((r for r in vrecs if r["sv"] == 1.0 and r["w_tag"] == "0.5_w_nav"), None)
            if wnav_rec and half_rec and (wnav_rec["j3"] - half_rec["j3"]) > 1e-4:
                dj2 = half_rec["j2"] - wnav_rec["j2"]
                dj3 = wnav_rec["j3"] - half_rec["j3"]
                if dj2 > 1e-6:
                    ratios_needed.append(dj2 / dj3)
        arr_r = np.array(ratios_needed) if ratios_needed else np.array([0.0])
        offline_compare[pname] = {
            "omega_max": om_max,
            "old_equiv_w3_over_w2": round(rcore.compute_old_equivalent_weights(om_max)[2] / rcore.compute_old_equivalent_weights(om_max)[1], 4),
            "n_cases_half_wnav_improves_j3": len(ratios_needed),
            "threshold_w3_over_w2_p10": round(float(np.percentile(arr_r, 10)), 4),
            "threshold_w3_over_w2_median": round(float(np.median(arr_r)), 4),
            "threshold_w3_over_w2_mean": round(float(np.mean(arr_r)), 4),
            "frac_triggered_at_0.300": round(float(np.mean(arr_r < 0.300)), 4) if len(ratios_needed) else 0.0,
            "frac_triggered_at_0.462": round(float(np.mean(arr_r < 0.462)), 4) if len(ratios_needed) else 0.0,
            "frac_triggered_at_1.000": round(float(np.mean(arr_r < 1.000)), 4) if len(ratios_needed) else 0.0,
            "frac_triggered_at_1.500": round(float(np.mean(arr_r < 1.500)), 4) if len(ratios_needed) else 0.0,
            "frac_triggered_at_2.000": round(float(np.mean(arr_r < 2.000)), 4) if len(ratios_needed) else 0.0,
        }

    out = {
        "prior_test_diag": diag_prior,
        "dev_real_diag": diag_dev,
        "tie_breaking_impact": tie_checks,
        "switching_threshold_analysis": offline_compare,
    }
    with open(os.path.join(RESULTS_DIR, "phase1_differentiability.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)

    print(f"  Prior TEST on 0.30/0.20: pred={diag_prior['pred_ticks']}/{diag_prior['total_ticks']} ({100*diag_prior['pred_active_ratio']:.1f}%), "
          f"valid_mean={diag_prior['candidates_valid']['mean']}, single_valid={diag_prior['single_valid_ticks']}, "
          f"diff_OLD_vs_05_65_30={diag_prior['pairwise_disagreement'].get('C_05_65_30_vs_OLD_REAL', {}).get('ticks', 0)}, "
          f"diff_any={diag_prior['diff_any_weight_ticks']} ({100*diag_prior['diff_any_weight_ratio_of_pred']:.1f}%)")
    print(f"  New DEV_REAL on 0.30/0.20: pred={diag_dev['pred_ticks']}/{diag_dev['total_ticks']} ({100*diag_dev['pred_active_ratio']:.1f}%), "
          f"valid_mean={diag_dev['candidates_valid']['mean']}, single_valid={diag_dev['single_valid_ticks']}, "
          f"diff_OLD_vs_05_65_30={diag_dev['pairwise_disagreement'].get('C_05_65_30_vs_OLD_REAL', {}).get('ticks', 0)}, "
          f"diff_OLD_vs_10_40_50={diag_dev['pairwise_disagreement'].get('OLD_REAL_vs_W_10_40_50', {}).get('ticks', 0)}, "
          f"diff_any={diag_dev['diff_any_weight_ticks']} ({100*diag_dev['diff_any_weight_ratio_of_pred']:.1f}%)")
    print(f"  Switching threshold median w3/w2: real(0.20)={offline_compare['real_0.30_0.20']['threshold_w3_over_w2_median']} "
          f"vs default(0.40)={offline_compare['default_0.50_0.40']['threshold_w3_over_w2_median']}")
    return out


def compute_pareto_flags(rows: List[Dict], obj_specs: List[Tuple[str, bool]]) -> List[bool]:
    """Return Pareto-nondominated mask. obj_specs = [(metric_key, minimize_bool), ...]."""
    n = len(rows)
    is_pareto = [True] * n
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            better_or_eq_all = True
            strictly_better_any = False
            for k, minimize in obj_specs:
                vi, vj = rows[i][k], rows[j][k]
                if minimize:
                    if vj > vi + 1e-9:
                        better_or_eq_all = False
                        break
                    if vj < vi - 1e-9:
                        strictly_better_any = True
                else:
                    if vj < vi - 1e-9:
                        better_or_eq_all = False
                        break
                    if vj > vi + 1e-9:
                        strictly_better_any = True
            if better_or_eq_all and strictly_better_any:
                is_pareto[i] = False
                break
    return is_pareto


def score_utopia(
    rows: List[Dict],
    metric_weights: Dict[str, float],
    rel_floor: float = 0.0,
) -> Tuple[List[float], Dict]:
    """Compute weighted normalized Euclidean Utopia distance for minimizing metrics.
    When rel_floor > 0, denominator = max(span, rel_floor * scale) to avoid magnifying
    tiny physical variations (Section 8 Min-Max distortion audit)."""
    meta = {}
    keys = list(metric_weights.keys())
    mins, maxs, denoms = {}, {}, {}
    active_keys = []
    constant_keys = []
    tiny_span_keys = []

    for k in keys:
        vals = [float(r[k]) for r in rows]
        vmin, vmax = min(vals), max(vals)
        span = vmax - vmin
        scale = max(abs(vmax), abs(vmin), 1e-6)
        rel_span = span / scale
        if span <= 1e-9:
            constant_keys.append(k)
            denom = 1.0
        else:
            active_keys.append(k)
            if rel_span < 0.02:
                tiny_span_keys.append(k)
            denom = max(span, rel_floor * scale) if rel_floor > 0.0 else span
        mins[k], maxs[k], denoms[k] = vmin, vmax, denom
        meta[k] = {
            "min": round(vmin, 5), "max": round(vmax, 5),
            "span": round(span, 5), "rel_span_pct": round(100.0 * rel_span, 3),
            "is_constant": span <= 1e-9,
            "denom_used": round(denom, 5),
        }

    w_sum = sum(metric_weights[k] for k in active_keys) or 1.0
    dists = []
    for r in rows:
        acc = 0.0
        for k in active_keys:
            norm_v = (float(r[k]) - mins[k]) / denoms[k]
            acc += (metric_weights[k] / w_sum) * (norm_v ** 2)
        dists.append(round(math.sqrt(acc), 6))

    audit = {
        "constant_keys": constant_keys,
        "tiny_span_lt_2pct_keys": tiny_span_keys,
        "metric_ranges": meta,
    }
    return dists, audit


_MP_MAPS = None
_MP_SCENARIOS = None
_MP_LIMITS = None


def _eval_config_worker(item: Tuple[str, Tuple[float, float, float]]) -> Dict:
    cid, w = item
    eps = [rcore.run_real_profile_episode(sc, _MP_MAPS[sc.map_name], _MP_LIMITS, w) for sc in _MP_SCENARIOS]
    return aggregate_episodes(cid, w, eps)


def _run_config_batch(
    configs: List[Tuple[str, Tuple[float, float, float]]],
    maps: Dict,
    scenarios: List[rcore.RealProfileScenario],
    limits: GuardLimits,
    label: str,
) -> List[Dict]:
    global _MP_MAPS, _MP_SCENARIOS, _MP_LIMITS
    _MP_MAPS = maps
    _MP_SCENARIOS = scenarios
    _MP_LIMITS = limits
    n_workers = min(6, max(1, os.cpu_count() or 2))
    t0 = time.perf_counter()
    if n_workers > 1 and len(configs) >= 4:
        ctx = mp.get_context("fork")
        with ctx.Pool(processes=n_workers) as pool:
            rows = pool.map(_eval_config_worker, configs)
    else:
        rows = [_eval_config_worker(item) for item in configs]
    print(f"  {label}: {len(rows)} configs completed in {time.perf_counter()-t0:.1f}s (workers={n_workers})", flush=True)
    return rows


def run_phase2_and_phase3_dev(cfg: Dict, maps: Dict, dev_real: List[rcore.RealProfileScenario]) -> Tuple[List[Dict], List[Dict], Dict]:
    print("\n=== PHASE 2: STAGE-1 SURVEY (66 SIMPLEX + OLD_EQUIV + 3 CANDIDATES + PRED_OFF) ON DEV_REAL ===", flush=True)
    real_lim = rcore.make_real_robot_limits(predictive_fov_enabled=True)
    off_lim = rcore.make_real_robot_limits(predictive_fov_enabled=False)
    w_old = rcore.compute_old_equivalent_weights(real_lim.max_angular_z)

    # 70 predictive configs
    stage1_configs: List[Tuple[str, Tuple[float, float, float]]] = []
    for w1, w2, w3 in rcore.generate_simplex_weights(10):
        cid = f"W_{int(round(w1*100)):02d}_{int(round(w2*100)):02d}_{int(round(w3*100)):02d}"
        stage1_configs.append((cid, (w1, w2, w3)))
    stage1_configs.append(("OLD_EQUIV_REAL", w_old))
    stage1_configs.append(("CAND_05_65_30", (0.05, 0.65, 0.30)))
    stage1_configs.append(("CAND_20_55_25", (0.20, 0.55, 0.25)))
    stage1_configs.append(("CAND_35_45_20", (0.35, 0.45, 0.20)))

    stage1_rows = _run_config_batch(stage1_configs, maps, dev_real, real_lim, "Stage 1 DEV_REAL")

    # Baseline PRED_OFF on DEV_REAL
    eps_off = [rcore.run_real_profile_episode(sc, maps[sc.map_name], off_lim, w_old) for sc in dev_real]
    row_pred_off = aggregate_episodes("PRED_OFF", (0.0, 0.0, 0.0), eps_off)
    row_pred_off["is_pareto"] = False

    # Mark Pareto on Stage 1 (excluding PRED_OFF)
    obj_specs = [
        ("geom_fov_loss_time_s", True),
        ("wall_occ_time_s", True),
        ("p95_visible_mean_ep", True),
        ("completion_time_s", True),
        ("stop_time_s", True),
        ("mean_yaw_dev_rads", True),
        ("tv_wz_per_s", True),
        ("cand_any_switches_per_min", True),
    ]
    pflags = compute_pareto_flags(stage1_rows, obj_specs)
    for r, pf in zip(stage1_rows, pflags):
        r["is_pareto"] = pf

    write_csv(os.path.join(RESULTS_DIR, "phase2_dev_stage1_70.csv"), stage1_rows + [row_pred_off])

    # Quick summary of Stage-1 ranges
    print("  Stage 1 DEV_REAL summary across 70 configs:")
    for k in ("completion_rate", "geom_fov_loss_time_s", "p95_visible_mean_ep", "completion_time_s", "stop_time_s", "mean_yaw_dev_rads", "tv_wz_per_s", "cand_any_switches_per_min"):
        vals = [r[k] for r in stage1_rows]
        print(f"    {k:28s}: min={min(vals):.5f}, max={max(vals):.5f}, PRED_OFF={row_pred_off[k]:.5f}")

    # === PHASE 3: STAGE-2 REFINEMENT (step 0.05) + SECTION 8 SELECTION AUDIT ===
    print("\n=== PHASE 3: STAGE-2 REFINEMENT (STEP 0.05) & SELECTION AUDIT ON DEV_REAL ===", flush=True)
    # Build step-0.05 candidates covering the active switching region (w3/w2 in [0.5, 2.5]) and neighbors of top Stage-1 configs
    seen = {(round(r["w1"], 4), round(r["w2"], 4), round(r["w3"], 4)) for r in stage1_rows}
    refine_cands = []
    for i in range(21):
        for j in range(21 - i):
            k = 20 - i - j
            w1, w2, w3 = round(i * 0.05, 4), round(j * 0.05, 4), round(k * 0.05, 4)
            if (w1, w2, w3) in seen:
                continue
            # Include all step-0.05 points where w2 > 0 and w3/w2 in [0.40, 2.60], plus neighbors of OLD_EQUIV
            ratio = (w3 / w2) if w2 > 1e-6 else 999.0
            near_old = (abs(w1 - w_old[0]) <= 0.12 and abs(w2 - w_old[1]) <= 0.12)
            if (0.40 <= ratio <= 2.60 and w1 <= 0.50) or near_old:
                seen.add((w1, w2, w3))
                cid = f"R_{int(round(w1*100)):02d}_{int(round(w2*100)):02d}_{int(round(w3*100)):02d}"
                refine_cands.append((cid, (w1, w2, w3)))

    print(f"  Running {len(refine_cands)} Stage-2 refinement configs on DEV_REAL...", flush=True)
    stage2_rows = _run_config_batch(refine_cands, maps, dev_real, real_lim, "Stage 2 DEV_REAL")

    all_dev_rows = stage1_rows + stage2_rows
    all_pflags = compute_pareto_flags(all_dev_rows, obj_specs)
    for r, pf in zip(all_dev_rows, all_pflags):
        r["is_pareto_all"] = pf

    # Filter safe configs
    safe_rows = [
        r for r in all_dev_rows
        if r["vel_limit_violations"] == 0
        and r["fov_constraint_violations"] == 0
        and r["collision_count"] == 0
        and r["completion_rate"] >= 0.90
    ]

    # Section 8 Audit: Compare raw Min-Max vs relative-floor (rel_floor=0.05) across all 5 evaluation priority profiles!
    profiles = cfg["evaluation_priority_profiles"]
    selection_audit = {
        "total_dev_configs": len(all_dev_rows),
        "safe_dev_configs": len(safe_rows),
        "pareto_count_stage1": int(sum(1 for r in stage1_rows if r["is_pareto"])),
        "pareto_count_all": int(sum(1 for r in all_dev_rows if r["is_pareto_all"])),
        "raw_minmax_by_profile": {},
        "rel_floor_5pct_by_profile": {},
    }

    for pname, mweights in profiles.items():
        d_raw, aud_raw = score_utopia(safe_rows, mweights, rel_floor=0.0)
        d_rel, aud_rel = score_utopia(safe_rows, mweights, rel_floor=0.05)

        order_raw = sorted(range(len(safe_rows)), key=lambda i: (d_raw[i], safe_rows[i]["p95_visible_mean_ep"], safe_rows[i]["config_id"]))
        order_rel = sorted(range(len(safe_rows)), key=lambda i: (d_rel[i], safe_rows[i]["p95_visible_mean_ep"], safe_rows[i]["config_id"]))

        selection_audit["raw_minmax_by_profile"][pname] = {
            "top5": [
                {
                    "config_id": safe_rows[i]["config_id"],
                    "weights": [safe_rows[i]["w1"], safe_rows[i]["w2"], safe_rows[i]["w3"]],
                    "w3_over_w2": safe_rows[i]["w3_over_w2"],
                    "utopia_dist": d_raw[i],
                    "geom_fov_loss_s": safe_rows[i]["geom_fov_loss_time_s"],
                    "p95_vis": safe_rows[i]["p95_visible_mean_ep"],
                    "time_s": safe_rows[i]["completion_time_s"],
                    "yaw_dev": safe_rows[i]["mean_yaw_dev_rads"],
                    "tv_wz_per_s": safe_rows[i]["tv_wz_per_s"],
                    "switches_per_min": safe_rows[i]["cand_any_switches_per_min"],
                }
                for i in order_raw[:5]
            ],
            "range_audit": aud_raw if pname == "equal" else None,
        }
        selection_audit["rel_floor_5pct_by_profile"][pname] = {
            "top5": [
                {
                    "config_id": safe_rows[i]["config_id"],
                    "weights": [safe_rows[i]["w1"], safe_rows[i]["w2"], safe_rows[i]["w3"]],
                    "w3_over_w2": safe_rows[i]["w3_over_w2"],
                    "utopia_dist": d_rel[i],
                    "geom_fov_loss_s": safe_rows[i]["geom_fov_loss_time_s"],
                    "p95_vis": safe_rows[i]["p95_visible_mean_ep"],
                    "time_s": safe_rows[i]["completion_time_s"],
                    "yaw_dev": safe_rows[i]["mean_yaw_dev_rads"],
                    "tv_wz_per_s": safe_rows[i]["tv_wz_per_s"],
                    "switches_per_min": safe_rows[i]["cand_any_switches_per_min"],
                }
                for i in order_rel[:5]
            ],
        }
        if pname == "balanced_practical":
            for i, r in enumerate(safe_rows):
                r["utopia_bal_raw"] = d_raw[i]
                r["utopia_bal_rel5"] = d_rel[i]

    # Neighborhood stability (+/- 0.05) around balanced_practical rel5 winner
    bal_top = selection_audit["rel_floor_5pct_by_profile"]["balanced_practical"]["top5"][0]
    bw1, bw2, bw3 = bal_top["weights"]
    neighbors = [
        r for r in all_dev_rows
        if abs(r["w1"] - bw1) <= 0.055 and abs(r["w2"] - bw2) <= 0.055 and abs(r["w3"] - bw3) <= 0.055
        and r["config_id"] != bal_top["config_id"]
    ]
    selection_audit["neighborhood_stability"] = {
        "center": bal_top,
        "neighbors": [
            {
                "config_id": r["config_id"],
                "weights": [r["w1"], r["w2"], r["w3"]],
                "geom_fov_loss_s": r["geom_fov_loss_time_s"],
                "p95_vis": r["p95_visible_mean_ep"],
                "time_s": r["completion_time_s"],
                "yaw_dev": r["mean_yaw_dev_rads"],
                "tv_wz_per_s": r["tv_wz_per_s"],
                "switches_per_min": r["cand_any_switches_per_min"],
            }
            for r in neighbors
        ],
    }

    # Also store DEV_REAL reference rows for direct inspection
    selection_audit["dev_reference_rows"] = {
        r["config_id"]: r
        for r in all_dev_rows + [row_pred_off]
        if r["config_id"] in ("PRED_OFF", "OLD_EQUIV_REAL", "CAND_05_65_30", "CAND_20_55_25", "CAND_35_45_20", bal_top["config_id"])
    }

    write_csv(os.path.join(RESULTS_DIR, "phase3_dev_all_configs.csv"), all_dev_rows)
    with open(os.path.join(RESULTS_DIR, "phase3_selection_audit.json"), "w", encoding="utf-8") as f:
        json.dump(selection_audit, f, indent=2)

    print("  Selection audit winners (rel_floor=5%):")
    for pname in profiles:
        t1_r = selection_audit["rel_floor_5pct_by_profile"][pname]["top5"][0]
        t1_raw = selection_audit["raw_minmax_by_profile"][pname]["top5"][0]
        print(f"    {pname:20s}: rel5={t1_r['config_id']} {t1_r['weights']} (p95={t1_r['p95_vis']}, loss={t1_r['geom_fov_loss_s']}, tv_wz={t1_r['tv_wz_per_s']}) | raw={t1_raw['config_id']}")

    return stage1_rows, all_dev_rows, selection_audit


def run_phase4_independent_test(
    maps: Dict,
    test_real: List[rcore.RealProfileScenario],
    selection_audit: Dict,
) -> Tuple[List[Dict], Dict]:
    print("\n=== PHASE 4: INDEPENDENT EVALUATION ON UNSEEN TEST_REAL (ZERO RETUNING) ===", flush=True)
    real_lim = rcore.make_real_robot_limits(predictive_fov_enabled=True)
    off_lim = rcore.make_real_robot_limits(predictive_fov_enabled=False)
    w_old = rcore.compute_old_equivalent_weights(real_lim.max_angular_z)

    sel_bal = selection_audit["rel_floor_5pct_by_profile"]["balanced_practical"]["top5"][0]
    sel_fov = selection_audit["rel_floor_5pct_by_profile"]["fov_safety_first"]["top5"][0]
    sel_smt = selection_audit["rel_floor_5pct_by_profile"]["smoothness_first"]["top5"][0]

    eval_list: List[Tuple[str, Tuple[float, float, float], bool, bool]] = [
        ("PRED_OFF", (0.0, 0.0, 0.0), False, False),
        ("LEGACY_DIRECT_REAL", w_old, True, True),
        ("OLD_EQUIV_REAL", w_old, True, False),
        ("CAND_05_65_30", (0.05, 0.65, 0.30), True, False),
        ("CAND_20_55_25", (0.20, 0.55, 0.25), True, False),
        ("CAND_35_45_20", (0.35, 0.45, 0.20), True, False),
        (f"DEV_BAL_{sel_bal['config_id']}", tuple(sel_bal["weights"]), True, False),
        (f"DEV_FOV_{sel_fov['config_id']}", tuple(sel_fov["weights"]), True, False),
        (f"DEV_SMT_{sel_smt['config_id']}", tuple(sel_smt["weights"]), True, False),
        ("ONLY_W1_100_0_0", (1.0, 0.0, 0.0), True, False),
        ("ONLY_W2_0_100_0", (0.0, 1.0, 0.0), True, False),
        ("ONLY_W3_0_0_100", (0.0, 0.0, 1.0), True, False),
        ("NO_W1_0_50_50", (0.0, 0.5, 0.5), True, False),
        ("NO_W2_50_0_50", (0.5, 0.0, 0.5), True, False),
        ("NO_W3_50_50_0", (0.5, 0.5, 0.0), True, False),
    ]

    # Record traces for 3 representative unseen TEST scenarios for plotting
    trace_sids = {"rtest_01_sturn_bag_food", "rtest_07_corridor_left_combo", "rtest_09_noisy_b1_sec_s301"}
    trace_cids = {"PRED_OFF", "OLD_EQUIV_REAL", "CAND_05_65_30", f"DEV_BAL_{sel_bal['config_id']}", f"DEV_FOV_{sel_fov['config_id']}"}

    test_rows: List[Dict] = []
    episodes_dump: Dict[str, List[Dict]] = {}
    traces_dump: Dict[str, Dict[str, List[Dict]]] = {}

    for cid, w, pred_on, use_leg in eval_list:
        lim = real_lim if pred_on else off_lim
        w_init = w if pred_on else w_old
        eps = []
        for sc in test_real:
            rec_tr = (cid in trace_cids) and (sc.scenario_id in trace_sids)
            ep = rcore.run_real_profile_episode(
                sc, maps[sc.map_name], lim, w_init, use_legacy_cost=use_leg, record_trace=rec_tr
            )
            if rec_tr:
                traces_dump.setdefault(sc.scenario_id, {})[cid] = ep.pop("trace")
            eps.append(ep)
        row = aggregate_episodes(cid, w, eps)
        test_rows.append(row)
        # Strip raw offset list before dumping JSON
        episodes_dump[cid] = [{k: v for k, v in e.items() if not k.startswith("_")} for e in eps]
        print(
            f"  {cid:24s} | comp={100*row['completion_rate']:5.1f}% | geom_loss={row['geom_fov_loss_time_s']:.3f}s "
            f"| wall={row['wall_occ_time_s']:.3f}s | p95_vis={row['p95_visible_mean_ep']:.4f} "
            f"| time={row['completion_time_s']:5.2f}s | tv_wz={row['tv_wz_per_s']:.4f} | sw/m={row['cand_any_switches_per_min']:5.1f}"
        )

    write_csv(os.path.join(RESULTS_DIR, "phase4_test_real_summary.csv"), test_rows)
    with open(os.path.join(RESULTS_DIR, "phase4_test_episodes.json"), "w", encoding="utf-8") as f:
        json.dump(episodes_dump, f, indent=2)
    with open(os.path.join(RESULTS_DIR, "phase4_test_traces.json"), "w", encoding="utf-8") as f:
        json.dump(traces_dump, f)

    return test_rows, {"selected_balanced": sel_bal, "selected_fov": sel_fov, "selected_smooth": sel_smt}


def main():
    t_all = time.perf_counter()
    cfg = load_config()
    maps = load_maps()
    places = load_places()
    dev_real = build_dev_real_scenarios(places)
    test_real = build_test_real_scenarios(places)

    p1 = run_phase1_differentiability(cfg, maps, places, dev_real)
    s1, all_dev, audit = run_phase2_and_phase3_dev(cfg, maps, dev_real)
    test_rows, sel_summary = run_phase4_independent_test(maps, test_real, audit)

    master = {
        "elapsed_sec": round(time.perf_counter() - t_all, 2),
        "dev_scenario_count": len(dev_real),
        "test_scenario_count": len(test_real),
        "dev_scenarios": [
            {"id": s.scenario_id, "category": s.category, "map": s.map_name, "desc": s.description}
            for s in dev_real
        ],
        "test_scenarios": [
            {"id": s.scenario_id, "category": s.category, "map": s.map_name, "desc": s.description}
            for s in test_real
        ],
        "selection_summary": sel_summary,
        "test_rows": test_rows,
    }
    with open(os.path.join(RESULTS_DIR, "master_real_profile_summary.json"), "w", encoding="utf-8") as f:
        json.dump(master, f, indent=2)

    print(f"\nALL 4 PHASES COMPLETED in {master['elapsed_sec']}s", flush=True)


if __name__ == "__main__":
    main()
