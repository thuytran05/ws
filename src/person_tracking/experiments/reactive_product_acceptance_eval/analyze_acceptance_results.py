#!/usr/bin/env python3
"""Aggregate the 22 production Gazebo acceptance trials, compare side-by-side against
pre-integration cp_cont_d150_w05_m30, and export Chapter-5 final tables (CSV & JSON)."""

import csv
import glob
import json
import os
import statistics
from typing import Dict, List

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
TRIALS_DIR = os.path.join(THIS_DIR, "results", "gazebo_trials")
RESULTS_DIR = os.path.join(THIS_DIR, "results")
CP_SUMMARY_JSON = os.path.abspath(
    os.path.join(THIS_DIR, "..", "reactive_corner_pacing_eval", "results", "corner_pacing_master_summary.json")
)
CP_TRIALS_DIR = os.path.abspath(
    os.path.join(THIS_DIR, "..", "reactive_corner_pacing_eval", "results", "gazebo_trials")
)


def _mean(vals):
    return round(statistics.mean(vals), 4) if vals else 0.0


def _agg(trials: List[Dict]) -> Dict:
    n = len(trials)
    succ = sum(1 for t in trials if t.get("succeeded"))
    return {
        "n_trials": n,
        "succeeded": succ,
        "success_rate_pct": round(100.0 * succ / max(1, n), 2),
        "completion_time_s_mean": _mean([t["completion_time_s"] for t in trials]),
        "loss_wall_occ_s_mean": _mean([t["loss_wall_occ_s"] for t in trials]),
        "loss_geom_fov_s_mean": _mean([t["loss_geom_fov_s"] for t in trials]),
        "stop_time_s_mean": _mean([t["stop_time_s"] for t in trials]),
        "cp_active_time_s_mean": _mean([t.get("cp_active_time_s", 0.0) for t in trials]),
        "tv_vx_per_s_mean": _mean([t["tv_vx_per_s"] for t in trials]),
        "tv_wz_per_s_mean": _mean([t["tv_wz_per_s"] for t in trials]),
        "nav_cancel_time_s_mean": _mean([t["nav_cancel_time_s"] for t in trials]),
        "nav_reverse_time_s_mean": _mean([t["nav_reverse_time_s"] for t in trials]),
        "mean_yaw_dev_rads_mean": _mean([t["mean_yaw_dev_rads"] for t in trials]),
        "p95_abs_offset_mean": _mean([t["p95_abs_offset"] for t in trials]),
        "max_abs_offset_max": round(max((t["max_abs_offset"] for t in trials), default=0.0), 4),
        "compute_ms_mean": _mean([t["compute_ms_mean"] for t in trials]),
        "compute_ms_max": round(max((t["compute_ms_max"] for t in trials), default=0.0), 4),
        "collision_total": sum(int(t.get("collision_count", 0)) for t in trials),
        "vel_violations_total": sum(int(t.get("vel_limit_violations", 0)) for t in trials),
        "sole_cmd_vel_ok": all(t.get("sole_cmd_vel_publisher") == ["collision_monitor"] for t in trials),
        "infra_retries_total": sum(int(t.get("infra_retries", 0)) for t in trials),
    }


def main():
    prod_files = sorted(glob.glob(os.path.join(TRIALS_DIR, "*__prod_rx_b40_cp_cont__s*.json")))
    prod_trials = [json.load(open(f, encoding="utf-8")) for f in prod_files]

    # Load pre-integration experimental trials for exact per-trial comparison
    pre_files = sorted(glob.glob(os.path.join(CP_TRIALS_DIR, "*__cp_cont_d150_w05_m30__s*.json")))
    pre_map = {}
    for f in pre_files:
        d = json.load(open(f, encoding="utf-8"))
        pre_map[(d["combo_id"], int(d["seed"]))] = d

    groups_prod = {
        "C01_C12": [t for t in prod_trials if t["combo_id"].startswith("C") and int(t["seed"]) == 421],
        "H01_H04": [t for t in prod_trials if t["combo_id"].startswith("H") and int(t["seed"]) == 421],
        "S01_S04": [t for t in prod_trials if t["combo_id"].startswith("S") and int(t["seed"]) == 421],
        "C12_3seed": [t for t in prod_trials if t["combo_id"].startswith("C12_")],
        "ALL_20_s421": [t for t in prod_trials if int(t["seed"]) == 421],
        "ALL_22": prod_trials,
    }
    groups_pre = {
        "C01_C12": [pre_map[k] for k in sorted(pre_map) if k[0].startswith("C") and k[1] == 421],
        "H01_H04": [pre_map[k] for k in sorted(pre_map) if k[0].startswith("H") and k[1] == 421],
        "S01_S04": [pre_map[k] for k in sorted(pre_map) if k[0].startswith("S") and k[1] == 421],
        "C12_3seed": [pre_map[k] for k in sorted(pre_map) if k[0].startswith("C12_")],
        "ALL_20_s421": [pre_map[k] for k in sorted(pre_map) if k[1] == 421],
        "ALL_22": [pre_map[k] for k in sorted(pre_map)],
    }

    summary = {
        "n_prod_trials": len(prod_trials),
        "n_pre_trials": len(pre_map),
        "runtime_guard_params_verified_all": all(
            t.get("runtime_guard_params", {}).get("predictive_fov_enabled") is False
            and abs(float(t.get("runtime_guard_params", {}).get("deadband_offset", -1)) - 0.40) < 1e-6
            and t.get("runtime_guard_params", {}).get("corner_pacing_enabled") is True
            for t in prod_trials
        ),
        "sample_runtime_guard_params": prod_trials[0].get("runtime_guard_params") if prod_trials else {},
        "groups_prod": {k: _agg(v) for k, v in groups_prod.items()},
        "groups_pre": {k: _agg(v) for k, v in groups_pre.items()},
    }

    # Per-trial CSV comparison
    csv_path = os.path.join(RESULTS_DIR, "acceptance_22_trials_comparison.csv")
    fields = [
        "combo_id", "seed", "prod_status", "pre_status",
        "prod_time_s", "pre_time_s", "delta_time_s",
        "prod_wall_s", "pre_wall_s", "prod_geom_s", "pre_geom_s",
        "prod_stop_s", "pre_stop_s", "prod_cp_s", "pre_cp_s",
        "prod_tv_vx", "pre_tv_vx", "prod_tv_wz", "pre_tv_wz",
        "prod_cancel_s", "pre_cancel_s", "prod_rev_s", "pre_rev_s",
        "prod_p95_off", "pre_p95_off", "prod_max_off", "pre_max_off",
        "prod_compute_ms", "prod_collisions", "prod_vel_viol", "sole_pub", "infra_retries",
    ]
    rows = []
    for t in sorted(prod_trials, key=lambda r: (r["combo_id"], int(r["seed"]))):
        p = pre_map.get((t["combo_id"], int(t["seed"])), {})
        rows.append({
            "combo_id": t["combo_id"],
            "seed": int(t["seed"]),
            "prod_status": t["terminal_status"],
            "pre_status": p.get("terminal_status", "N/A"),
            "prod_time_s": round(t["completion_time_s"], 2),
            "pre_time_s": round(p.get("completion_time_s", 0.0), 2),
            "delta_time_s": round(t["completion_time_s"] - p.get("completion_time_s", 0.0), 2),
            "prod_wall_s": round(t["loss_wall_occ_s"], 2),
            "pre_wall_s": round(p.get("loss_wall_occ_s", 0.0), 2),
            "prod_geom_s": round(t["loss_geom_fov_s"], 2),
            "pre_geom_s": round(p.get("loss_geom_fov_s", 0.0), 2),
            "prod_stop_s": round(t["stop_time_s"], 2),
            "pre_stop_s": round(p.get("stop_time_s", 0.0), 2),
            "prod_cp_s": round(t.get("cp_active_time_s", 0.0), 2),
            "pre_cp_s": round(p.get("cp_active_time_s", 0.0), 2),
            "prod_tv_vx": round(t["tv_vx_per_s"], 4),
            "pre_tv_vx": round(p.get("tv_vx_per_s", 0.0), 4),
            "prod_tv_wz": round(t["tv_wz_per_s"], 4),
            "pre_tv_wz": round(p.get("tv_wz_per_s", 0.0), 4),
            "prod_cancel_s": round(t["nav_cancel_time_s"], 2),
            "pre_cancel_s": round(p.get("nav_cancel_time_s", 0.0), 2),
            "prod_rev_s": round(t["nav_reverse_time_s"], 2),
            "pre_rev_s": round(p.get("nav_reverse_time_s", 0.0), 2),
            "prod_p95_off": round(t["p95_abs_offset"], 3),
            "pre_p95_off": round(p.get("p95_abs_offset", 0.0), 3),
            "prod_max_off": round(t["max_abs_offset"], 3),
            "pre_max_off": round(p.get("max_abs_offset", 0.0), 3),
            "prod_compute_ms": round(t["compute_ms_mean"], 4),
            "prod_collisions": int(t.get("collision_count", 0)),
            "prod_vel_viol": int(t.get("vel_limit_violations", 0)),
            "sole_pub": ",".join(t.get("sole_cmd_vel_publisher", [])),
            "infra_retries": int(t.get("infra_retries", 0)),
        })

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    summary_path = os.path.join(RESULTS_DIR, "acceptance_master_summary.json")
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    print(f"\nWrote {csv_path} ({len(rows)} rows) and {summary_path}")


if __name__ == "__main__":
    main()
