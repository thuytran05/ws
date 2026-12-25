#!/usr/bin/env python3
"""Section 2: 10-trial Gazebo repeatability evaluation on C03_R2_left_pre_offset.

Runs 5 paired seeds [501, 502, 503, 504, 505] on BOTH:
  - exp_wrapper: verified experimental wrapper (experimental_cp_escort_22c7.launch.py, cp_cont_d150_w05_m30)
  - prod_node:   real production VelocityGuardNode (escort_navigation_real.launch.py)

Interleaves methods per seed (exp_wrapper then prod_node for each seed) on the exact
same airport_22_10_c7.sdf world, route R2_left_turn, start/goal pose, and passenger
parameters (C03_R2_left_pre_offset: person_speed=0.30, init_dist_m=1.45, lat_bias_m=+0.52,
noise_depth_std=0.0, noise_offset_std=0.0, frame_drop_prob=0.0, invalid_obs_prob=0.0).

Does NOT touch or overwrite the original 21/22 acceptance results in results/gazebo_trials/.
"""

import csv
import json
import math
import os
import statistics
import subprocess
import sys
import threading
import time
from collections import Counter
from typing import Dict, List

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
GZ_PREV_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_gazebo_map_eval"))
RX_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "reactive_fov_deadband_eval"))
CP_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "reactive_corner_pacing_eval"))
for _d in (THIS_DIR, CP_EVAL_DIR, RX_EVAL_DIR, GZ_PREV_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from scenarios_22c7 import COMBO_MAP, ROUTES  # noqa: E402
from run_gazebo_map_benchmark import Map22C7Geometry, _cleanup, wait_until  # noqa: E402
from run_gazebo_reactive_eval import _spin_loop, summarize_gazebo_trace  # noqa: E402
from run_gazebo_cp_eval import CornerPacingGazeboHarness  # noqa: E402
from run_gazebo_product_acceptance import (  # noqa: E402
    PROD_CFG_META,
    ProductGazeboHarness,
    _verify_runtime_params,
)

COMBO_ID = "C03_R2_left_pre_offset"
SEEDS = [501, 502, 503, 504, 505]
WORLD_SDF = os.path.join(GZ_PREV_DIR, "worlds", "airport_22_10_c7.sdf")
MAP_YAML = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")
EXP_LAUNCH = os.path.join(CP_EVAL_DIR, "experimental_cp_escort_22c7.launch.py")

OUT_DIR = os.path.join(THIS_DIR, "c03_repeatability")
TRIALS_DIR = os.path.join(OUT_DIR, "trials")
LOGS_DIR = os.path.join(OUT_DIR, "infra_logs")
os.makedirs(TRIALS_DIR, exist_ok=True)
os.makedirs(LOGS_DIR, exist_ok=True)


def extract_c03_forensics(trace: List[Dict]) -> Dict:
    wall_ticks = [r for r in trace if r.get("loss_wall")]
    # Longest continuous wall-occlusion episode
    max_cont_wall = 0.0
    cur_cont = 0.0
    for r in trace:
        if r.get("loss_wall"):
            cur_cont += float(r.get("dt", 0.05))
            if cur_cont > max_cont_wall:
                max_cont_wall = cur_cont
        else:
            cur_cont = 0.0

    wall_start_t = wall_ticks[0]["t"] if wall_ticks else None
    wall_end_t = wall_ticks[-1]["t"] if wall_ticks else None
    wall_start_row = wall_ticks[0] if wall_ticks else None

    # Robot pose crossing x ~= 79.0 m during the left turn (y > 43.0)
    corner_rows = [r for r in trace if r["ry"] >= 43.0 and 78.6 <= r["rx"] <= 79.5]
    x79_row = min(corner_rows, key=lambda r: abs(r["rx"] - 79.0)) if corner_rows else None
    corner_traj = [
        {
            "t": r["t"], "rx": r["rx"], "ry": r["ry"], "ryaw": r["ryaw"],
            "px": r["px"], "py": r["py"], "dist": r["dist"], "offset": r["offset"],
            "wall": r["loss_wall"], "fsm": r["fsm"], "reason": r["reason"],
            "pace_scale": r.get("pace_scale"),
        }
        for r in trace
        if r["ry"] >= 43.5 and 78.3 <= r["rx"] <= 79.5
    ][::4]

    wait_rows = [r for r in trace if r.get("fsm") == "WAITING_FOR_PASSENGER"]
    abort_rows = [r for r in trace if r.get("fsm") == "ABORTING"]
    dists = [float(r["dist"]) for r in trace if r.get("dist") is not None and float(r["dist"]) > 0.0]
    reason_counts = dict(Counter(str(r.get("reason", "UNKNOWN")) for r in trace))

    return {
        "wall_ticks": len(wall_ticks),
        "max_cont_wall_occ_s": round(max_cont_wall, 3),
        "wall_start_t": wall_start_t,
        "wall_end_t": wall_end_t,
        "waiting_first_t": wait_rows[0]["t"] if wait_rows else None,
        "waiting_ticks": len(wait_rows),
        "aborting_first_t": abort_rows[0]["t"] if abort_rows else None,
        "dist_mean_m": round(statistics.mean(dists), 3) if dists else None,
        "dist_min_m": round(min(dists), 3) if dists else None,
        "dist_at_wall_start_m": wall_start_row["dist"] if wall_start_row else None,
        "offset_at_wall_start": wall_start_row["offset"] if wall_start_row else None,
        "rob_at_wall_start": (
            [wall_start_row["rx"], wall_start_row["ry"], wall_start_row["ryaw"]]
            if wall_start_row else None
        ),
        "rob_at_x79_corner": (
            {
                "t": x79_row["t"], "rx": x79_row["rx"], "ry": x79_row["ry"],
                "ryaw": x79_row["ryaw"], "dist": x79_row["dist"], "offset": x79_row["offset"],
                "wall": x79_row["loss_wall"],
            }
            if x79_row else None
        ),
        "reason_counts": reason_counts,
        "corner_trajectory_sample": corner_traj,
    }


def _run_once(method: str, seed: int, attempt: int) -> Dict:
    combo = COMBO_MAP[COMBO_ID]
    route = ROUTES[combo.route_id]
    gmap = Map22C7Geometry(MAP_PGM)
    pkg_tracking = get_package_share_directory("person_tracking")
    params_file = os.path.join(pkg_tracking, "config", "navigation_guard.yaml")
    sx, sy, syaw = route.start_pose
    gx, gy, gyaw = route.goal_pose

    procs, pgids = [], []
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "42"
    rclpy.init()
    if method == "prod_node":
        node = ProductGazeboHarness(combo, route, "prod_node", PROD_CFG_META, gmap, seed)
    elif method == "exp_wrapper":
        node = CornerPacingGazeboHarness(combo, route, "exp_wrapper", PROD_CFG_META, gmap, seed)
    else:
        raise ValueError(method)

    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_stop = threading.Event()
    spin_th = threading.Thread(target=lambda: _spin_loop(ex, spin_stop), daemon=True)
    spin_th.start()

    gz_log_p = os.path.join(LOGS_DIR, f"{method}__s{seed}__att{attempt}__gz.log")
    nav_log_p = os.path.join(LOGS_DIR, f"{method}__s{seed}__att{attempt}__nav.log")
    gz_f = open(gz_log_p, "w", encoding="utf-8")
    nav_f = open(nav_log_p, "w", encoding="utf-8")

    try:
        p_gz = subprocess.Popen(
            [
                "ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
                "sim:=true", "gui:=false",
                f"world_path:={WORLD_SDF}",
                f"spawn_x:={sx}", f"spawn_y:={sy}", f"spawn_yaw:={syaw}",
            ],
            env=env, stdout=gz_f, stderr=subprocess.STDOUT, start_new_session=True,
        )
        procs.append(p_gz); pgids.append(os.getpgid(p_gz.pid))

        if not wait_until(lambda: node.sim_time is not None and node.odom_pose is not None, timeout=40.0):
            raise RuntimeError("INFRA_ERROR: Gazebo base failed to provide /clock and /odom")

        if method == "prod_node":
            nav_cmd = [
                "ros2", "launch", "person_tracking", "escort_navigation_real.launch.py",
                "use_sim_time:=true",
                f"map:={MAP_YAML}",
            ]
        else:
            nav_cmd = [
                "ros2", "launch", EXP_LAUNCH,
                f"map:={MAP_YAML}",
                f"params_file:={params_file}",
                "eval_mode:=reactive_cp",
                "pacing_mode:=continuous",
                "d_start:=1.50",
                "d_ramp_span:=0.50",
                "w_thresh:=0.05",
                "w_ramp_span:=0.10",
                "min_scale:=0.30",
            ]

        p_nav = subprocess.Popen(
            nav_cmd, env=env, stdout=nav_f, stderr=subprocess.STDOUT, start_new_session=True,
        )
        procs.append(p_nav); pgids.append(os.getpgid(p_nav.pid))

        if not wait_until(lambda: node.nav_client.wait_for_server(timeout_sec=0.5), timeout=50.0):
            raise RuntimeError("INFRA_ERROR: Nav2 /navigate_to_pose server did not become ready")

        runtime_params = None
        if method == "prod_node":
            runtime_params = node.query_guard_runtime_params(timeout=10.0)
            _verify_runtime_params(runtime_params)

        for _ in range(4):
            node.publish_initial_pose(sx, sy, syaw)
            time.sleep(0.4)
        if not wait_until(lambda: node.get_map_pose() is not None and node.global_costmap_ready, timeout=30.0):
            raise RuntimeError("INFRA_ERROR: AMCL/global_costmap did not become ready")
        time.sleep(1.0)

        pubs = [p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")]

        rob_pose = node.get_map_pose() or (sx, sy, syaw)
        ref_pts = gmap.plan_free_centerline((rob_pose[0], rob_pose[1]), (gx, gy))
        node.init_passenger_on_path(ref_pts, rob_pose)
        node.hand_raised = True
        if not wait_until(lambda: (node.latest_session or {}).get("locked") is True, timeout=22.0):
            raise RuntimeError(f"INFRA_ERROR: Passenger failed to lock (session={node.latest_session})")
        node.hand_raised = False
        sess_id = node.latest_session["session_id"]

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        t_wall0 = time.monotonic()
        t_sim0 = node.sim_time or 0.0
        node.mission_start_t = t_sim0
        node.mission_active = True

        fut = node.nav_client.send_goal_async(goal_msg)
        wait_until(lambda: fut.done(), timeout=15.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            raise RuntimeError("INFRA_ERROR: NavigateToPose goal rejected by Nav2")
        nav2_uuid = "".join(f"{b:02x}" for b in gh.goal_id.uuid)

        node.pub_nav_status.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "session_id": sess_id,
            "mission_id": f"mis_c03rep_{method}_s{seed}",
            "goal_attempt_id": f"att_c03rep_{method}_s{seed}",
            "nav2_uuid": nav2_uuid,
            "destination_id": route.goal_name,
            "status": "NAVIGATING",
            "nav_event": "NAVIGATION_STARTED",
            "is_terminal": False,
        })))

        res_fut = gh.get_result_async()
        terminal = "TIMEOUT"
        wall_limit = max(140.0, combo.max_sim_sec * 1.6)
        while True:
            cur_sim = (node.sim_time or t_sim0) - t_sim0
            if res_fut.done():
                st = res_fut.result().status
                terminal = "SUCCEEDED" if st == 4 else f"NAV2_STATUS_{st}"
                break
            fsm_st = (node.latest_session or {}).get("state", "")
            if node.safety_requests or fsm_st in ("ABORTING", "FAULT"):
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
                terminal = "SAFETY_ABORT_CANCELED"
                break
            if cur_sim >= combo.max_sim_sec or (time.monotonic() - t_wall0) >= wall_limit:
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
                terminal = "TIMEOUT"
                break
            time.sleep(0.1)

        elapsed_sim = (node.sim_time or t_sim0) - t_sim0
        elapsed_wall = time.monotonic() - t_wall0
        node.mission_active = False

        res = summarize_gazebo_trace(
            combo=combo, route=route, cfg_id=method, cfg=PROD_CFG_META, seed=seed,
            terminal=terminal, elapsed_sim=elapsed_sim, elapsed_wall=elapsed_wall,
            sole_pub=pubs, trace=node.trace,
        )
        cp_active_s = sum(float(r.get("dt", 0.05)) for r in node.trace if r.get("cp_active") is True)
        res["method"] = method
        res["cp_active_time_s"] = round(cp_active_s, 3)
        res["runtime_guard_params"] = runtime_params
        res["infra_retries"] = attempt - 1
        res["c03_forensics"] = extract_c03_forensics(node.trace)
        return res
    finally:
        spin_stop.set()
        spin_th.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        _cleanup(procs, pgids)
        gz_f.close()
        nav_f.close()
        time.sleep(1.5)


def run_with_retry(method: str, seed: int, max_infra_retries: int = 2) -> Dict:
    out_path = os.path.join(TRIALS_DIR, f"C03__{method}__s{seed}.json")
    if os.path.isfile(out_path):
        d = json.load(open(out_path, encoding="utf-8"))
        print(f"  [CACHED] {method:11s} | s{seed} -> {d['terminal_status']:21s} | wall={d['loss_wall_occ_s']:.2f}s", flush=True)
        return d

    for attempt in range(1, max_infra_retries + 2):
        try:
            res = _run_once(method, seed, attempt)
            tmp = out_path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(
                    res, f,
                    default=lambda o: bool(o) if isinstance(o, np.bool_) else (int(o) if isinstance(o, np.integer) else float(o)),
                )
            os.replace(tmp, out_path)
            for sfx in ("gz", "nav"):
                lp = os.path.join(LOGS_DIR, f"{method}__s{seed}__att{attempt}__{sfx}.log")
                if os.path.isfile(lp):
                    os.remove(lp)
            fo = res["c03_forensics"]
            x79 = fo.get("rob_at_x79_corner") or {}
            print(
                f"  [DONE] {method:11s} | s{seed} (att {attempt}) -> {res['terminal_status']:21s} | "
                f"t={res['completion_time_s']:5.1f}s | wall={res['loss_wall_occ_s']:4.2f}s (max_c={fo['max_cont_wall_occ_s']:4.2f}s, t0={fo['wall_start_t']}) | "
                f"wait_t={fo['waiting_first_t']} abort_t={fo['aborting_first_t']} | "
                f"y@x79={x79.get('ry')} d@x79={x79.get('dist')} | stop={res['stop_time_s']:4.2f}s | p95={res['p95_abs_offset']:.3f}",
                flush=True,
            )
            return res
        except RuntimeError as exc:
            if str(exc).startswith("INFRA_ERROR:") and attempt <= max_infra_retries:
                print(f"  [INFRA RETRY {attempt}/{max_infra_retries}] {method} s{seed}: {exc}", flush=True)
                time.sleep(3.0)
                continue
            raise
    raise RuntimeError("Unreachable")


def write_summary(all_res: List[Dict]):
    csv_path = os.path.join(OUT_DIR, "c03_repeatability_trials.csv")
    fields = [
        "method", "seed", "terminal_status", "succeeded", "completion_time_s",
        "loss_wall_occ_s", "max_cont_wall_occ_s", "wall_start_t", "wall_end_t",
        "waiting_first_t", "aborting_first_t",
        "dist_mean_m", "dist_min_m", "dist_at_wall_start_m",
        "p95_abs_offset", "max_abs_offset", "offset_at_wall_start",
        "corner_y_at_x79", "corner_yaw_at_x79", "corner_dist_at_x79",
        "stop_time_s", "cp_active_time_s", "collision_count", "vel_limit_violations",
        "sole_cmd_vel_publisher", "infra_retries", "top_reasons",
    ]
    rows = []
    for r in all_res:
        fo = r["c03_forensics"]
        x79 = fo.get("rob_at_x79_corner") or {}
        rc = fo.get("reason_counts") or {}
        top_r = ";".join(f"{k}:{v}" for k, v in sorted(rc.items(), key=lambda kv: -kv[1])[:4])
        rows.append({
            "method": r["method"],
            "seed": int(r["seed"]),
            "terminal_status": r["terminal_status"],
            "succeeded": bool(r["succeeded"]),
            "completion_time_s": round(r["completion_time_s"], 2),
            "loss_wall_occ_s": round(r["loss_wall_occ_s"], 2),
            "max_cont_wall_occ_s": fo["max_cont_wall_occ_s"],
            "wall_start_t": fo["wall_start_t"],
            "wall_end_t": fo["wall_end_t"],
            "waiting_first_t": fo["waiting_first_t"],
            "aborting_first_t": fo["aborting_first_t"],
            "dist_mean_m": fo["dist_mean_m"],
            "dist_min_m": fo["dist_min_m"],
            "dist_at_wall_start_m": fo["dist_at_wall_start_m"],
            "p95_abs_offset": round(r["p95_abs_offset"], 3),
            "max_abs_offset": round(r["max_abs_offset"], 3),
            "offset_at_wall_start": fo["offset_at_wall_start"],
            "corner_y_at_x79": x79.get("ry"),
            "corner_yaw_at_x79": x79.get("ryaw"),
            "corner_dist_at_x79": x79.get("dist"),
            "stop_time_s": round(r["stop_time_s"], 2),
            "cp_active_time_s": round(r.get("cp_active_time_s", 0.0), 2),
            "collision_count": int(r["collision_count"]),
            "vel_limit_violations": int(r["vel_limit_violations"]),
            "sole_cmd_vel_publisher": ",".join(r.get("sole_cmd_vel_publisher", [])),
            "infra_retries": int(r.get("infra_retries", 0)),
            "top_reasons": top_r,
        })
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    def _agg_m(items):
        succ = sum(1 for x in items if x["succeeded"])
        y79s = [x["c03_forensics"]["rob_at_x79_corner"]["ry"] for x in items if x["c03_forensics"].get("rob_at_x79_corner")]
        return {
            "n_trials": len(items),
            "succeeded": succ,
            "success_rate_pct": round(100.0 * succ / max(1, len(items)), 2),
            "wall_occ_s_list": [round(x["loss_wall_occ_s"], 2) for x in items],
            "wall_occ_s_mean": round(statistics.mean(x["loss_wall_occ_s"] for x in items), 3),
            "wall_occ_s_min": round(min(x["loss_wall_occ_s"] for x in items), 3),
            "wall_occ_s_max": round(max(x["loss_wall_occ_s"] for x in items), 3),
            "stop_time_s_mean": round(statistics.mean(x["stop_time_s"] for x in items), 3),
            "p95_abs_offset_mean": round(statistics.mean(x["p95_abs_offset"] for x in items), 3),
            "corner_y_at_x79_list": y79s,
            "corner_y_at_x79_mean": round(statistics.mean(y79s), 3) if y79s else None,
            "corner_y_at_x79_span_m": round(max(y79s) - min(y79s), 3) if y79s else None,
            "collision_total": sum(int(x["collision_count"]) for x in items),
            "vel_violations_total": sum(int(x["vel_limit_violations"]) for x in items),
        }

    summary = {
        "combo_id": COMBO_ID,
        "paired_seeds": SEEDS,
        "seed_control_analysis": {
            "controlled_by_seed": [
                "Synthetic passenger observation noise/drop RNG (np.random.default_rng(seed)) — NOTE: for C03, noise_depth_std=0.0, noise_offset_std=0.0, frame_drop_prob=0.0, invalid_obs_prob=0.0, so passenger motion & observation model is 100% deterministic across all seeds."
            ],
            "uncontrolled_stochastic_sources": [
                "Nav2 AMCL particle filter resampling and pose estimation noise (internal C++ RNG, unseeded)",
                "Nav2 MPPI Controller random trajectory sampling (internal C++ RNG, unseeded)",
                "Asynchronous ROS 2 multi-process DDS delivery latency and Gazebo/timer phase jitter",
            ],
        },
        "exp_wrapper": _agg_m([r for r in all_res if r["method"] == "exp_wrapper"]),
        "prod_node": _agg_m([r for r in all_res if r["method"] == "prod_node"]),
        "combined_10_trials": _agg_m(all_res),
    }
    sum_path = os.path.join(OUT_DIR, "c03_repeatability_summary.json")
    with open(sum_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    print("\n=== C03 REPEATABILITY SUMMARY ===")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


def main():
    print(f"=== C03 REPEATABILITY BENCHMARK (10 trials: 5 exp_wrapper + 5 prod_node, seeds={SEEDS}) ===", flush=True)
    all_res = []
    idx = 0
    for sd in SEEDS:
        for method in ("exp_wrapper", "prod_node"):
            idx += 1
            print(f"[{idx}/10] C03 | {method:11s} | seed={sd} ...", flush=True)
            all_res.append(run_with_retry(method, sd, max_infra_retries=2))
    write_summary(all_res)


if __name__ == "__main__":
    main()
