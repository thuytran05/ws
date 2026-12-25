#!/usr/bin/env python3
"""Real Gazebo Harmonic + Nav2 MPPI Omni evaluation runner for RX_B40_KP050_TM15
with decoupled Corner Pacing (and baselines on the new independent slow-turn holdout
scenarios S01..S04) on airport_22_10_c7.sdf (ROS_DOMAIN_ID=42).

Reuses the exact world, Map22C7Geometry, deterministic centerline passenger model,
and Nav2 MPPI Omni stack from predictive_fov_gazebo_map_eval/ & reactive_fov_deadband_eval/.
"""

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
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
for _d in (THIS_DIR, RX_EVAL_DIR, GZ_PREV_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from scenarios_22c7 import COMBO_MAP, ROUTES  # noqa: E402
from independent_holdout_scenarios import HOLDOUT_COMBO_MAP, HOLDOUT_ROUTES  # noqa: E402
from new_slow_turn_scenarios import NEW_SLOW_COMBO_MAP  # noqa: E402
from run_gazebo_map_benchmark import Map22C7Geometry, _cleanup, wait_until  # noqa: E402
from run_gazebo_reactive_eval import ReactiveGazeboHarness, _spin_loop, summarize_gazebo_trace  # noqa: E402

ALL_ROUTES = {**ROUTES, **HOLDOUT_ROUTES}
ALL_COMBOS = {**COMBO_MAP, **HOLDOUT_COMBO_MAP, **NEW_SLOW_COMBO_MAP}

WORLD_SDF = os.path.join(GZ_PREV_DIR, "worlds", "airport_22_10_c7.sdf")
MAP_YAML = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")
EXP_LAUNCH = os.path.join(THIS_DIR, "experimental_cp_escort_22c7.launch.py")

RESULTS_DIR = os.path.join(THIS_DIR, "results")
TRIALS_DIR = os.path.join(RESULTS_DIR, "gazebo_trials")
os.makedirs(TRIALS_DIR, exist_ok=True)


CP_CONFIG_SPECS: Dict[str, Dict] = {
    # Method A (original RX_B40_KP050_TM15 without corner pacing — for new S01..S04)
    "rx_b40_orig": {
        "eval_mode": "reactive_cp", "pacing_mode": "none",
        "d_start": 1.65, "d_ramp_span": 0.60, "w_thresh": 0.10, "w_ramp_span": 0.10, "min_scale": 0.25,
        "deadband": 0.40,
    },
    # Method B (exact existing corner pacing extracted from velocity_guard.py:765-767)
    "cp_existing": {
        "eval_mode": "reactive_cp", "pacing_mode": "existing",
        "d_start": 1.65, "d_ramp_span": 0.60, "w_thresh": 0.10, "w_ramp_span": 0.10, "min_scale": 0.25,
        "deadband": 0.40,
    },
    # Method C (PRED_NEW 0.15/0.50/0.35 — for new S01..S04)
    "pred_new": {
        "eval_mode": "pred_new", "pacing_mode": "none",
        "d_start": 1.65, "d_ramp_span": 0.60, "w_thresh": 0.10, "w_ramp_span": 0.10, "min_scale": 0.25,
        "deadband": 0.08,
    },
    # Supplemental continuous corner-pacing candidates (Section 5: d_start x w_thresh x min_scale)
    "cp_cont_d150_w05_m30": {
        "eval_mode": "reactive_cp", "pacing_mode": "continuous",
        "d_start": 1.50, "d_ramp_span": 0.50, "w_thresh": 0.05, "w_ramp_span": 0.10, "min_scale": 0.30,
        "deadband": 0.40,
    },
    "cp_cont_d150_w05_m50": {
        "eval_mode": "reactive_cp", "pacing_mode": "continuous",
        "d_start": 1.50, "d_ramp_span": 0.50, "w_thresh": 0.05, "w_ramp_span": 0.10, "min_scale": 0.50,
        "deadband": 0.40,
    },
    "cp_cont_d150_w10_m30": {
        "eval_mode": "reactive_cp", "pacing_mode": "continuous",
        "d_start": 1.50, "d_ramp_span": 0.50, "w_thresh": 0.10, "w_ramp_span": 0.10, "min_scale": 0.30,
        "deadband": 0.40,
    },
    "cp_cont_d165_w05_m30": {
        "eval_mode": "reactive_cp", "pacing_mode": "continuous",
        "d_start": 1.65, "d_ramp_span": 0.45, "w_thresh": 0.05, "w_ramp_span": 0.10, "min_scale": 0.30,
        "deadband": 0.40,
    },
    "cp_cont_d165_w10_m30": {
        "eval_mode": "reactive_cp", "pacing_mode": "continuous",
        "d_start": 1.65, "d_ramp_span": 0.45, "w_thresh": 0.10, "w_ramp_span": 0.10, "min_scale": 0.30,
        "deadband": 0.40,
    },
    "cp_cont_d180_w05_m30": {
        "eval_mode": "reactive_cp", "pacing_mode": "continuous",
        "d_start": 1.80, "d_ramp_span": 0.40, "w_thresh": 0.05, "w_ramp_span": 0.10, "min_scale": 0.30,
        "deadband": 0.40,
    },
}


class CornerPacingGazeboHarness(ReactiveGazeboHarness):
    """Extends ReactiveGazeboHarness to also record pace_scale and cp_active per tick."""

    def _on_tick(self):
        before = len(self.trace)
        super()._on_tick()
        if len(self.trace) > before:
            gs = self.latest_guard_status or {}
            r_dbg = gs.get("reactive_debug") or {}
            self.trace[-1]["pace_scale"] = r_dbg.get("pace_scale")
            self.trace[-1]["cp_active"] = r_dbg.get("cp_active")


def run_single_trial(combo_id: str, cfg_id: str, seed: int, force: bool = False) -> Dict:
    out_path = os.path.join(TRIALS_DIR, f"{combo_id}__{cfg_id}__s{seed}.json")
    if (not force) and os.path.isfile(out_path):
        with open(out_path, "r", encoding="utf-8") as f:
            d = json.load(f)
        print(f"  [CACHED] {combo_id} | {cfg_id} | s{seed} -> {d['terminal_status']} t={d['completion_time_s']}s", flush=True)
        return d

    combo = ALL_COMBOS[combo_id]
    route = ALL_ROUTES[combo.route_id]
    cfg = CP_CONFIG_SPECS[cfg_id]
    gmap = Map22C7Geometry(MAP_PGM)

    pkg_tracking = get_package_share_directory("person_tracking")
    params_file = os.path.join(pkg_tracking, "config", "navigation_guard.yaml")
    sx, sy, syaw = route.start_pose
    gx, gy, gyaw = route.goal_pose

    procs, pgids = [], []
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "42"
    rclpy.init()
    node = CornerPacingGazeboHarness(combo, route, cfg_id, cfg, gmap, seed)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_stop = threading.Event()
    spin_th = threading.Thread(target=lambda: _spin_loop(ex, spin_stop), daemon=True)
    spin_th.start()

    try:
        p_gz = subprocess.Popen(
            [
                "ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
                "sim:=true", "gui:=false",
                f"world_path:={WORLD_SDF}",
                f"spawn_x:={sx}", f"spawn_y:={sy}", f"spawn_yaw:={syaw}",
            ],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        procs.append(p_gz); pgids.append(os.getpgid(p_gz.pid))

        if not wait_until(lambda: node.sim_time is not None and node.odom_pose is not None, timeout=35.0):
            raise RuntimeError("Gazebo base failed to provide /clock and /odom")

        p_nav = subprocess.Popen(
            [
                "ros2", "launch", EXP_LAUNCH,
                f"map:={MAP_YAML}",
                f"params_file:={params_file}",
                f"eval_mode:={cfg['eval_mode']}",
                f"pacing_mode:={cfg['pacing_mode']}",
                f"d_start:={cfg['d_start']}",
                f"d_ramp_span:={cfg['d_ramp_span']}",
                f"w_thresh:={cfg['w_thresh']}",
                f"w_ramp_span:={cfg['w_ramp_span']}",
                f"min_scale:={cfg['min_scale']}",
            ],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        procs.append(p_nav); pgids.append(os.getpgid(p_nav.pid))

        if not wait_until(lambda: node.nav_client.wait_for_server(timeout_sec=0.5), timeout=45.0):
            raise RuntimeError("Nav2 /navigate_to_pose server did not become ready")

        for _ in range(4):
            node.publish_initial_pose(sx, sy, syaw)
            time.sleep(0.4)
        wait_until(lambda: node.get_map_pose() is not None and node.global_costmap_ready, timeout=25.0)
        time.sleep(1.0)

        pubs = [p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")]

        rob_pose = node.get_map_pose() or (sx, sy, syaw)
        ref_pts = gmap.plan_free_centerline((rob_pose[0], rob_pose[1]), (gx, gy))
        node.init_passenger_on_path(ref_pts, rob_pose)
        node.hand_raised = True
        if not wait_until(lambda: (node.latest_session or {}).get("locked") is True, timeout=22.0):
            raise RuntimeError(f"Passenger failed to lock (session={node.latest_session})")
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
            raise RuntimeError("NavigateToPose goal rejected by Nav2")
        nav2_uuid = "".join(f"{b:02x}" for b in gh.goal_id.uuid)

        node.pub_nav_status.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "session_id": sess_id,
            "mission_id": f"mis_{combo_id}_{cfg_id}",
            "goal_attempt_id": f"att_{combo_id}_{cfg_id}",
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
            combo=combo, route=route, cfg_id=cfg_id, cfg=cfg, seed=seed,
            terminal=terminal, elapsed_sim=elapsed_sim, elapsed_wall=elapsed_wall,
            sole_pub=pubs, trace=node.trace,
        )
        cp_active_s = sum(float(r.get("dt", 0.05)) for r in node.trace if r.get("cp_active") is True)
        res["cp_active_time_s"] = round(cp_active_s, 3)

        tmp_path = out_path + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as f:
            json.dump(
                res, f,
                default=lambda o: bool(o) if isinstance(o, np.bool_) else (int(o) if isinstance(o, np.integer) else float(o)),
            )
        os.replace(tmp_path, out_path)
        print(
            f"  [DONE] {combo_id:34s} | {cfg_id:21s} | s{seed} -> {terminal:21s} | "
            f"t={res['completion_time_s']:5.1f}s RTF={res['rtf_avg']:.2f} | "
            f"wall={res['loss_wall_occ_s']:4.2f}s geom={res['loss_geom_fov_s']:4.2f}s | "
            f"stop={res['stop_time_s']:4.2f}s cp={cp_active_s:4.1f}s | "
            f"TVv={res['tv_vx_per_s']:.3f} TVw={res['tv_wz_per_s']:.3f} | "
            f"can={res['nav_cancel_time_s']:4.2f}s p95={res['p95_abs_offset']:.3f} max={res['max_abs_offset']:.3f}",
            flush=True,
        )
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
        time.sleep(1.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--combos", nargs="+", required=True)
    ap.add_argument("--configs", nargs="+", required=True)
    ap.add_argument("--seeds", nargs="+", type=int, default=[421])
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()

    total = len(args.combos) * len(args.configs) * len(args.seeds)
    done = 0
    for cid in args.combos:
        for cfg_id in args.configs:
            for sd in args.seeds:
                done += 1
                print(f"[{done}/{total}] Running {cid} | {cfg_id} | seed={sd} ...", flush=True)
                run_single_trial(cid, cfg_id, sd, force=args.force)


if __name__ == "__main__":
    main()
