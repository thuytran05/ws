#!/usr/bin/env python3
"""Production Gazebo Harmonic + Nav2 MPPI Omni 22-trial acceptance benchmark on
airport_22_10_c7.sdf (ROS_DOMAIN_ID=42).

CRITICAL ACCEPTANCE INVARIANTS:
- Launches the REAL production `person_tracking/launch/escort_navigation_real.launch.py`
  with NO experimental wrapper and NO override of reactive/corner-pacing parameters.
- Queries live ROS 2 runtime parameters of `/escort_velocity_guard` on every trial and
  verifies exact frozen defaults:
    predictive_fov_enabled=False, deadband_offset=0.40, trim_kp=0.50,
    trim_angular_max=0.15, near_edge_threshold=0.70, near_edge_linear_scale=0.50,
    corner_pacing_enabled=True, corner_pacing_dist_start=1.50,
    corner_pacing_dist_span=0.50, corner_pacing_omega_thresh=0.05,
    corner_pacing_omega_span=0.10, corner_pacing_min_scale=0.30,
    max_linear_x=0.30, max_angular_z=0.20, allow_lateral_y=True.
- Runs all 22 frozen scenarios:
    * C01..C12 (seed 421)
    * H01..H04 (seed 421)
    * S01..S04 (seed 421)
    * C12 additional seeds 422, 423
- Saves atomic per-trial JSON checkpoints after every trial for resume safety.
- Retries bounded infrastructure startup failures (Gazebo/Nav2 startup timeout) up to 2x
  while clearly recording infrastructure retries separately from algorithm outcomes.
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
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.srv import GetParameters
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
from independent_holdout_scenarios import HOLDOUT_COMBO_MAP, HOLDOUT_ROUTES  # noqa: E402
from new_slow_turn_scenarios import NEW_SLOW_COMBO_MAP  # noqa: E402
from run_gazebo_map_benchmark import Map22C7Geometry, _cleanup, wait_until  # noqa: E402
from run_gazebo_reactive_eval import ReactiveGazeboHarness, _spin_loop, summarize_gazebo_trace  # noqa: E402

ALL_ROUTES = {**ROUTES, **HOLDOUT_ROUTES}
ALL_COMBOS = {**COMBO_MAP, **HOLDOUT_COMBO_MAP, **NEW_SLOW_COMBO_MAP}

WORLD_SDF = os.path.join(GZ_PREV_DIR, "worlds", "airport_22_10_c7.sdf")
MAP_YAML = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")

RESULTS_DIR = os.path.join(THIS_DIR, "results")
TRIALS_DIR = os.path.join(RESULTS_DIR, "gazebo_trials")
LOGS_DIR = os.path.join(RESULTS_DIR, "infra_logs")
os.makedirs(TRIALS_DIR, exist_ok=True)
os.makedirs(LOGS_DIR, exist_ok=True)

PROD_CFG_ID = "prod_rx_b40_cp_cont"
PROD_CFG_META = {
    "deadband": 0.40,
    "trim_kp": 0.50,
    "trim_angular_max": 0.15,
    "near_edge_threshold": 0.70,
    "near_edge_linear_scale": 0.50,
    "corner_pacing_enabled": True,
    "corner_pacing_dist_start": 1.50,
    "corner_pacing_dist_span": 0.50,
    "corner_pacing_omega_thresh": 0.05,
    "corner_pacing_omega_span": 0.10,
    "corner_pacing_min_scale": 0.30,
    "predictive_fov_enabled": False,
}

GUARD_PARAM_NAMES = [
    "predictive_fov_enabled",
    "deadband_offset",
    "trim_kp",
    "trim_angular_max",
    "near_edge_threshold",
    "near_edge_linear_scale",
    "corner_pacing_enabled",
    "corner_pacing_dist_start",
    "corner_pacing_dist_span",
    "corner_pacing_omega_thresh",
    "corner_pacing_omega_span",
    "corner_pacing_min_scale",
    "max_linear_x",
    "max_linear_y",
    "allow_lateral_y",
    "max_angular_z",
    "camera_hfov_deg",
    "camera_x_offset",
]


def _extract_param_value(pv):
    t = pv.type
    if t == 1:
        return bool(pv.bool_value)
    if t == 2:
        return int(pv.integer_value)
    if t == 3:
        return float(pv.double_value)
    if t == 4:
        return str(pv.string_value)
    return None


class ProductGazeboHarness(ReactiveGazeboHarness):
    """Extends ReactiveGazeboHarness to read top-level diagnostics directly from
    production VelocityGuardNode `/tracking/guard_status` and query live guard params.
    """

    def __init__(self, combo, route, cfg_id, cfg, gmap, seed):
        super().__init__(combo, route, cfg_id, cfg, gmap, seed)
        self.guard_param_client = self.create_client(GetParameters, "/escort_velocity_guard/get_parameters")

    def query_guard_runtime_params(self, timeout: float = 10.0) -> Dict:
        if not self.guard_param_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("/escort_velocity_guard/get_parameters service unavailable")
        req = GetParameters.Request()
        req.names = list(GUARD_PARAM_NAMES)
        fut = self.guard_param_client.call_async(req)
        if not wait_until(lambda: fut.done(), timeout=timeout):
            raise RuntimeError("Timed out querying /escort_velocity_guard parameters")
        resp = fut.result()
        return {name: _extract_param_value(val) for name, val in zip(GUARD_PARAM_NAMES, resp.values)}

    def _on_tick(self):
        before = len(self.trace)
        super()._on_tick()
        if len(self.trace) > before:
            row = self.trace[-1]
            gs = self.latest_guard_status or {}
            delta_omega = gs.get("delta_omega")
            pace_scale = gs.get("pace_scale")
            cp_active = gs.get("cp_active")
            nav_wz = float(row.get("nav_wz", 0.0))
            gd_wz = float(row.get("gd_wz", 0.0))
            off = float(row.get("offset", 0.0))
            reason = str(row.get("reason", ""))

            near_edge_eff = bool(abs(off) > 0.70)
            w_nav_c = max(-0.20, min(0.20, nav_wz))
            dw = float(delta_omega) if delta_omega is not None else 0.0
            if reason == "NAV2_EDGE_TURNING_CONFLICT_STOP":
                nav_cancelled = True
                nav_reversed = False
            else:
                nav_sig = abs(w_nav_c) > 0.03
                opposing = nav_sig and (dw * w_nav_c < -1e-4)
                nav_reversed = bool(opposing and (gd_wz * w_nav_c < -1e-4))
                nav_cancelled = bool(opposing and (nav_reversed or (abs(gd_wz) <= 0.25 * abs(w_nav_c))))

            row["delta_omega"] = delta_omega
            row["pace_scale"] = pace_scale
            row["cp_active"] = cp_active
            row["near_edge_eff"] = near_edge_eff
            row["nav_cancelled"] = nav_cancelled
            row["nav_reversed"] = nav_reversed


def _verify_runtime_params(rp: Dict):
    expected = {
        "predictive_fov_enabled": False,
        "deadband_offset": 0.40,
        "trim_kp": 0.50,
        "trim_angular_max": 0.15,
        "near_edge_threshold": 0.70,
        "near_edge_linear_scale": 0.50,
        "corner_pacing_enabled": True,
        "corner_pacing_dist_start": 1.50,
        "corner_pacing_dist_span": 0.50,
        "corner_pacing_omega_thresh": 0.05,
        "corner_pacing_omega_span": 0.10,
        "corner_pacing_min_scale": 0.30,
        "max_linear_x": 0.30,
        "max_linear_y": 0.20,
        "allow_lateral_y": True,
        "max_angular_z": 0.20,
        "camera_hfov_deg": 60.0,
        "camera_x_offset": 0.20,
    }
    mismatches = []
    for k, exp_v in expected.items():
        got = rp.get(k)
        if isinstance(exp_v, bool):
            if got is not exp_v:
                mismatches.append(f"{k}: got={got!r} expected={exp_v!r}")
        else:
            if got is None or abs(float(got) - float(exp_v)) > 1e-6:
                mismatches.append(f"{k}: got={got!r} expected={exp_v!r}")
    if mismatches:
        raise RuntimeError("Production VelocityGuardNode runtime parameter mismatch: " + "; ".join(mismatches))


def _run_once(combo_id: str, seed: int, attempt: int) -> Dict:
    combo = ALL_COMBOS[combo_id]
    route = ALL_ROUTES[combo.route_id]
    gmap = Map22C7Geometry(MAP_PGM)

    sx, sy, syaw = route.start_pose
    gx, gy, gyaw = route.goal_pose

    procs, pgids = [], []
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "42"
    rclpy.init()
    node = ProductGazeboHarness(combo, route, PROD_CFG_ID, PROD_CFG_META, gmap, seed)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_stop = threading.Event()
    spin_th = threading.Thread(target=lambda: _spin_loop(ex, spin_stop), daemon=True)
    spin_th.start()

    gz_log_path = os.path.join(LOGS_DIR, f"{combo_id}__s{seed}__att{attempt}__gz.log")
    nav_log_path = os.path.join(LOGS_DIR, f"{combo_id}__s{seed}__att{attempt}__nav.log")
    gz_log_f = open(gz_log_path, "w", encoding="utf-8")
    nav_log_f = open(nav_log_path, "w", encoding="utf-8")

    try:
        p_gz = subprocess.Popen(
            [
                "ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
                "sim:=true", "gui:=false",
                f"world_path:={WORLD_SDF}",
                f"spawn_x:={sx}", f"spawn_y:={sy}", f"spawn_yaw:={syaw}",
            ],
            env=env, stdout=gz_log_f, stderr=subprocess.STDOUT, start_new_session=True,
        )
        procs.append(p_gz); pgids.append(os.getpgid(p_gz.pid))

        if not wait_until(lambda: node.sim_time is not None and node.odom_pose is not None, timeout=40.0):
            raise RuntimeError("INFRA_ERROR: Gazebo base failed to provide /clock and /odom")

        # Launch REAL PRODUCTION escort_navigation_real.launch.py (no experimental overrides!)
        p_nav = subprocess.Popen(
            [
                "ros2", "launch", "person_tracking", "escort_navigation_real.launch.py",
                "use_sim_time:=true",
                f"map:={MAP_YAML}",
            ],
            env=env, stdout=nav_log_f, stderr=subprocess.STDOUT, start_new_session=True,
        )
        procs.append(p_nav); pgids.append(os.getpgid(p_nav.pid))

        if not wait_until(lambda: node.nav_client.wait_for_server(timeout_sec=0.5), timeout=50.0):
            raise RuntimeError("INFRA_ERROR: Nav2 /navigate_to_pose server did not become ready")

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
            "mission_id": f"mis_{combo_id}_{PROD_CFG_ID}",
            "goal_attempt_id": f"att_{combo_id}_{PROD_CFG_ID}",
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
            combo=combo, route=route, cfg_id=PROD_CFG_ID, cfg=PROD_CFG_META, seed=seed,
            terminal=terminal, elapsed_sim=elapsed_sim, elapsed_wall=elapsed_wall,
            sole_pub=pubs, trace=node.trace,
        )
        cp_active_s = sum(float(r.get("dt", 0.05)) for r in node.trace if r.get("cp_active") is True)
        res["cp_active_time_s"] = round(cp_active_s, 3)
        res["runtime_guard_params"] = runtime_params
        res["infra_retries"] = attempt - 1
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
        gz_log_f.close()
        nav_log_f.close()
        # Clean up huge logs for successful startups; keep logs only if failed
        time.sleep(1.5)


def run_trial_with_retry(combo_id: str, seed: int, max_infra_retries: int = 2, force: bool = False) -> Dict:
    out_path = os.path.join(TRIALS_DIR, f"{combo_id}__{PROD_CFG_ID}__s{seed}.json")
    if (not force) and os.path.isfile(out_path):
        with open(out_path, "r", encoding="utf-8") as f:
            d = json.load(f)
        print(
            f"  [CACHED] {combo_id:34s} | s{seed} -> {d['terminal_status']:21s} | t={d['completion_time_s']:5.1f}s",
            flush=True,
        )
        return d

    last_err = None
    for attempt in range(1, max_infra_retries + 2):
        try:
            res = _run_once(combo_id, seed, attempt)
            tmp_path = out_path + ".tmp"
            with open(tmp_path, "w", encoding="utf-8") as f:
                json.dump(
                    res, f,
                    default=lambda o: bool(o) if isinstance(o, np.bool_) else (int(o) if isinstance(o, np.integer) else float(o)),
                )
            os.replace(tmp_path, out_path)
            # Remove verbose startup logs on clean completion to keep directory compact
            for suffix in ("gz", "nav"):
                lp = os.path.join(LOGS_DIR, f"{combo_id}__s{seed}__att{attempt}__{suffix}.log")
                if os.path.isfile(lp):
                    os.remove(lp)
            print(
                f"  [DONE] {combo_id:34s} | s{seed} (att {attempt}) -> {res['terminal_status']:21s} | "
                f"t={res['completion_time_s']:5.1f}s RTF={res['rtf_avg']:.2f} | "
                f"wall={res['loss_wall_occ_s']:4.2f}s geom={res['loss_geom_fov_s']:4.2f}s | "
                f"stop={res['stop_time_s']:4.2f}s cp={res['cp_active_time_s']:4.1f}s | "
                f"TVv={res['tv_vx_per_s']:.3f} TVw={res['tv_wz_per_s']:.3f} | "
                f"can={res['nav_cancel_time_s']:4.2f}s p95={res['p95_abs_offset']:.3f} max={res['max_abs_offset']:.3f}",
                flush=True,
            )
            return res
        except RuntimeError as exc:
            last_err = exc
            if str(exc).startswith("INFRA_ERROR:") and attempt <= max_infra_retries:
                print(
                    f"  [INFRA RETRY {attempt}/{max_infra_retries}] {combo_id} s{seed}: {exc}",
                    flush=True,
                )
                time.sleep(3.0)
                continue
            raise
    raise last_err


def default_22_schedule() -> List[tuple]:
    c_ids = sorted(COMBO_MAP.keys())
    h_ids = sorted(HOLDOUT_COMBO_MAP.keys())
    s_ids = sorted(NEW_SLOW_COMBO_MAP.keys())
    sched = [(cid, 421) for cid in c_ids]
    sched += [(cid, 421) for cid in h_ids]
    sched += [(cid, 421) for cid in s_ids]
    c12_id = [cid for cid in c_ids if cid.startswith("C12_")][0]
    sched += [(c12_id, 422), (c12_id, 423)]
    return sched


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--combos", nargs="+", default=None)
    ap.add_argument("--seeds", nargs="+", type=int, default=[421])
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()

    if args.combos:
        schedule = [(cid, sd) for cid in args.combos for sd in args.seeds]
    else:
        schedule = default_22_schedule()

    total = len(schedule)
    print(f"=== PRODUCTION ACCEPTANCE GAZEBO BENCHMARK ({total} trials, ROS_DOMAIN_ID=42) ===", flush=True)
    for idx, (cid, sd) in enumerate(schedule, start=1):
        print(f"[{idx}/{total}] {cid} | seed={sd} ...", flush=True)
        run_trial_with_retry(cid, sd, max_infra_retries=2, force=args.force)


if __name__ == "__main__":
    main()
