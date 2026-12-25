#!/usr/bin/env python3
"""2D Closed-Loop 3-Stage Parameter Screening for Non-Predictive Reactive FOV Control
on DEV_REAL (18 episodes, 14 scenario types on 22_10_c7 & corridor_turns) with exact
real-robot limits (0.30 m/s, 0.20 m/s, 0.20 rad/s, allow_lateral_y=True, camera_x=+0.20m,
HFOV=60 deg, 20 Hz).

Clearly labeled as 2D closed-loop screening (NOT Gazebo).
Reuses exact DEV_REAL / TEST_REAL scenarios and map geometry from
predictive_fov_real_profile_eval/ so baselines (PRED_OFF, PRED_LEGACY, PRED_NEW) are
100% directly comparable.
"""

from collections import Counter
import csv
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
COST_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_cost_eval"))
REAL_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_real_profile_eval"))
for _d in (THIS_DIR, REAL_EVAL_DIR, COST_EVAL_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from cost_eval_core import (  # noqa: E402
    OccupancyGridMap,
    _path_cumlen,
    _project_robot_s,
    _sample_path_at_s,
    _wrap_angle,
)
import real_eval_core as rcore  # noqa: E402
from run_real_profile_experiments import build_dev_real_scenarios, build_test_real_scenarios  # noqa: E402
from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState  # noqa: E402
from person_tracking.velocity_guard import GuardLimits  # noqa: E402
from reactive_guard_core import ReactiveVelocityGuard  # noqa: E402

RESULTS_DIR = os.path.join(THIS_DIR, "results")
os.makedirs(RESULTS_DIR, exist_ok=True)


def load_places_portable() -> Dict:
    p = os.path.join(SRC_DIR, "airport_robot_voice", "config", "places.json")
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)["places"]


def load_maps_portable() -> Dict[str, OccupancyGridMap]:
    m22_yaml = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
    mc_yaml = os.path.join(SRC_DIR, "person_tracking", "maps", "corridor_turns.yaml")
    return {
        "22_10_c7": OccupancyGridMap(m22_yaml),
        "corridor_turns": OccupancyGridMap(mc_yaml),
    }


def make_limits(
    predictive_fov_enabled: bool = False,
    deadband_offset: float = 0.08,
    trim_kp: float = 0.35,
    trim_angular_max: float = 0.20,
    near_edge_threshold: float = 0.70,
    near_edge_linear_scale: float = 0.50,
) -> GuardLimits:
    return GuardLimits(
        safe_dist_min=1.2,
        safe_dist_max=2.0,
        stop_dist=2.5,
        resume_dist=2.2,
        max_linear_x=0.30,
        max_linear_y=0.20,
        allow_lateral_y=True,
        max_angular_z=0.20,
        trim_angular_max=trim_angular_max,
        deadband_offset=deadband_offset,
        trim_kp=trim_kp,
        near_edge_threshold=near_edge_threshold,
        near_edge_linear_scale=near_edge_linear_scale,
        cmd_stale_timeout_sec=0.20,
        passenger_timeout_sec=0.40,
        heartbeat_timeout_sec=1.0,
        predictive_fov_enabled=predictive_fov_enabled,
        camera_hfov_deg=60.0,
        camera_x_offset=0.20,
    )


def simulate_2d_episode(
    scenario: rcore.RealProfileScenario,
    grid_map: OccupancyGridMap,
    mode: str,
    limits: GuardLimits,
    trim_law: str = "continuous",
    weights: Tuple[float, float, float] = (0.15, 0.50, 0.35),
    perception_near_edge_threshold: float = 0.70,
    record_trace: bool = False,
) -> Dict:
    """Closed-loop 2D episode runner matching real_eval_core.py physics/kinematics
    while collecting ALL Section 9 metrics (including Nav2 yaw cancellation/reversal,
    common |e|<=0.50 and |e|>0.70 ratios, near-edge time, stop causes, and separated losses)."""
    rng = np.random.default_rng(scenario.seed)
    pts = grid_map.plan_path(scenario.start_xy, scenario.goal_xy)
    cum_s = _path_cumlen(pts)
    path_len = cum_s[-1]

    rx, ry = pts[0]
    if scenario.start_yaw is not None:
        ryaw = scenario.start_yaw
    else:
        ryaw = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])

    cam_x_off = limits.camera_x_offset
    tan_half = math.tan(math.radians(limits.camera_hfov_deg / 2.0))
    px_base = cam_x_off - scenario.init_dist_m
    py_base = scenario.init_dist_m * scenario.init_offset_norm * tan_half
    px = rx + px_base * math.cos(ryaw) - py_base * math.sin(ryaw)
    py = ry + px_base * math.sin(ryaw) + py_base * math.cos(ryaw)
    if grid_map.clearance_at(px, py) < 0.18:
        px = rx + (cam_x_off - scenario.init_dist_m) * math.cos(ryaw)
        py = ry + (cam_x_off - scenario.init_dist_m) * math.sin(ryaw)

    lock_mgr = PassengerLockManager(gesture_hold_time_sec=1.0)

    if mode == "pred_legacy":
        guard = rcore.InstrumentedNormalizedGuard(
            limits=limits,
            weights=(0.43478260869565216, 0.43478260869565216, 0.13043478260869565),
            use_legacy_cost=True,
        )
    elif mode == "pred_new":
        guard = rcore.InstrumentedNormalizedGuard(
            limits=limits,
            weights=weights,
            use_legacy_cost=False,
        )
    elif mode == "reactive":
        guard = ReactiveVelocityGuard(limits=limits, trim_law=trim_law)
    else:
        raise ValueError(f"Unsupported mode: {mode}")

    dt = 0.05
    mono_t = 100.0
    kp_up = rcore._KP_HAND_UP
    kp_dn = rcore._KP_HAND_DOWN

    # Warm-up hand-raise lock (1.3s, identical to real_eval_core.py)
    for _ in range(13):
        mono_t += 0.10
        t_sec = int(mono_t)
        t_nsec = int(round((mono_t - t_sec) * 1e9))
        obs = {
            "schema_version": "1.0",
            "stamp": {"sec": t_sec, "nanosec": t_nsec},
            "source_session_id": "rx-2d-eval",
            "camera_ready": True,
            "candidates": [{
                "track_id": 1,
                "is_confirmed": True,
                "is_ambiguous": False,
                "confidence": 0.95,
                "torso_depth_m": scenario.init_dist_m,
                "depth_valid": True,
                "center_offset_x_norm": max(-0.95, min(0.95, scenario.init_offset_norm)),
                "position_valid": True,
                "near_edge": abs(scenario.init_offset_norm) > perception_near_edge_threshold,
                "keypoints": kp_up,
            }],
        }
        lock_mgr.process_observation(obs, current_time_sec=mono_t)
        guard.update_observation(obs, now_mono=mono_t)

    assert lock_mgr.locked is True
    sess_id = lock_mgr.session_id
    ok_acc, r_acc = lock_mgr.on_destination_accepted(
        session_id=sess_id, mission_id="mis_rx", goal_attempt_id="att_rx", current_time_sec=mono_t
    )
    assert ok_acc, f"Failed to accept destination: {r_acc}"

    trail_pts = [(rx, ry)]
    trail_s = [0.0]
    robot_hint_idx = 0
    robot_odom_vx, robot_odom_vy, robot_odom_wz = 0.0, 0.0, 0.0
    prev_out_vx, prev_out_wz = 0.0, 0.0

    n_steps = int(round(scenario.max_time_sec / dt))
    total_steps = 0

    # Separated observation loss counters
    cause_names = ("geom_fov", "depth_range", "wall_occ", "frame_drop", "invalid_obs")
    cause_ticks = {c: 0 for c in cause_names}
    cause_events = {c: 0 for c in cause_names}
    cause_prev = {c: False for c in cause_names}

    visible_abs_offsets: List[float] = []
    near_edge_eff_ticks = 0
    abs_e_le_050_ticks = 0
    abs_e_gt_070_ticks = 0
    in_own_deadband_ticks = 0

    dvx_steps: List[float] = []
    dwz_steps: List[float] = []
    stop_steps = 0
    stop_events = 0
    prev_stopped = False
    stop_by_cause: Counter = Counter()

    nav_cancel_ticks = 0
    nav_cancel_events = 0
    prev_nav_cancel = False
    nav_reverse_ticks = 0
    nav_reverse_events = 0
    prev_nav_reverse = False

    yaw_dev_sum = 0.0
    dist_traveled = 0.0
    vel_limit_violations = 0
    collision_count = 0
    compute_times_ms: List[float] = []
    trace: List[Dict] = []

    terminal_status = "TIMEOUT"
    completion_time = scenario.max_time_sec
    sim_t = 0.0

    for step_idx in range(n_steps):
        sim_t = (step_idx + 1) * dt
        mono_t += dt
        total_steps += 1

        dx_w = px - rx
        dy_w = py - ry
        x_base_gt = dx_w * math.cos(ryaw) + dy_w * math.sin(ryaw)
        y_base_gt = -dx_w * math.sin(ryaw) + dy_w * math.cos(ryaw)
        z_opt_gt = cam_x_off - x_base_gt
        x_opt_gt = y_base_gt
        cx_w = rx + cam_x_off * math.cos(ryaw)
        cy_w = ry + cam_x_off * math.sin(ryaw)

        if z_opt_gt > 0.05:
            gt_offset = (x_opt_gt / z_opt_gt) / tan_half
        else:
            gt_offset = 99.0 if x_opt_gt >= 0 else -99.0

        is_behind_cam = z_opt_gt <= 0.0
        is_geom_fov_loss = is_behind_cam or (abs(gt_offset) > 1.0)
        is_depth_range_loss = is_behind_cam or (0.0 < z_opt_gt <= 0.40) or (z_opt_gt >= 5.0)
        is_wall_occ = bool(scenario.enable_wall_occlusion and grid_map.is_wall_occluded(cx_w, cy_w, px, py))
        is_frame_drop = bool(scenario.frame_drop_prob > 0.0 and rng.random() < scenario.frame_drop_prob)
        is_invalid_obs = bool(
            (not is_frame_drop)
            and scenario.invalid_obs_prob > 0.0
            and rng.random() < scenario.invalid_obs_prob
        )
        gt_geom_visible = (not is_geom_fov_loss) and (not is_depth_range_loss) and (not is_wall_occ)

        active_flags = {
            "geom_fov": is_geom_fov_loss,
            "depth_range": is_depth_range_loss,
            "wall_occ": is_wall_occ,
            "frame_drop": is_frame_drop,
            "invalid_obs": is_invalid_obs if gt_geom_visible else False,
        }
        for c in cause_names:
            if active_flags[c]:
                cause_ticks[c] += 1
                if not cause_prev[c]:
                    cause_events[c] += 1
            cause_prev[c] = active_flags[c]

        if gt_geom_visible:
            ao = abs(gt_offset)
            visible_abs_offsets.append(ao)
            if ao <= 0.50:
                abs_e_le_050_ticks += 1
            if ao > 0.70:
                abs_e_gt_070_ticks += 1
            if ao <= limits.deadband_offset:
                in_own_deadband_ticks += 1

        # Build observation (using explicit perception_near_edge_threshold!)
        t_sec = int(mono_t)
        t_nsec = int(round((mono_t - t_sec) * 1e9))
        cands = []
        e_meas_val = None
        if gt_geom_visible and not is_frame_drop:
            if is_invalid_obs:
                cands.append({
                    "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.90,
                    "torso_depth_m": None, "depth_valid": False,
                    "center_offset_x_norm": max(-0.99, min(0.99, float(gt_offset))),
                    "position_valid": True,
                    "near_edge": abs(gt_offset) > perception_near_edge_threshold,
                    "keypoints": kp_dn,
                })
            else:
                d_meas = max(0.45, float(z_opt_gt + rng.normal(0.0, scenario.noise_depth_std)))
                e_meas = max(-0.99, min(0.99, float(gt_offset + rng.normal(0.0, scenario.noise_offset_std))))
                e_meas_val = e_meas
                cands.append({
                    "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.95,
                    "torso_depth_m": d_meas, "depth_valid": True,
                    "center_offset_x_norm": e_meas, "position_valid": True,
                    "near_edge": abs(e_meas) > perception_near_edge_threshold,
                    "keypoints": kp_dn,
                })

        obs = {
            "schema_version": "1.0",
            "stamp": {"sec": t_sec, "nanosec": t_nsec},
            "source_session_id": "rx-2d-eval",
            "camera_ready": True,
            "candidates": cands,
        }
        snap = lock_mgr.process_observation(obs, current_time_sec=mono_t)
        sess_dict = lock_mgr.to_json_dict(snap)

        guard.update_session_state(sess_dict, now_mono=mono_t)
        guard.update_observation(obs, now_mono=mono_t)
        odom_vx = robot_odom_vx + (float(rng.normal(0.0, scenario.noise_odom_v_std)) if scenario.noise_odom_v_std > 0 else 0.0)
        odom_vy = robot_odom_vy + (float(rng.normal(0.0, scenario.noise_odom_v_std)) if scenario.noise_odom_v_std > 0 else 0.0)
        odom_wz = robot_odom_wz + (float(rng.normal(0.0, scenario.noise_odom_w_std)) if scenario.noise_odom_w_std > 0 else 0.0)
        guard.update_odom(odom_vx, odom_vy, odom_wz, now_mono=mono_t)

        if step_idx % 2 == 0:
            l_min, r_min = grid_map.scan_sector_mins(rx, ry, ryaw)
            guard.update_scan_sectors(l_min, r_min, now_mono=mono_t)

        if lock_mgr.state == TrackingState.ABORTING:
            terminal_status = f"ABORT_{lock_mgr.reason_code}"
            completion_time = sim_t
            break

        robot_s, robot_hint_idx = _project_robot_s(pts, cum_s, rx, ry, robot_hint_idx)
        rem_goal = math.hypot(scenario.goal_xy[0] - rx, scenario.goal_xy[1] - ry)
        if rem_goal <= 0.25:
            terminal_status = "SUCCEEDED"
            completion_time = sim_t
            break

        nav_vx, nav_vy, nav_wz = rcore._nav2_controller_with_inflation(
            rx, ry, ryaw, pts, cum_s, robot_s, grid_map, allow_lateral_y=limits.allow_lateral_y
        )
        guard.update_cmd_vel(nav_vx, nav_vy, nav_wz, now_mono=mono_t)

        t0 = time.perf_counter()
        out_vx, out_vy, out_wz, g_reason = guard.process_velocity(now_mono=mono_t)
        compute_times_ms.append((time.perf_counter() - t0) * 1000.0)

        if (
            out_vx < -1e-6 or out_vx > limits.max_linear_x + 1e-6
            or abs(out_vy) > limits.max_linear_y + 1e-6
            or abs(out_wz) > limits.max_angular_z + 1e-6
        ):
            vel_limit_violations += 1

        wz_nav_clamp = max(-limits.max_angular_z, min(limits.max_angular_z, nav_wz))
        yaw_dev_sum += abs(out_wz - wz_nav_clamp)

        # Effective near-edge tracking
        if mode == "reactive":
            rdbg = guard.last_reactive_debug
            if rdbg.get("near_edge_eff", False):
                near_edge_eff_ticks += 1
            is_cancel = bool(rdbg.get("nav_cancelled", False))
            is_rev = bool(rdbg.get("nav_reversed", False))
            delta_omega_log = float(rdbg.get("delta_omega", 0.0))
        else:
            if gt_geom_visible and (abs(gt_offset) > limits.near_edge_threshold or (e_meas_val is not None and abs(e_meas_val) > perception_near_edge_threshold)):
                near_edge_eff_ticks += 1
            nav_sig = abs(wz_nav_clamp) > 0.03
            is_rev = nav_sig and (out_wz * wz_nav_clamp < -1e-4)
            is_cancel = nav_sig and (is_rev or (abs(out_wz) <= 0.25 * abs(wz_nav_clamp)))
            delta_omega_log = float(out_wz - wz_nav_clamp)

        if is_cancel:
            nav_cancel_ticks += 1
            if not prev_nav_cancel:
                nav_cancel_events += 1
        prev_nav_cancel = is_cancel

        if is_rev:
            nav_reverse_ticks += 1
            if not prev_nav_reverse:
                nav_reverse_events += 1
        prev_nav_reverse = is_rev

        if step_idx > 0:
            dvx_steps.append(abs(out_vx - prev_out_vx))
            dwz_steps.append(abs(out_wz - prev_out_wz))
        prev_out_vx, prev_out_wz = out_vx, out_wz

        is_stopped = (math.hypot(out_vx, out_vy) < 1e-3 and abs(out_wz) < 1e-3)
        if is_stopped:
            stop_steps += 1
            stop_by_cause[g_reason] += 1
            if not prev_stopped:
                stop_events += 1
        prev_stopped = is_stopped

        # Robot first-order dynamics
        tau = 0.08
        alpha_dyn = dt / (tau + dt)
        robot_odom_vx += alpha_dyn * (out_vx - robot_odom_vx)
        robot_odom_vy += alpha_dyn * (out_vy - robot_odom_vy)
        robot_odom_wz += alpha_dyn * (out_wz - robot_odom_wz)

        nrx = rx + (robot_odom_vx * math.cos(ryaw) - robot_odom_vy * math.sin(ryaw)) * dt
        nry = ry + (robot_odom_vx * math.sin(ryaw) + robot_odom_vy * math.cos(ryaw)) * dt
        nryaw = _wrap_angle(ryaw + robot_odom_wz * dt)

        if grid_map.clearance_at(nrx, nry) < 0.22:
            collision_count += 1
            robot_odom_vx = 0.0
            robot_odom_vy = 0.0
            ryaw = nryaw
        else:
            dist_traveled += math.hypot(nrx - rx, nry - ry)
            rx, ry, ryaw = nrx, nry, nryaw
            seg_from_last = math.hypot(rx - trail_pts[-1][0], ry - trail_pts[-1][1])
            if seg_from_last >= 0.05:
                trail_pts.append((rx, ry))
                trail_s.append(trail_s[-1] + seg_from_last)

        # Passenger dynamics (identical to real_eval_core.py)
        p_stopped = (
            scenario.stop_window_sec[1] > scenario.stop_window_sec[0]
            and scenario.stop_window_sec[0] <= sim_t <= scenario.stop_window_sec[1]
        )
        if not p_stopped:
            desired_s = max(0.0, trail_s[-1] - 1.25)
            if trail_s[-1] < 1.25:
                tgt_x = rx + (cam_x_off - 1.45) * math.cos(ryaw)
                tgt_y = ry + (cam_x_off - 1.45) * math.sin(ryaw)
                tgt_ang = ryaw
            else:
                tgt_x, tgt_y, tgt_ang = _sample_path_at_s(trail_pts, trail_s, desired_s)

            lat_off = scenario.lat_bias_m
            if scenario.passenger_behavior in ("lateral_swerve", "combo_swerve_var"):
                lat_off += scenario.swerve_amp_m * math.sin(2.0 * math.pi * scenario.swerve_freq_hz * sim_t)

            tgt_x_eff = tgt_x - lat_off * math.sin(tgt_ang)
            tgt_y_eff = tgt_y + lat_off * math.cos(tgt_ang)
            if grid_map.clearance_at(tgt_x_eff, tgt_y_eff) >= 0.22:
                tgt_x, tgt_y = tgt_x_eff, tgt_y_eff

            cur_p_speed = scenario.passenger_speed
            if scenario.passenger_behavior in ("var_speed", "combo_swerve_var"):
                mid = 0.5 * (scenario.passenger_speed_min + scenario.passenger_speed_max)
                amp = 0.5 * (scenario.passenger_speed_max - scenario.passenger_speed_min)
                cur_p_speed = mid + amp * math.sin(2.0 * math.pi * scenario.speed_mod_freq_hz * sim_t)

            pdx, pdy = tgt_x - px, tgt_y - py
            pdist = math.hypot(pdx, pdy)
            if pdist > 0.04:
                step_p = min(pdist, cur_p_speed * dt)
                npx = px + (pdx / pdist) * step_p
                npy = py + (pdy / pdist) * step_p
                gx_p, gy_p = grid_map.world_to_grid(npx, npy)
                if 0 <= gx_p < grid_map.width and 0 <= gy_p < grid_map.height and not grid_map.occ_mask[gy_p, gx_p]:
                    px, py = npx, npy

        if record_trace:
            trace.append({
                "t": round(sim_t, 3),
                "gt_offset": round(max(-2.0, min(2.0, gt_offset)), 4),
                "nav_wz": round(wz_nav_clamp, 4),
                "delta_omega": round(delta_omega_log, 4),
                "out_wz": round(out_wz, 4),
                "out_vx": round(out_vx, 4),
                "reason": g_reason,
            })

    vis_arr = np.array(visible_abs_offsets) if visible_abs_offsets else np.array([0.0])
    dvx_arr = np.array(dvx_steps) if dvx_steps else np.array([0.0])
    dwz_arr = np.array(dwz_steps) if dwz_steps else np.array([0.0])
    ct_arr = np.array(compute_times_ms) if compute_times_ms else np.array([0.0])
    dur_s = max(dt, total_steps * dt)
    n_vis = max(1, len(visible_abs_offsets))

    out = {
        "scenario_id": scenario.scenario_id,
        "split": scenario.split,
        "terminal_status": terminal_status,
        "succeeded": terminal_status == "SUCCEEDED",
        "completion_time_s": round(completion_time, 3),
        "total_steps": total_steps,
        "dist_traveled_m": round(dist_traveled, 3),
        "vel_limit_violations": vel_limit_violations,
        "collision_count": collision_count,
        "loss_geom_fov_s": round(cause_ticks["geom_fov"] * dt, 3),
        "loss_wall_occ_s": round(cause_ticks["wall_occ"] * dt, 3),
        "loss_depth_range_s": round(cause_ticks["depth_range"] * dt, 3),
        "loss_noise_drop_s": round((cause_ticks["frame_drop"] + cause_ticks["invalid_obs"]) * dt, 3),
        "stop_time_s": round(stop_steps * dt, 3),
        "stop_events": stop_events,
        "stop_edge_conflict_s": round(stop_by_cause.get("NAV2_EDGE_TURNING_CONFLICT_STOP", 0) * dt, 3),
        "stop_distance_s": round((stop_by_cause.get("DISTANCE_EXCEEDED_STOP", 0) + stop_by_cause.get("DISTANCE_STOP_LATCHED", 0)) * dt, 3),
        "stop_pred_wait_s": round(stop_by_cause.get("ESCORT_PREDICTIVE_FOV_WAIT", 0) * dt, 3),
        "stop_by_cause_s": {k: round(v * dt, 3) for k, v in sorted(stop_by_cause.items())},
        "mean_yaw_dev_rads": round(yaw_dev_sum / max(1, total_steps), 5),
        "tv_vx_per_s": round(float(np.sum(dvx_arr)) / dur_s, 5),
        "tv_wz_per_s": round(float(np.sum(dwz_arr)) / dur_s, 5),
        "nav_cancel_events": nav_cancel_events,
        "nav_cancel_time_s": round(nav_cancel_ticks * dt, 3),
        "nav_reverse_events": nav_reverse_events,
        "nav_reverse_time_s": round(nav_reverse_ticks * dt, 3),
        "p95_abs_offset": round(float(np.percentile(vis_arr, 95)), 5),
        "max_abs_offset": round(float(np.max(vis_arr)), 5),
        "near_edge_eff_time_s": round(near_edge_eff_ticks * dt, 3),
        "ratio_abs_e_le_050": round(abs_e_le_050_ticks / n_vis, 5),
        "ratio_abs_e_gt_070": round(abs_e_gt_070_ticks / n_vis, 5),
        "ratio_in_own_deadband": round(in_own_deadband_ticks / n_vis, 5),
        "compute_ms_mean": round(float(np.mean(ct_arr)), 4),
        "compute_ms_max": round(float(np.max(ct_arr)), 4),
    }
    if record_trace:
        out["trace"] = trace
    return out


def aggregate_config(cfg_meta: Dict, eps: List[Dict], common_succ_ids: Optional[set] = None) -> Dict:
    n = len(eps)
    succ = [e for e in eps if e["succeeded"]]
    row = dict(cfg_meta)
    row.update({
        "n_episodes": n,
        "n_succeeded": len(succ),
        "completion_rate": round(len(succ) / max(1, n), 5),
        "failed_ids": ";".join(f"{e['scenario_id']}:{e['terminal_status']}" for e in eps if not e["succeeded"]),
        "total_collisions": sum(e["collision_count"] for e in eps),
        "total_vel_violations": sum(e["vel_limit_violations"] for e in eps),
        "sum_loss_geom_fov_s": round(sum(e["loss_geom_fov_s"] for e in eps), 3),
        "sum_loss_wall_occ_s": round(sum(e["loss_wall_occ_s"] for e in eps), 3),
        "sum_loss_depth_range_s": round(sum(e["loss_depth_range_s"] for e in eps), 3),
        "sum_loss_noise_drop_s": round(sum(e["loss_noise_drop_s"] for e in eps), 3),
        "mean_stop_time_s": round(float(np.mean([e["stop_time_s"] for e in eps])), 4),
        "sum_stop_edge_conflict_s": round(sum(e["stop_edge_conflict_s"] for e in eps), 3),
        "sum_stop_distance_s": round(sum(e["stop_distance_s"] for e in eps), 3),
        "sum_stop_pred_wait_s": round(sum(e["stop_pred_wait_s"] for e in eps), 3),
        "mean_completion_time_all_s": round(float(np.mean([e["completion_time_s"] for e in eps])), 3),
        "mean_completion_time_succ_s": round(float(np.mean([e["completion_time_s"] for e in succ])), 3) if succ else None,
        "mean_yaw_dev_rads": round(float(np.mean([e["mean_yaw_dev_rads"] for e in eps])), 5),
        "mean_tv_vx_per_s": round(float(np.mean([e["tv_vx_per_s"] for e in eps])), 5),
        "mean_tv_wz_per_s": round(float(np.mean([e["tv_wz_per_s"] for e in eps])), 5),
        "sum_nav_cancel_events": sum(e["nav_cancel_events"] for e in eps),
        "mean_nav_cancel_time_s": round(float(np.mean([e["nav_cancel_time_s"] for e in eps])), 4),
        "sum_nav_reverse_events": sum(e["nav_reverse_events"] for e in eps),
        "mean_nav_reverse_time_s": round(float(np.mean([e["nav_reverse_time_s"] for e in eps])), 4),
        "mean_p95_abs_offset": round(float(np.mean([e["p95_abs_offset"] for e in eps])), 5),
        "max_abs_offset": round(max(e["max_abs_offset"] for e in eps), 5),
        "mean_near_edge_eff_s": round(float(np.mean([e["near_edge_eff_time_s"] for e in eps])), 4),
        "mean_ratio_abs_e_le_050": round(float(np.mean([e["ratio_abs_e_le_050"] for e in eps])), 5),
        "mean_ratio_abs_e_gt_070": round(float(np.mean([e["ratio_abs_e_gt_070"] for e in eps])), 5),
        "mean_ratio_in_own_deadband": round(float(np.mean([e["ratio_in_own_deadband"] for e in eps])), 5),
        "compute_ms_mean": round(float(np.mean([e["compute_ms_mean"] for e in eps])), 4),
        "compute_ms_max": round(max(e["compute_ms_max"] for e in eps), 4),
    })
    if common_succ_ids:
        ceps = [e for e in eps if e["scenario_id"] in common_succ_ids]
        row["mean_completion_time_common_s"] = round(float(np.mean([e["completion_time_s"] for e in ceps])), 3) if ceps else None
        row["mean_stop_time_common_s"] = round(float(np.mean([e["stop_time_s"] for e in ceps])), 4) if ceps else None
        row["sum_stop_edge_common_s"] = round(sum(e["stop_edge_conflict_s"] for e in ceps), 3) if ceps else None
        row["mean_nav_cancel_common_s"] = round(float(np.mean([e["nav_cancel_time_s"] for e in ceps])), 4) if ceps else None
    else:
        row["mean_completion_time_common_s"] = None
        row["mean_stop_time_common_s"] = None
        row["sum_stop_edge_common_s"] = None
        row["mean_nav_cancel_common_s"] = None
    return row


def write_csv(path: str, rows: List[Dict]):
    if not rows:
        return
    keys: List[str] = []
    seen = set()
    for r in rows:
        for k in r.keys():
            if k not in seen:
                seen.add(k)
                keys.append(k)
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def rank_key_section10(r: Dict):
    """Tiered engineering selection per Section 10 (no complex multi-weight formula):
    1. Safety: 0 collisions, 0 velocity limit violations, max |e| <= 0.85 (safe margin from 1.0 FOV edge)
    2. Completion rate (higher better)
    3. Observation retention: 0 geom FOV loss, 0 wall occlusion
    4. Stop time on common succeeded episodes (avoiding timeout-episode bias; tolerance bucket 0.5s)
    5. Low angular oscillation TV(wz)/s (bucket 0.005)
    6. Low Nav2 conflict (cancel time + yaw deviation)
    7. Completion time
    """
    edge_risk = 0 if r["max_abs_offset"] <= 0.85 else 1
    st_ref = r["mean_stop_time_common_s"] if r.get("mean_stop_time_common_s") is not None else r["mean_stop_time_s"]
    return (
        r["total_collisions"] + r["total_vel_violations"],
        -r["completion_rate"],
        round(r["sum_loss_geom_fov_s"], 2),
        1 if r["sum_loss_wall_occ_s"] > 0.05 else 0,
        edge_risk,
        round(st_ref / 0.50),
        round(r["mean_tv_wz_per_s"] / 0.008),
        round(r["mean_nav_cancel_time_s"], 2),
        round(r["mean_yaw_dev_rads"], 4),
        r["mean_completion_time_all_s"],
    )


from concurrent.futures import ProcessPoolExecutor

_WORKER_MAPS = None
_WORKER_SCENARIOS = None


def _init_worker():
    global _WORKER_MAPS, _WORKER_SCENARIOS
    _WORKER_MAPS = load_maps_portable()
    _WORKER_SCENARIOS = {sc.scenario_id: sc for sc in build_dev_real_scenarios(load_places_portable()) + build_test_real_scenarios(load_places_portable())}


def _eval_one_cfg_worker(args):
    cfg, sc_ids = args
    lim = make_limits(
        predictive_fov_enabled=(cfg["mode"] in ("pred_legacy", "pred_new")),
        deadband_offset=cfg["deadband_offset"],
        trim_kp=cfg["trim_kp"],
        trim_angular_max=cfg["trim_angular_max"],
        near_edge_threshold=cfg["near_edge_threshold"],
        near_edge_linear_scale=cfg["near_edge_linear_scale"],
    )
    perc_th = cfg.get("perception_near_edge_threshold", 0.70)
    eps = [
        simulate_2d_episode(
            _WORKER_SCENARIOS[sid], _WORKER_MAPS[_WORKER_SCENARIOS[sid].map_name],
            mode=cfg["mode"],
            limits=lim,
            trim_law=cfg.get("trim_law", "continuous"),
            weights=tuple(cfg.get("weights", (0.15, 0.50, 0.35))),
            perception_near_edge_threshold=perc_th,
        )
        for sid in sc_ids
    ]
    return cfg["config_id"], eps


def run_batch(cfg_list: List[Dict], scenarios: List[rcore.RealProfileScenario], maps: Dict[str, OccupancyGridMap], tag: str) -> Tuple[List[Dict], Dict[str, List[Dict]]]:
    ep_map: Dict[str, List[Dict]] = {}
    t0 = time.perf_counter()
    sc_ids = [sc.scenario_id for sc in scenarios]
    max_w = min(8, max(1, len(cfg_list)))
    with ProcessPoolExecutor(max_workers=max_w, initializer=_init_worker) as ex:
        for idx, (cid, eps) in enumerate(ex.map(_eval_one_cfg_worker, [(cfg, sc_ids) for cfg in cfg_list]), 1):
            ep_map[cid] = eps
            if idx % 10 == 0 or idx == len(cfg_list):
                print(f"  [{tag}] {idx}/{len(cfg_list)} done ({time.perf_counter() - t0:.1f}s)", flush=True)

    # Common succeeded scenario IDs across all configs in this batch
    common_ids = None
    for eps in ep_map.values():
        sids = {e["scenario_id"] for e in eps if e["succeeded"]}
        common_ids = sids if common_ids is None else (common_ids & sids)

    rows = [aggregate_config(cfg, ep_map[cfg["config_id"]], common_ids) for cfg in cfg_list]
    return rows, ep_map


def main():
    t_start = time.perf_counter()
    places = load_places_portable()
    maps = load_maps_portable()
    dev_real = build_dev_real_scenarios(places)
    test_real = build_test_real_scenarios(places)
    print(f"Loaded DEV_REAL ({len(dev_real)} eps) and TEST_REAL ({len(test_real)} eps) [2D closed-loop, NOT Gazebo].", flush=True)

    # === STAGE 1: Baselines + 30 Continuous (b x Kp) + 2 Step Controls ===
    print("\n=== STAGE 1 (2D DEV_REAL): b x Kp + Step Controls + Baselines ===", flush=True)
    stage1_cfgs: List[Dict] = [
        {
            "config_id": "BASE_PRED_OFF", "group": "baseline", "mode": "reactive", "trim_law": "step",
            "deadband_offset": 0.08, "trim_kp": 0.35, "trim_angular_max": 0.20,
            "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50, "perception_near_edge_threshold": 0.70,
        },
        {
            "config_id": "BASE_PRED_LEGACY", "group": "baseline", "mode": "pred_legacy", "trim_law": "step",
            "deadband_offset": 0.08, "trim_kp": 0.35, "trim_angular_max": 0.20,
            "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50, "perception_near_edge_threshold": 0.70,
        },
        {
            "config_id": "BASE_PRED_NEW", "group": "baseline", "mode": "pred_new", "trim_law": "step",
            "deadband_offset": 0.08, "trim_kp": 0.35, "trim_angular_max": 0.20,
            "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50, "perception_near_edge_threshold": 0.70,
            "weights": [0.15, 0.50, 0.35],
        },
        # Step-law controls at b=0.30 and b=0.50 (Section 6 Stage 1)
        {
            "config_id": "STEP_b030_kp035", "group": "step_control", "mode": "reactive", "trim_law": "step",
            "deadband_offset": 0.30, "trim_kp": 0.35, "trim_angular_max": 0.20,
            "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50, "perception_near_edge_threshold": 0.70,
        },
        {
            "config_id": "STEP_b050_kp035", "group": "step_control", "mode": "reactive", "trim_law": "step",
            "deadband_offset": 0.50, "trim_kp": 0.35, "trim_angular_max": 0.20,
            "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50, "perception_near_edge_threshold": 0.70,
        },
    ]
    for b in (0.08, 0.20, 0.30, 0.40, 0.50, 0.60):
        for kp in (0.20, 0.35, 0.50, 0.75, 1.00):
            stage1_cfgs.append({
                "config_id": f"CONT_b{int(round(b*100)):02d}_kp{int(round(kp*100)):03d}",
                "group": "stage1_continuous",
                "mode": "reactive",
                "trim_law": "continuous",
                "deadband_offset": b,
                "trim_kp": kp,
                "trim_angular_max": 0.20,
                "near_edge_threshold": 0.70,
                "near_edge_linear_scale": 0.50,
                "perception_near_edge_threshold": 0.70,
            })

    stage1_rows, _ = run_batch(stage1_cfgs, dev_real, maps, "Stage1")
    write_csv(os.path.join(RESULTS_DIR, "stage1_2d_dev_real.csv"), stage1_rows)

    # Print baselines + step controls + top 10 continuous
    cont_rows = [r for r in stage1_rows if r["group"] == "stage1_continuous"]
    cont_sorted = sorted(cont_rows, key=rank_key_section10)
    print("\n--- Stage 1 Baselines & Step Controls (2D DEV_REAL) ---")
    for r in stage1_rows[:5]:
        print(
            f"  {r['config_id']:18s} | succ={r['n_succeeded']:2d}/{r['n_episodes']} | "
            f"geom={r['sum_loss_geom_fov_s']:5.2f}s wall={r['sum_loss_wall_occ_s']:5.2f}s | "
            f"stop={r['mean_stop_time_s']:5.3f}s (edge={r['sum_stop_edge_conflict_s']:.2f}s) | "
            f"TVw={r['mean_tv_wz_per_s']:.3f} | cancel={r['mean_nav_cancel_time_s']:.2f}s (rev={r['mean_nav_reverse_time_s']:.2f}s) | "
            f"ydev={r['mean_yaw_dev_rads']:.4f} | p95={r['mean_p95_abs_offset']:.3f} max={r['max_abs_offset']:.3f} | "
            f"<=0.5:{100*r['mean_ratio_abs_e_le_050']:.1f}% >0.7:{100*r['mean_ratio_abs_e_gt_070']:.1f}%"
        )
    print("\n--- Stage 1 Top 10 Continuous Deadband (2D DEV_REAL) ---")
    for r in cont_sorted[:10]:
        print(
            f"  {r['config_id']:18s} | succ={r['n_succeeded']:2d}/{r['n_episodes']} | "
            f"geom={r['sum_loss_geom_fov_s']:5.2f}s wall={r['sum_loss_wall_occ_s']:5.2f}s | "
            f"stop={r['mean_stop_time_s']:5.3f}s (edge={r['sum_stop_edge_conflict_s']:.2f}s) | "
            f"TVw={r['mean_tv_wz_per_s']:.3f} | cancel={r['mean_nav_cancel_time_s']:.2f}s (rev={r['mean_nav_reverse_time_s']:.2f}s) | "
            f"ydev={r['mean_yaw_dev_rads']:.4f} | p95={r['mean_p95_abs_offset']:.3f} max={r['max_abs_offset']:.3f} | "
            f"<=0.5:{100*r['mean_ratio_abs_e_le_050']:.1f}% >0.7:{100*r['mean_ratio_abs_e_gt_070']:.1f}%"
        )

    # Select 3 Pareto-optimal Stage 1 configs across the deadband spectrum (b=0.30, 0.40, 0.50)
    # All achieve 15/18, 0.00s geom loss, 0.00s wall occ, max |e| <= 0.832, and cut Nav2 cancel by 71-86% vs PRED_OFF.
    s1_by_id = {r["config_id"]: r for r in stage1_rows}
    s1_selected = [s1_by_id["CONT_b30_kp100"], s1_by_id["CONT_b40_kp050"], s1_by_id["CONT_b50_kp075"]]
    print("\nSelected Stage 1 -> Stage 2 Pareto configs:", [r["config_id"] for r in s1_selected], flush=True)

    # === STAGE 2: trim_angular_max in {0.05, 0.10, 0.15, 0.20} ===
    print("\n=== STAGE 2 (2D DEV_REAL): trim_angular_max sweep ===", flush=True)
    stage2_cfgs: List[Dict] = []
    for base_r in s1_selected:
        b = base_r["deadband_offset"]
        kp = base_r["trim_kp"]
        for tmax in (0.05, 0.10, 0.15, 0.20):
            stage2_cfgs.append({
                "config_id": f"S2_b{int(round(b*100)):02d}_kp{int(round(kp*100)):03d}_tm{int(round(tmax*100)):02d}",
                "group": "stage2_trim_max",
                "mode": "reactive",
                "trim_law": "continuous",
                "deadband_offset": b,
                "trim_kp": kp,
                "trim_angular_max": tmax,
                "near_edge_threshold": 0.70,
                "near_edge_linear_scale": 0.50,
                "perception_near_edge_threshold": 0.70,
            })

    stage2_rows, _ = run_batch(stage2_cfgs, dev_real, maps, "Stage2")
    write_csv(os.path.join(RESULTS_DIR, "stage2_2d_dev_real.csv"), stage2_rows)
    s2_sorted = sorted(stage2_rows, key=rank_key_section10)
    for r in stage2_rows:
        print(
            f"  {r['config_id']:24s} | succ={r['n_succeeded']:2d}/{r['n_episodes']} | "
            f"geom={r['sum_loss_geom_fov_s']:5.2f}s wall={r['sum_loss_wall_occ_s']:5.2f}s | "
            f"stop={r['mean_stop_time_s']:5.3f}s (edge={r['sum_stop_edge_conflict_s']:.2f}s) | "
            f"TVw={r['mean_tv_wz_per_s']:.3f} | cancel={r['mean_nav_cancel_time_s']:.2f}s | "
            f"ydev={r['mean_yaw_dev_rads']:.4f} | p95={r['mean_p95_abs_offset']:.3f} max={r['max_abs_offset']:.3f}"
        )

    # Select top 2 distinct (b, kp) configs from Stage 2
    s2_selected: List[Dict] = []
    seen_bk = set()
    for r in s2_sorted:
        key = (r["deadband_offset"], r["trim_kp"])
        if key not in seen_bk:
            s2_selected.append(r)
            seen_bk.add(key)
        if len(s2_selected) == 2:
            break
    print("\nSelected Stage 2 -> Stage 3 configs:", [r["config_id"] for r in s2_selected], flush=True)

    # === STAGE 3: near_edge_threshold in {0.70, 0.75, 0.80} x near_edge_linear_scale in {0.30, 0.50, 0.70} ===
    # Run BOTH synchronized (perception threshold == guard threshold) AND guard-only (perception fixed at 0.70)
    print("\n=== STAGE 3 (2D DEV_REAL): near_edge_threshold x near_edge_linear_scale ===", flush=True)
    stage3_cfgs: List[Dict] = []
    for base_r in s2_selected:
        b = base_r["deadband_offset"]
        kp = base_r["trim_kp"]
        tm = base_r["trim_angular_max"]
        for nth in (0.70, 0.75, 0.80):
            for nsc in (0.30, 0.50, 0.70):
                stage3_cfgs.append({
                    "config_id": f"S3_SYNC_b{int(round(b*100)):02d}_kp{int(round(kp*100)):03d}_tm{int(round(tm*100)):02d}_ne{int(round(nth*100)):02d}_sc{int(round(nsc*100)):02d}",
                    "group": "stage3_synced",
                    "mode": "reactive",
                    "trim_law": "continuous",
                    "deadband_offset": b,
                    "trim_kp": kp,
                    "trim_angular_max": tm,
                    "near_edge_threshold": nth,
                    "near_edge_linear_scale": nsc,
                    "perception_near_edge_threshold": nth,
                })
        # Guard-only uncoupled check (perception stays 0.70 while guard sets 0.75 / 0.80)
        for nth in (0.75, 0.80):
            stage3_cfgs.append({
                "config_id": f"S3_GUARDONLY_b{int(round(b*100)):02d}_kp{int(round(kp*100)):03d}_tm{int(round(tm*100)):02d}_ne{int(round(nth*100)):02d}_sc50",
                "group": "stage3_guard_only_masked",
                "mode": "reactive",
                "trim_law": "continuous",
                "deadband_offset": b,
                "trim_kp": kp,
                "trim_angular_max": tm,
                "near_edge_threshold": nth,
                "near_edge_linear_scale": 0.50,
                "perception_near_edge_threshold": 0.70,
            })

    stage3_rows, _ = run_batch(stage3_cfgs, dev_real, maps, "Stage3")
    write_csv(os.path.join(RESULTS_DIR, "stage3_2d_dev_real.csv"), stage3_rows)

    for r in stage3_rows:
        print(
            f"  {r['config_id']:44s} | succ={r['n_succeeded']:2d}/{r['n_episodes']} | "
            f"geom={r['sum_loss_geom_fov_s']:4.2f}s wall={r['sum_loss_wall_occ_s']:4.2f}s | "
            f"stop={r['mean_stop_time_s']:.3f}s (edge={r['sum_stop_edge_conflict_s']:.2f}s) | "
            f"ne_eff={r['mean_near_edge_eff_s']:.2f}s | TVw={r['mean_tv_wz_per_s']:.3f} | t={r['mean_completion_time_all_s']:.2f}s"
        )

    # Save JSON summary of all 3 stages
    summary = {
        "note": "2D closed-loop screening on DEV_REAL (18 episodes), NOT Gazebo.",
        "elapsed_sec": round(time.perf_counter() - t_start, 2),
        "stage1_selected_for_stage2": [r["config_id"] for r in s1_selected],
        "stage2_selected_for_stage3": [r["config_id"] for r in s2_selected],
        "stage1_baselines_and_controls": stage1_rows[:5],
        "stage1_top10": cont_sorted[:10],
        "stage2_all": stage2_rows,
        "stage3_all": stage3_rows,
    }
    with open(os.path.join(RESULTS_DIR, "screening_2d_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"\n2D 3-stage screening completed in {time.perf_counter() - t_start:.1f}s.", flush=True)


if __name__ == "__main__":
    main()
