#!/usr/bin/env python3
"""Core evaluation engine for the supplementary real-robot profile survey
(max_linear_x=0.30, max_angular_z=0.20, max_linear_y=0.20, allow_lateral_y=True).

Key improvements over the initial survey (without touching production code):
1. Full per-tick differentiability instrumentation: candidate counts, valid counts,
   single-valid ratio, J1/J2/J3 spread across valid candidates, multi-weight
   disagreement rate, and tie-breaking sensitivity (< vs <= / reversed order).
2. Separated observation-loss taxonomy:
   - loss_geom_fov: |gt_offset| > 1.0 or z_opt_gt <= 0.0 (outside 60-deg rear FOV)
   - loss_depth_range: z_opt_gt <= 0.40 or z_opt_gt >= 5.0 (outside depth range)
   - loss_wall_occ: line-of-sight blocked by wall in occupancy map
   - loss_frame_drop: simulated camera frame drop
   - loss_invalid_obs: simulated transient invalid depth/position flag
   Explicitly tracks both inclusive per-cause metrics and mutually-exclusive
   overlap combinations so concurrent causes are never double-counted.
3. Explicit P95 aggregation methods:
   - p95_visible_mean_ep (mean of per-episode P95 over visible-only ticks, uncapped)
   - p95_visible_pooled (pooled P95 over all visible ticks across episodes)
   - p95_all_capped2_mean_ep (legacy-compatible capped-at-2.0 P95) + capped ratio.
4. Velocity oscillation & candidate switching quantification:
   - step-to-step |dvx|, |dvy|, |dwz| (mean, P95, max)
   - total variation TV(vx), TV(wz) (per episode and per second)
   - discrete candidate level switch counts (vx level, wz level, any level)
   - predictive activation ratio & velocity modification ratio.
"""

from collections import Counter
from dataclasses import dataclass, field
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

# Reuse read-only map loader & production-wrapping base class from prior study
_PRIOR_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "predictive_fov_cost_eval")
)
if _PRIOR_DIR not in sys.path:
    sys.path.insert(0, _PRIOR_DIR)

from cost_eval_core import (  # noqa: E402
    J3_DENOM,
    OccupancyGridMap,
    RECOVERY_FOV_LIMIT,
    SOFT_ZONE,
    _nav2_like_controller,
    _path_cumlen,
    _project_robot_s,
    _sample_path_at_s,
    _wrap_angle,
    compute_old_equivalent_weights,
    generate_simplex_weights,
)
from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState  # noqa: E402
from person_tracking.velocity_guard import GuardLimits, VelocityGuard  # noqa: E402


def make_real_robot_limits(predictive_fov_enabled: bool = True) -> GuardLimits:
    """Exact limits from escort_navigation_real.launch.py (no artificial boosting)."""
    return GuardLimits(
        safe_dist_min=1.2,
        safe_dist_max=2.0,
        stop_dist=2.5,
        resume_dist=2.2,
        max_linear_x=0.30,
        max_linear_y=0.20,
        allow_lateral_y=True,
        max_angular_z=0.20,
        trim_angular_max=0.20,
        deadband_offset=0.08,
        trim_kp=0.35,
        near_edge_threshold=0.70,
        near_edge_linear_scale=0.50,
        cmd_stale_timeout_sec=0.20,
        passenger_timeout_sec=0.40,
        heartbeat_timeout_sec=1.0,
        predictive_fov_enabled=predictive_fov_enabled,
        camera_hfov_deg=60.0,
        camera_x_offset=0.20,
    )


class InstrumentedNormalizedGuard(VelocityGuard):
    """Experimental subclass of production VelocityGuard with:
    - normalized cost J = w1*J1 + w2*J2 + w3*J3 (or legacy cost if use_legacy_cost=True)
    - optional tie-break polarity check (strict '<' matches production; '<=' tests last-wins)
    - full candidate & cost diagnostic capture for every predictive tick.
    """

    def __init__(
        self,
        limits: Optional[GuardLimits] = None,
        weights: Tuple[float, float, float] = (0.43478260869565216, 0.43478260869565216, 0.13043478260869565),
        use_legacy_cost: bool = False,
        tie_break_last: bool = False,
        reverse_vy_order: bool = False,
    ):
        super().__init__(limits=limits)
        if not math.isfinite(self.limits.max_angular_z) or self.limits.max_angular_z <= 0.0:
            raise ValueError(f"Invalid max_angular_z={self.limits.max_angular_z}")
        w1, w2, w3 = weights
        if any((not math.isfinite(w)) or w < -1e-12 for w in (w1, w2, w3)):
            raise ValueError(f"Invalid weights={weights}")
        if abs((w1 + w2 + w3) - 1.0) > 1e-6:
            raise ValueError(f"Weights must sum to 1.0, got {weights}")
        self.w1 = float(w1)
        self.w2 = float(w2)
        self.w3 = float(w3)
        self.use_legacy_cost = bool(use_legacy_cost)
        self.tie_break_last = bool(tie_break_last)
        self.reverse_vy_order = bool(reverse_vy_order)
        self.last_eval_debug: Dict = {}

    def _select_predictive_twist(
        self, v_x_allowed: float, angular_z_in: float, depth: float, offset: float, v_y_allowed: float = 0.0
    ) -> Tuple[float, float, float, float, str]:
        tan_half = math.tan(math.radians(self.limits.camera_hfov_deg / 2.0))
        x0 = self.limits.camera_x_offset - depth
        y0 = depth * offset * tan_half
        pvx, pvy = self._person_vel_base

        omega_max = self.limits.max_angular_z
        w_nav = max(-omega_max, min(omega_max, angular_z_in))
        w_trim = 0.0
        if abs(offset) > self.limits.deadband_offset:
            w_trim = max(-self.limits.trim_angular_max, min(self.limits.trim_angular_max, -self.limits.trim_kp * offset))
        w_assist = max(-omega_max, min(omega_max, w_nav + w_trim))

        w_options: List[Tuple[str, float]] = [("w_nav", w_nav)]
        if abs(w_nav) > 0.04:
            w_options.extend([
                ("0.5_w_nav", 0.5 * w_nav),
                ("0.25_w_nav", 0.25 * w_nav),
                ("0.0", 0.0),
            ])
        if abs(w_nav) <= 0.12 or (w_assist * w_nav >= 0.0):
            if abs(w_assist - w_nav) > 0.01:
                w_options.append(("w_assist", w_assist))

        if abs(v_y_allowed) > 1e-4:
            vy_options = [0.0, v_y_allowed] if self.reverse_vy_order else [v_y_allowed, 0.0]
        else:
            vy_options = [0.0]

        candidates = []
        for sv in (1.0, 0.65, 0.35, 0.15):
            vc = v_x_allowed * sv
            if vc > 1e-4:
                for vyc in vy_options:
                    for w_tag, wc in w_options:
                        candidates.append((vc, vyc, wc, sv, w_tag))
        if abs(w_nav) > 0.02:
            candidates.append((0.0, 0.0, w_nav, 0.0, "inplace_w_nav"))
        candidates.append((0.0, 0.0, 0.0, 0.0, "stop"))

        steps = (0.2, 0.4, 0.6, 0.8)
        best_moving = None
        best_moving_cost = float("inf")
        best_any_offset = abs(offset)
        valid_records = []

        curr_abs_off = abs(offset)
        in_outer_band = curr_abs_off > self.limits.predictive_fov_limit
        denom_v = max(v_x_allowed, 1e-4)
        denom_w = 2.0 * omega_max

        for vc, vyc, wc, sv, w_tag in candidates:
            if vc == 0.0 and vyc == 0.0 and wc == 0.0:
                continue
            rx, ry, rth = 0.0, 0.0, 0.0
            max_off = 0.0
            last_off = curr_abs_off
            valid = True
            for t in steps:
                dt = 0.2
                rx += (vc * math.cos(rth) - vyc * math.sin(rth)) * dt
                ry += (vc * math.sin(rth) + vyc * math.cos(rth)) * dt
                rth += wc * dt
                px = x0 + pvx * t
                py = y0 + pvy * t
                dx, dy = px - rx, py - ry
                xb = dx * math.cos(rth) + dy * math.sin(rth)
                yb = -dx * math.sin(rth) + dy * math.cos(rth)
                z_pred = -(xb - self.limits.camera_x_offset)
                if z_pred <= 0.40:
                    valid = False
                    break
                off_pred = abs((yb / z_pred) / tan_half)
                if off_pred > max_off:
                    max_off = off_pred
                last_off = off_pred
                if in_outer_band:
                    if off_pred >= RECOVERY_FOV_LIMIT:
                        valid = False
                        break
                elif off_pred > self.limits.predictive_fov_limit:
                    valid = False
                    break
            if valid and in_outer_band and last_off >= curr_abs_off - 0.015:
                valid = False

            if valid:
                r_val = (vc / denom_v) if (vc > 0.0 and v_x_allowed > 1e-4) else 0.0
                j1 = 1.0 - r_val
                j2 = abs(wc - w_nav) / denom_w
                j3 = max(0.0, max_off - self.limits.predictive_fov_soft_zone) / J3_DENOM
                if self.use_legacy_cost:
                    cost = (
                        -2.0 * (vc / denom_v)
                        + 5.0 * abs(wc - w_nav)
                        + 1.5 * max(0.0, max_off - self.limits.predictive_fov_soft_zone)
                    )
                else:
                    cost = self.w1 * j1 + self.w2 * j2 + self.w3 * j3
                rec = {
                    "vc": vc, "vyc": vyc, "wc": wc, "sv": sv, "w_tag": w_tag,
                    "max_off": max_off, "j1": j1, "j2": j2, "j3": j3, "cost": cost,
                }
                valid_records.append(rec)
                better = (cost <= best_moving_cost + 1e-12) if self.tie_break_last else (cost < best_moving_cost)
                if better:
                    best_moving_cost = cost
                    best_moving = rec
            best_any_offset = min(best_any_offset, max_off)

        self.last_eval_debug = {
            "num_candidates": len(candidates) - 1,
            "num_valid": len(valid_records),
            "valid_records": valid_records,
            "w_nav": w_nav,
            "v_x_allowed": v_x_allowed,
            "v_y_allowed": v_y_allowed,
            "in_outer_band": in_outer_band,
            "depth": depth,
            "offset": offset,
        }

        if best_moving is not None:
            self.last_eval_debug["selected"] = best_moving
            vc, vyc, wc, max_off = (
                best_moving["vc"], best_moving["vyc"], best_moving["wc"], best_moving["max_off"]
            )
            reason = "ESCORT_PREDICTIVE_PASS" if abs(vc - v_x_allowed) < 1e-3 else "ESCORT_PREDICTIVE_SLOW"
            return vc, vyc, wc, max_off, reason

        self.last_eval_debug["selected"] = None
        return 0.0, 0.0, 0.0, best_any_offset, "ESCORT_PREDICTIVE_FOV_WAIT"


@dataclass
class RealProfileScenario:
    scenario_id: str
    split: str  # "DEV_REAL" or "TEST_REAL"
    category: str
    map_name: str  # "22_10_c7" or "corridor_turns"
    start_xy: Tuple[float, float]
    goal_xy: Tuple[float, float]
    start_yaw: Optional[float] = None
    init_dist_m: float = 1.45
    init_offset_norm: float = 0.0
    passenger_behavior: str = "follow"
    # Supported behaviors:
    # - follow: follows breadcrumb trail smoothly
    # - lateral_bias: follows with persistent lateral offset (lat_bias_m)
    # - lateral_swerve: sinusoidal lateral motion across corridor
    # - var_speed: sinusoidal speed variation + optional brief pause
    # - sudden_stop: stops inside stop_window_sec then resumes
    # - combo_swerve_var: combined lateral motion + speed variation
    passenger_speed: float = 0.34
    passenger_speed_min: float = 0.18
    passenger_speed_max: float = 0.38
    speed_mod_freq_hz: float = 0.09
    lat_bias_m: float = 0.0
    swerve_amp_m: float = 0.0
    swerve_freq_hz: float = 0.14
    stop_window_sec: Tuple[float, float] = (0.0, 0.0)
    noise_depth_std: float = 0.0
    noise_offset_std: float = 0.0
    noise_odom_v_std: float = 0.0
    noise_odom_w_std: float = 0.0
    frame_drop_prob: float = 0.0
    invalid_obs_prob: float = 0.0
    enable_wall_occlusion: bool = True
    max_time_sec: float = 135.0
    seed: int = 111
    description: str = ""


def _build_coco_keypoints(hand_up: bool) -> List[List[float]]:
    kp = [[320.0, 200.0, 0.9]] * 17
    kp[5] = [300.0, 180.0, 0.9]
    kp[6] = [340.0, 180.0, 0.9]
    if hand_up:
        kp[9] = [300.0, 110.0, 0.9]
        kp[10] = [340.0, 240.0, 0.9]
    else:
        kp[9] = [300.0, 240.0, 0.9]
        kp[10] = [340.0, 240.0, 0.9]
    return kp


_KP_HAND_UP = _build_coco_keypoints(True)
_KP_HAND_DOWN = _build_coco_keypoints(False)


def _nav2_controller_with_inflation(
    rx: float, ry: float, ryaw: float,
    pts: List[Tuple[float, float]], cum_s: List[float], robot_s: float,
    grid_map: OccupancyGridMap,
    allow_lateral_y: bool = True,
    vx_max: float = 0.45, vy_max: float = 0.20, wz_max: float = 1.0,
) -> Tuple[float, float, float]:
    """2D local path follower mirroring Nav2 MPPI Omni with costmap inflation awareness
    (clearance repulsion below 0.50m) so turns do not cut artificially into walls."""
    vx_cmd, vy_cmd, wz_cmd = _nav2_like_controller(
        rx, ry, ryaw, pts, cum_s, robot_s, allow_lateral_y=allow_lateral_y,
        vx_max=vx_max, vy_max=vy_max, wz_max=wz_max,
    )
    clr = grid_map.clearance_at(rx, ry)
    if clr < 0.50:
        eps = 0.10
        gx_c = (grid_map.clearance_at(rx + eps, ry) - grid_map.clearance_at(rx - eps, ry)) / (2.0 * eps)
        gy_c = (grid_map.clearance_at(rx, ry + eps) - grid_map.clearance_at(rx, ry - eps)) / (2.0 * eps)
        gnorm = math.hypot(gx_c, gy_c)
        if gnorm > 1e-4:
            # Project clearance-increasing direction into robot frame
            ux, uy = gx_c / gnorm, gy_c / gnorm
            rep_y = -ux * math.sin(ryaw) + uy * math.cos(ryaw)
            strength = (0.50 - clr) / 0.28  # 0 at 0.50m, 1.0 at 0.22m
            if allow_lateral_y:
                vy_cmd = max(-vy_max, min(vy_max, vy_cmd + 0.14 * strength * rep_y))
            wz_cmd = max(-wz_max, min(wz_max, wz_cmd + 0.35 * strength * rep_y))
    return vx_cmd, vy_cmd, wz_cmd


def run_real_profile_episode(
    scenario: RealProfileScenario,
    grid_map: OccupancyGridMap,
    limits: GuardLimits,
    weights: Tuple[float, float, float],
    use_legacy_cost: bool = False,
    record_trace: bool = False,
    tie_break_last: bool = False,
    reverse_vy_order: bool = False,
    diag_weight_sets: Optional[Dict[str, Tuple[float, float, float]]] = None,
) -> Dict:
    """Run one deterministic 20 Hz closed-loop episode with separated observation-loss
    accounting, velocity oscillation quantification, and optional per-tick differentiability
    diagnostics across multiple weight sets."""
    rng = np.random.default_rng(scenario.seed)
    pts = grid_map.plan_path(scenario.start_xy, scenario.goal_xy)
    cum_s = _path_cumlen(pts)
    path_len = cum_s[-1]

    _, _, init_tang = _sample_path_at_s(pts, cum_s, 0.5)
    rx, ry = scenario.start_xy
    ryaw = init_tang if scenario.start_yaw is None else scenario.start_yaw

    tan_half = math.tan(math.radians(limits.camera_hfov_deg / 2.0))
    cam_x_off = limits.camera_x_offset

    # Initial passenger placement behind rear camera (+0.20m)
    x_base_0 = cam_x_off - scenario.init_dist_m
    y_base_0 = scenario.init_dist_m * scenario.init_offset_norm * tan_half
    px = rx + x_base_0 * math.cos(ryaw) - y_base_0 * math.sin(ryaw)
    py = ry + x_base_0 * math.sin(ryaw) + y_base_0 * math.cos(ryaw)
    if grid_map.clearance_at(px, py) < 0.28:
        best_p = None
        best_clr = grid_map.clearance_at(px, py)
        for d_try in (scenario.init_dist_m, 1.30, 1.10, 0.95, 1.65):
            for s_off in (1.0, 0.5, 0.0, -0.35, 0.35):
                off_t = scenario.init_offset_norm * s_off if abs(scenario.init_offset_norm) > 0.05 else s_off * 0.4
                xb_t = cam_x_off - d_try
                yb_t = d_try * off_t * tan_half
                px_t = rx + xb_t * math.cos(ryaw) - yb_t * math.sin(ryaw)
                py_t = ry + xb_t * math.sin(ryaw) + yb_t * math.cos(ryaw)
                clr = grid_map.clearance_at(px_t, py_t)
                if clr >= 0.28:
                    best_p = (px_t, py_t)
                    break
                if clr > best_clr:
                    best_clr = clr
                    best_p = (px_t, py_t)
            if best_p is not None and grid_map.clearance_at(*best_p) >= 0.28:
                break
        if best_p is not None:
            px, py = best_p

    guard = InstrumentedNormalizedGuard(
        limits=limits,
        weights=weights,
        use_legacy_cost=use_legacy_cost,
        tie_break_last=tie_break_last,
        reverse_vy_order=reverse_vy_order,
    )
    lock_mgr = PassengerLockManager(gesture_hold_time_sec=1.0)
    mono_t = 100.0
    dt = 0.05  # 20 Hz

    # Warm-up hand-raise lock (1.3s)
    for _ in range(13):
        mono_t += 0.10
        t_sec = int(mono_t)
        t_nsec = int(round((mono_t - t_sec) * 1e9))
        obs = {
            "schema_version": "1.0",
            "stamp": {"sec": t_sec, "nanosec": t_nsec},
            "source_session_id": "real-eval",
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
                "near_edge": abs(scenario.init_offset_norm) > limits.near_edge_threshold,
                "keypoints": _KP_HAND_UP,
            }],
        }
        lock_mgr.process_observation(obs, current_time_sec=mono_t)
        guard.update_observation(obs, now_mono=mono_t)

    assert lock_mgr.locked is True
    sess_id = lock_mgr.session_id
    ok_acc, r_acc = lock_mgr.on_destination_accepted(
        session_id=sess_id, mission_id="mis_real", goal_attempt_id="att_real", current_time_sec=mono_t
    )
    assert ok_acc, f"Failed to start mission: {r_acc}"

    trail_pts = [(rx, ry)]
    trail_s = [0.0]
    robot_hint_idx = 0
    robot_odom_vx, robot_odom_vy, robot_odom_wz = 0.0, 0.0, 0.0
    prev_out_vx, prev_out_vy, prev_out_wz = 0.0, 0.0, 0.0

    n_steps = int(round(scenario.max_time_sec / dt))
    total_steps = 0

    # --- Section 4: Separated observation-loss accounting ---
    cause_names = ("geom_fov", "depth_range", "wall_occ", "frame_drop", "invalid_obs")
    cause_ticks = {c: 0 for c in cause_names}
    cause_events = {c: 0 for c in cause_names}
    cause_prev = {c: False for c in cause_names}
    depth_too_close_ticks = 0
    depth_too_far_ticks = 0
    depth_behind_cam_ticks = 0

    total_unobs_ticks = 0
    total_unobs_events = 0
    prev_unobs = False
    unobs_start_t = None
    recovery_times = []

    geom_visible_ticks = 0
    usable_obs_ticks = 0
    exclusive_combo_ticks: Counter = Counter()  # exact tuple of active causes

    visible_abs_offsets: List[float] = []
    all_capped2_abs_offsets: List[float] = []
    capped_count = 0

    # --- Section 7: Velocity oscillation & candidate switching ---
    dvx_steps: List[float] = []
    dvy_steps: List[float] = []
    dwz_steps: List[float] = []
    stop_steps = 0
    stop_events = 0
    prev_stopped = False
    dist_traveled = 0.0
    vx_sum = 0.0
    yaw_dev_sum = 0.0
    vx_dev_sum = 0.0

    pred_ticks = 0
    pred_wait_ticks = 0
    pred_slow_ticks = 0
    pred_pass_ticks = 0
    vel_modified_ticks = 0
    prev_pred_sv: Optional[float] = None
    prev_pred_wtag: Optional[str] = None
    cand_vx_switches = 0
    cand_wz_switches = 0
    cand_any_switches = 0

    # --- Safety & compute ---
    vel_limit_violations = 0
    fov_constraint_violations = 0
    collision_count = 0
    compute_times_ms: List[float] = []
    trace: List[Dict] = []

    # --- Optional Section 3 differentiability diagnostics ---
    diag_enabled = diag_weight_sets is not None
    diag_n_cands: List[int] = []
    diag_n_valid: List[int] = []
    diag_zero_valid = 0
    diag_single_valid = 0
    diag_j1_spread: List[float] = []
    diag_j2_spread: List[float] = []
    diag_j3_spread: List[float] = []
    diag_j3_nonzero_ticks = 0
    diag_diff_any = 0
    diag_pair_diff: Counter = Counter()
    diag_tie_ticks = 0
    diag_tie_distinct_twist = 0
    diag_tie_vy_only = 0

    terminal_status = "TIMEOUT"
    completion_time = scenario.max_time_sec
    sim_t = 0.0

    for step_idx in range(n_steps):
        sim_t = (step_idx + 1) * dt
        mono_t += dt
        total_steps += 1

        # 1. Ground-truth geometry relative to rear camera (+0.20m)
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

        # Separated physical & perception loss flags
        is_behind_cam = z_opt_gt <= 0.0
        is_geom_fov_loss = is_behind_cam or (abs(gt_offset) > 1.0)
        is_depth_close = (0.0 < z_opt_gt <= 0.40)
        is_depth_far = (z_opt_gt >= 5.0)
        is_depth_range_loss = is_behind_cam or is_depth_close or is_depth_far
        is_wall_occ = bool(scenario.enable_wall_occlusion and grid_map.is_wall_occluded(cx_w, cy_w, px, py))
        is_frame_drop = bool(scenario.frame_drop_prob > 0.0 and rng.random() < scenario.frame_drop_prob)
        is_invalid_obs = bool(
            (not is_frame_drop)
            and scenario.invalid_obs_prob > 0.0
            and rng.random() < scenario.invalid_obs_prob
        )

        if is_behind_cam:
            depth_behind_cam_ticks += 1
        elif is_depth_close:
            depth_too_close_ticks += 1
        elif is_depth_far:
            depth_too_far_ticks += 1

        gt_geom_visible = (not is_geom_fov_loss) and (not is_depth_range_loss) and (not is_wall_occ)
        obs_usable = gt_geom_visible and (not is_frame_drop) and (not is_invalid_obs)

        if gt_geom_visible:
            geom_visible_ticks += 1
            visible_abs_offsets.append(abs(gt_offset))
            all_capped2_abs_offsets.append(abs(gt_offset))
        else:
            all_capped2_abs_offsets.append(min(2.0, abs(gt_offset)))
            capped_count += 1

        if obs_usable:
            usable_obs_ticks += 1

        # Inclusive cause tracking + event edge counting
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

        is_unobs = not obs_usable
        if is_unobs:
            total_unobs_ticks += 1
            combo = tuple(c for c in cause_names if active_flags[c])
            exclusive_combo_ticks["+".join(combo)] += 1
            if not prev_unobs:
                total_unobs_events += 1
                unobs_start_t = sim_t
        else:
            if prev_unobs and unobs_start_t is not None:
                recovery_times.append(sim_t - unobs_start_t)
                unobs_start_t = None
        prev_unobs = is_unobs

        # 2. Construct observation message
        t_sec = int(mono_t)
        t_nsec = int(round((mono_t - t_sec) * 1e9))
        cands = []
        if gt_geom_visible and not is_frame_drop:
            if is_invalid_obs:
                cands.append({
                    "track_id": 1,
                    "is_confirmed": True,
                    "is_ambiguous": False,
                    "confidence": 0.90,
                    "torso_depth_m": None,
                    "depth_valid": False,
                    "center_offset_x_norm": max(-0.99, min(0.99, float(gt_offset))),
                    "position_valid": True,
                    "near_edge": abs(gt_offset) > limits.near_edge_threshold,
                    "keypoints": _KP_HAND_DOWN,
                })
            else:
                d_meas = max(0.45, float(z_opt_gt + rng.normal(0.0, scenario.noise_depth_std)))
                e_meas = max(-0.99, min(0.99, float(gt_offset + rng.normal(0.0, scenario.noise_offset_std))))
                cands.append({
                    "track_id": 1,
                    "is_confirmed": True,
                    "is_ambiguous": False,
                    "confidence": 0.95,
                    "torso_depth_m": d_meas,
                    "depth_valid": True,
                    "center_offset_x_norm": e_meas,
                    "position_valid": True,
                    "near_edge": abs(e_meas) > limits.near_edge_threshold,
                    "keypoints": _KP_HAND_DOWN,
                })
        obs = {
            "schema_version": "1.0",
            "stamp": {"sec": t_sec, "nanosec": t_nsec},
            "source_session_id": "real-eval",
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

        # 3. Nav2-like controller command
        robot_s, robot_hint_idx = _project_robot_s(pts, cum_s, rx, ry, robot_hint_idx)
        rem_goal = math.hypot(scenario.goal_xy[0] - rx, scenario.goal_xy[1] - ry)
        if rem_goal <= 0.25:
            terminal_status = "SUCCEEDED"
            completion_time = sim_t
            break

        nav_vx, nav_vy, nav_wz = _nav2_controller_with_inflation(
            rx, ry, ryaw, pts, cum_s, robot_s, grid_map, allow_lateral_y=limits.allow_lateral_y
        )
        guard.update_cmd_vel(nav_vx, nav_vy, nav_wz, now_mono=mono_t)

        # 4. VelocityGuard execution
        guard.last_eval_debug = {}
        t0 = time.perf_counter()
        out_vx, out_vy, out_wz, g_reason = guard.process_velocity(now_mono=mono_t)
        compute_times_ms.append((time.perf_counter() - t0) * 1000.0)

        # Safety invariants
        if (
            out_vx < -1e-6 or out_vx > limits.max_linear_x + 1e-6
            or abs(out_vy) > limits.max_linear_y + 1e-6
            or abs(out_wz) > limits.max_angular_z + 1e-6
        ):
            vel_limit_violations += 1

        is_pred = g_reason in ("ESCORT_PREDICTIVE_PASS", "ESCORT_PREDICTIVE_SLOW", "ESCORT_PREDICTIVE_FOV_WAIT")
        if is_pred:
            pred_ticks += 1
            if g_reason == "ESCORT_PREDICTIVE_PASS":
                pred_pass_ticks += 1
            elif g_reason == "ESCORT_PREDICTIVE_SLOW":
                pred_slow_ticks += 1
            else:
                pred_wait_ticks += 1

            dbg = guard.last_eval_debug
            sel = dbg.get("selected")
            if g_reason in ("ESCORT_PREDICTIVE_PASS", "ESCORT_PREDICTIVE_SLOW"):
                in_outer = bool(dbg.get("in_outer_band", False))
                lim_chk = RECOVERY_FOV_LIMIT if in_outer else limits.predictive_fov_limit
                if guard.last_predicted_max_offset > lim_chk + 1e-6:
                    fov_constraint_violations += 1

            cur_sv = sel["sv"] if sel is not None else 0.0
            cur_wtag = sel["w_tag"] if sel is not None else "wait"
            if prev_pred_sv is not None:
                vx_sw = (abs(cur_sv - prev_pred_sv) > 1e-6)
                wz_sw = (cur_wtag != prev_pred_wtag)
                if vx_sw:
                    cand_vx_switches += 1
                if wz_sw:
                    cand_wz_switches += 1
                if vx_sw or wz_sw:
                    cand_any_switches += 1
            prev_pred_sv = cur_sv
            prev_pred_wtag = cur_wtag

            # Optional Section 3 differentiability diagnostics
            if diag_enabled:
                valid_recs = dbg.get("valid_records", [])
                diag_n_cands.append(int(dbg.get("num_candidates", 0)))
                diag_n_valid.append(len(valid_recs))
                if len(valid_recs) == 0:
                    diag_zero_valid += 1
                elif len(valid_recs) == 1:
                    diag_single_valid += 1
                else:
                    j1s = [r["j1"] for r in valid_recs]
                    j2s = [r["j2"] for r in valid_recs]
                    j3s = [r["j3"] for r in valid_recs]
                    diag_j1_spread.append(max(j1s) - min(j1s))
                    diag_j2_spread.append(max(j2s) - min(j2s))
                    diag_j3_spread.append(max(j3s) - min(j3s))
                    if max(j3s) > 1e-9:
                        diag_j3_nonzero_ticks += 1

                    # Evaluate all diagnostic weight sets on the EXACT SAME valid candidate list
                    choices = {}
                    for wname, (dw1, dw2, dw3) in diag_weight_sets.items():
                        costs = [dw1 * r["j1"] + dw2 * r["j2"] + dw3 * r["j3"] for r in valid_recs]
                        min_c = min(costs)
                        best_i = costs.index(min_c)
                        choices[wname] = best_i
                    if len(set(choices.values())) > 1:
                        diag_diff_any += 1
                    names = list(diag_weight_sets.keys())
                    for a_i in range(len(names)):
                        for b_i in range(a_i + 1, len(names)):
                            na, nb = names[a_i], names[b_i]
                            if choices[na] != choices[nb]:
                                diag_pair_diff[f"{na}_vs_{nb}"] += 1

                    # Tie-breaking analysis for current guard weights
                    cur_costs = [r["cost"] for r in valid_recs]
                    min_cc = min(cur_costs)
                    tied_idx = [i for i, cc in enumerate(cur_costs) if abs(cc - min_cc) <= 1e-12]
                    if len(tied_idx) > 1:
                        diag_tie_ticks += 1
                        twists = {(round(valid_recs[i]["vc"], 5), round(valid_recs[i]["vyc"], 5), round(valid_recs[i]["wc"], 5)) for i in tied_idx}
                        if len(twists) > 1:
                            diag_tie_distinct_twist += 1
                            vw_pairs = {(round(valid_recs[i]["vc"], 5), round(valid_recs[i]["wc"], 5)) for i in tied_idx}
                            if len(vw_pairs) == 1:
                                diag_tie_vy_only += 1
        else:
            prev_pred_sv = None
            prev_pred_wtag = None

        # Deviation from clamped Nav2 command
        vx_nav_clamp = max(0.0, min(limits.max_linear_x, nav_vx))
        vy_nav_clamp = max(-limits.max_linear_y, min(limits.max_linear_y, nav_vy)) if limits.allow_lateral_y else 0.0
        wz_nav_clamp = max(-limits.max_angular_z, min(limits.max_angular_z, nav_wz))

        if (
            abs(out_vx - vx_nav_clamp) > 1e-3
            or abs(out_vy - vy_nav_clamp) > 1e-3
            or abs(out_wz - wz_nav_clamp) > 1e-3
        ):
            vel_modified_ticks += 1

        v_cap_eff = guard.last_eval_debug.get("v_x_allowed", vx_nav_clamp) if is_pred else vx_nav_clamp
        yaw_dev_sum += abs(out_wz - wz_nav_clamp)
        vx_dev_sum += abs(out_vx - v_cap_eff)

        if step_idx > 0:
            dvx_steps.append(abs(out_vx - prev_out_vx))
            dvy_steps.append(abs(out_vy - prev_out_vy))
            dwz_steps.append(abs(out_wz - prev_out_wz))
        prev_out_vx, prev_out_vy, prev_out_wz = out_vx, out_vy, out_wz

        is_stopped = (math.hypot(out_vx, out_vy) < 1e-3 and abs(out_wz) < 1e-3)
        if is_stopped:
            stop_steps += 1
            if not prev_stopped:
                stop_events += 1
        prev_stopped = is_stopped

        # 5. Robot first-order dynamics & collision check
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
            step_dist = math.hypot(nrx - rx, nry - ry)
            dist_traveled += step_dist
            rx, ry, ryaw = nrx, nry, nryaw
            seg_from_last = math.hypot(rx - trail_pts[-1][0], ry - trail_pts[-1][1])
            if seg_from_last >= 0.05:
                trail_pts.append((rx, ry))
                trail_s.append(trail_s[-1] + seg_from_last)
        vx_sum += robot_odom_vx

        # 6. Simulated passenger dynamics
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
                "rx": round(rx, 3), "ry": round(ry, 3), "ryaw": round(ryaw, 4),
                "px": round(px, 3), "py": round(py, 3),
                "gt_geom_visible": gt_geom_visible,
                "obs_usable": obs_usable,
                "loss_geom_fov": is_geom_fov_loss,
                "loss_depth_range": is_depth_range_loss,
                "loss_wall_occ": is_wall_occ,
                "loss_frame_drop": is_frame_drop,
                "loss_invalid_obs": active_flags["invalid_obs"],
                "gt_dist": round(z_opt_gt, 3),
                "gt_offset": round(max(-2.0, min(2.0, gt_offset)), 4),
                "nav_vx": round(vx_nav_clamp, 4),
                "nav_vy": round(vy_nav_clamp, 4),
                "nav_wz": round(wz_nav_clamp, 4),
                "out_vx": round(out_vx, 4),
                "out_vy": round(out_vy, 4),
                "out_wz": round(out_wz, 4),
                "pred_max_off": round(guard.last_predicted_max_offset, 4),
                "reason": g_reason,
                "fsm_state": lock_mgr.state.value,
            })

    if prev_unobs and unobs_start_t is not None:
        recovery_times.append(completion_time - unobs_start_t)

    vis_arr = np.array(visible_abs_offsets) if visible_abs_offsets else np.array([0.0])
    cap_arr = np.array(all_capped2_abs_offsets) if all_capped2_abs_offsets else np.array([0.0])
    dvx_arr = np.array(dvx_steps) if dvx_steps else np.array([0.0])
    dvy_arr = np.array(dvy_steps) if dvy_steps else np.array([0.0])
    dwz_arr = np.array(dwz_steps) if dwz_steps else np.array([0.0])
    ct_arr = np.array(compute_times_ms) if compute_times_ms else np.array([0.0])

    dur_s = max(dt, total_steps * dt)
    res = {
        "scenario_id": scenario.scenario_id,
        "split": scenario.split,
        "category": scenario.category,
        "map_name": scenario.map_name,
        "seed": scenario.seed,
        "terminal_status": terminal_status,
        "succeeded": terminal_status == "SUCCEEDED",
        "completion_time_s": round(completion_time, 3),
        "total_steps": total_steps,
        "path_len_m": round(path_len, 3),
        "dist_traveled_m": round(dist_traveled, 3),

        # Separated visibility / observation-loss taxonomy (Section 4)
        "geom_visible_ratio": round(geom_visible_ticks / max(1, total_steps), 6),
        "usable_obs_ratio": round(usable_obs_ticks / max(1, total_steps), 6),
        "total_unobs_events": total_unobs_events,
        "total_unobs_time_s": round(total_unobs_ticks * dt, 3),
        "total_unobs_ratio": round(total_unobs_ticks / max(1, total_steps), 6),
        "loss_geom_fov_events": cause_events["geom_fov"],
        "loss_geom_fov_time_s": round(cause_ticks["geom_fov"] * dt, 3),
        "loss_geom_fov_ratio": round(cause_ticks["geom_fov"] / max(1, total_steps), 6),
        "loss_depth_range_events": cause_events["depth_range"],
        "loss_depth_range_time_s": round(cause_ticks["depth_range"] * dt, 3),
        "loss_depth_range_ratio": round(cause_ticks["depth_range"] / max(1, total_steps), 6),
        "loss_depth_sub": {
            "behind_cam_s": round(depth_behind_cam_ticks * dt, 3),
            "too_close_s": round(depth_too_close_ticks * dt, 3),
            "too_far_s": round(depth_too_far_ticks * dt, 3),
        },
        "loss_wall_occ_events": cause_events["wall_occ"],
        "loss_wall_occ_time_s": round(cause_ticks["wall_occ"] * dt, 3),
        "loss_wall_occ_ratio": round(cause_ticks["wall_occ"] / max(1, total_steps), 6),
        "loss_frame_drop_events": cause_events["frame_drop"],
        "loss_frame_drop_time_s": round(cause_ticks["frame_drop"] * dt, 3),
        "loss_frame_drop_ratio": round(cause_ticks["frame_drop"] / max(1, total_steps), 6),
        "loss_invalid_obs_events": cause_events["invalid_obs"],
        "loss_invalid_obs_time_s": round(cause_ticks["invalid_obs"] * dt, 3),
        "loss_invalid_obs_ratio": round(cause_ticks["invalid_obs"] / max(1, total_steps), 6),
        "loss_exclusive_combos_s": {k: round(v * dt, 3) for k, v in sorted(exclusive_combo_ticks.items())},
        "mean_recovery_time_s": round(float(np.mean(recovery_times)), 4) if recovery_times else 0.0,

        # Offset metrics (explicit visible-only vs capped-at-2.0)
        "mean_abs_offset_visible": round(float(np.mean(vis_arr)), 5),
        "max_abs_offset_visible": round(float(np.max(vis_arr)), 5),
        "p95_abs_offset_visible": round(float(np.percentile(vis_arr, 95)), 5),
        "p95_abs_offset_capped2": round(float(np.percentile(cap_arr, 95)), 5),
        "capped_sample_ratio": round(capped_count / max(1, total_steps), 6),

        # Navigation, oscillation & candidate switching (Section 7)
        "mean_vx_mps": round(vx_sum / max(1, total_steps), 5),
        "stop_events": stop_events,
        "stop_time_s": round(stop_steps * dt, 3),
        "mean_yaw_dev_rads": round(yaw_dev_sum / max(1, total_steps), 5),
        "mean_vx_dev_mps": round(vx_dev_sum / max(1, total_steps), 5),
        "mean_dvx_step": round(float(np.mean(dvx_arr)), 5),
        "p95_dvx_step": round(float(np.percentile(dvx_arr, 95)), 5),
        "max_dvx_step": round(float(np.max(dvx_arr)), 5),
        "mean_dvy_step": round(float(np.mean(dvy_arr)), 5),
        "mean_dwz_step": round(float(np.mean(dwz_arr)), 5),
        "p95_dwz_step": round(float(np.percentile(dwz_arr, 95)), 5),
        "max_dwz_step": round(float(np.max(dwz_arr)), 5),
        "tv_vx": round(float(np.sum(dvx_arr)), 4),
        "tv_vx_per_s": round(float(np.sum(dvx_arr)) / dur_s, 5),
        "tv_wz": round(float(np.sum(dwz_arr)), 4),
        "tv_wz_per_s": round(float(np.sum(dwz_arr)) / dur_s, 5),
        "cand_vx_switches": cand_vx_switches,
        "cand_wz_switches": cand_wz_switches,
        "cand_any_switches": cand_any_switches,
        "cand_any_switches_per_min": round(cand_any_switches / (dur_s / 60.0), 3),
        "pred_ticks": pred_ticks,
        "pred_pass_ticks": pred_pass_ticks,
        "pred_slow_ticks": pred_slow_ticks,
        "pred_wait_ticks": pred_wait_ticks,
        "pred_active_ratio": round(pred_ticks / max(1, total_steps), 6),
        "vel_modified_ticks": vel_modified_ticks,
        "vel_modified_ratio": round(vel_modified_ticks / max(1, total_steps), 6),

        # Safety & compute
        "vel_limit_violations": vel_limit_violations,
        "fov_constraint_violations": fov_constraint_violations,
        "collision_count": collision_count,
        "compute_ms_mean": round(float(np.mean(ct_arr)), 4),
        "compute_ms_p95": round(float(np.percentile(ct_arr, 95)), 4),
        "compute_ms_max": round(float(np.max(ct_arr)), 4),
        "steps_over_50ms": int(np.sum(ct_arr > 50.0)),
    }

    # Return visible offsets array optionally via caller hook or keep lightweight
    res["_visible_offsets"] = visible_abs_offsets
    if record_trace:
        res["trace"] = trace
    if diag_enabled:
        res["diag"] = {
            "n_cands": diag_n_cands,
            "n_valid": diag_n_valid,
            "zero_valid": diag_zero_valid,
            "single_valid": diag_single_valid,
            "j1_spread": diag_j1_spread,
            "j2_spread": diag_j2_spread,
            "j3_spread": diag_j3_spread,
            "j3_nonzero_ticks": diag_j3_nonzero_ticks,
            "diff_any": diag_diff_any,
            "pair_diff": dict(diag_pair_diff),
            "tie_ticks": diag_tie_ticks,
            "tie_distinct_twist": diag_tie_distinct_twist,
            "tie_vy_only": diag_tie_vy_only,
        }
    return res
