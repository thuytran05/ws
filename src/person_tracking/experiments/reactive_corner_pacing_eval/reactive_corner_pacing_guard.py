#!/usr/bin/env python3
"""Reactive (non-predictive) FOV Velocity Guard with decoupled Corner Pacing.

Builds strictly on the frozen RX_B40_KP050_TM15 configuration:
  - deadband_offset = 0.40
  - trim_kp = 0.50
  - trim_angular_max = 0.15 rad/s
  - near_edge_threshold = 0.70
  - near_edge_linear_scale = 0.50
  - continuous deadband law (Rule B)
  - predictive_fov_enabled = False (NO trajectory rollout, NO future velocity
    estimation, NO candidate set, NO multi-objective cost)

Supports three corner-pacing modes (ONLY capping forward linear.x; never alters
linear.y or angular.z, never relaxes distance/near-edge/conflict safety):
  1. "none":       original RX_B40_KP050_TM15 (no corner pacing)
  2. "existing":   exact formula extracted from velocity_guard.py:765-767:
                   if |omega_in| > 0.10 and dist > 1.65:
                       turn_pace = max(0.25, 1.0 - (dist - 1.65) / 0.60)
                       v_x_allowed = min(v_x_allowed, max_linear_x * turn_pace)
  3. "continuous": smooth C0-continuous bilinear ramp in BOTH |omega_in| and dist
                   (zero velocity step jump at either threshold):
                   w_fac = clamp((|omega_in| - w_thresh) / w_ramp_span, 0.0, 1.0)
                   d_fac = clamp((dist - d_start) / d_ramp_span, 0.0, 1.0)
                   pace_scale = 1.0 - (1.0 - min_scale) * w_fac * d_fac
                   v_x_allowed = min(v_x_allowed, max_linear_x * pace_scale)
"""

import math
import os
import sys
import time
from typing import Dict, Optional, Tuple

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RX_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "reactive_fov_deadband_eval"))
if RX_EVAL_DIR not in sys.path:
    sys.path.insert(0, RX_EVAL_DIR)

from person_tracking.velocity_guard import GuardLimits  # noqa: E402
from reactive_guard_core import ReactiveVelocityGuard, compute_reactive_trim  # noqa: E402


def compute_corner_pace_scale(
    dist: float,
    angular_z_in: float,
    pacing_mode: str = "existing",
    d_start: float = 1.65,
    d_ramp_span: float = 0.60,
    w_thresh: float = 0.10,
    w_ramp_span: float = 0.10,
    min_scale: float = 0.25,
) -> float:
    """Return forward speed ceiling multiplier in [min_scale, 1.0]."""
    d = float(dist)
    w = abs(float(angular_z_in))
    if pacing_mode == "none":
        return 1.0
    if pacing_mode == "existing":
        if w > w_thresh and d > d_start:
            return max(min_scale, 1.0 - (d - d_start) / max(1e-6, d_ramp_span))
        return 1.0
    if pacing_mode == "continuous":
        if w <= w_thresh or d <= d_start:
            return 1.0
        w_fac = min(1.0, max(0.0, (w - w_thresh) / max(1e-6, w_ramp_span)))
        d_fac = min(1.0, max(0.0, (d - d_start) / max(1e-6, d_ramp_span)))
        return 1.0 - (1.0 - min_scale) * w_fac * d_fac
    raise ValueError(f"Unsupported pacing_mode: {pacing_mode!r}")


def make_rx_b40_limits() -> GuardLimits:
    """Frozen RX_B40_KP050_TM15 limits on exact real-robot velocity profile."""
    return GuardLimits(
        safe_dist_min=1.2,
        safe_dist_max=2.0,
        stop_dist=2.5,
        resume_dist=2.2,
        max_linear_x=0.30,
        max_linear_y=0.20,
        allow_lateral_y=True,
        max_angular_z=0.20,
        trim_angular_max=0.15,
        deadband_offset=0.40,
        trim_kp=0.50,
        near_edge_threshold=0.70,
        near_edge_linear_scale=0.50,
        cmd_stale_timeout_sec=0.20,
        passenger_timeout_sec=0.40,
        heartbeat_timeout_sec=1.0,
        predictive_fov_enabled=False,
        camera_hfov_deg=60.0,
        camera_x_offset=0.20,
    )


class ReactiveCornerPacingGuard(ReactiveVelocityGuard):
    """Non-predictive RX_B40_KP050_TM15 + decoupled Corner Pacing."""

    def __init__(
        self,
        limits: Optional[GuardLimits] = None,
        pacing_mode: str = "existing",
        d_start: float = 1.65,
        d_ramp_span: float = 0.60,
        w_thresh: float = 0.10,
        w_ramp_span: float = 0.10,
        min_scale: float = 0.25,
    ):
        lim = limits or make_rx_b40_limits()
        super().__init__(limits=lim, trim_law="continuous")
        if pacing_mode not in ("none", "existing", "continuous"):
            raise ValueError(f"Unsupported pacing_mode: {pacing_mode!r}")
        self.pacing_mode = pacing_mode
        self.cp_d_start = float(d_start)
        self.cp_d_ramp_span = float(d_ramp_span)
        self.cp_w_thresh = float(w_thresh)
        self.cp_w_ramp_span = float(w_ramp_span)
        self.cp_min_scale = float(min_scale)

    def process_velocity(self, now_mono: Optional[float] = None) -> Tuple[float, float, float, str]:
        if now_mono is None:
            now_mono = time.monotonic()

        self.last_reactive_debug = {}
        self.limits.predictive_fov_enabled = False

        gate_open, reason = self.evaluate_motion_gate(now_mono)
        if not gate_open:
            if self.latest_manual_cmd is not None:
                mvx, mvy, mwz, mreason = self.evaluate_manual_teleop(now_mono)
                if mreason == "MANUAL_TELEOP_PASS":
                    self.last_reason_code = mreason
                    return mvx, mvy, mwz, mreason
                if mreason != "MANUAL_INACTIVE":
                    self.last_reason_code = mreason
                    return 0.0, 0.0, 0.0, mreason
            self.last_reason_code = reason
            return 0.0, 0.0, 0.0, reason

        linear_x_in = self.latest_cmd_vel.get("linear_x")
        linear_y_in = self.latest_cmd_vel.get("linear_y")
        angular_z_in = self.latest_cmd_vel.get("angular_z")

        for val in (linear_x_in, linear_y_in, angular_z_in):
            if val is None or not isinstance(val, (int, float)) or not math.isfinite(val):
                self.last_reason_code = "INVALID_NUMERIC_VALUE"
                return 0.0, 0.0, 0.0, "INVALID_NUMERIC_VALUE"

        if abs(linear_x_in) < 1e-4 and abs(linear_y_in) < 1e-4 and abs(angular_z_in) < 1e-4:
            self.last_reason_code = "ZERO_NAV2_CMD"
            return 0.0, 0.0, 0.0, "ZERO_NAV2_CMD"

        if reason == "MOTION_GATE_FINAL_ALIGN":
            angular_z_out = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, float(angular_z_in)))
            has_valid_passenger_obs = (
                self.camera_ready
                and not self.latest_position_invalid
                and not self.latest_depth_invalid
                and self.latest_session_state.get("obs_fresh") is True
                and self.latest_session_state.get("depth_proven") is True
                and self.latest_session_state.get("position_valid") is True
                and self.valid_obs_count > 0
                and self.last_valid_observation is not None
                and self.last_valid_observation.get("depth_valid") is True
                and self.last_passenger_seen_mono_time > 0.0
                and (now_mono - self.last_passenger_seen_mono_time) <= self.limits.passenger_timeout_sec
            )
            if has_valid_passenger_obs:
                linear_x_out = max(0.0, min(self.limits.max_linear_x, float(linear_x_in)))
                linear_y_out = self._compute_allowed_vy(float(linear_y_in), now_mono)
                self.last_reason_code = "ESCORT_FINAL_YAW_ALIGN_PASS"
                return linear_x_out, linear_y_out, angular_z_out, "ESCORT_FINAL_YAW_ALIGN_PASS"
            if abs(angular_z_out) < 1e-4:
                self.last_reason_code = "FINAL_ALIGN_TRANSLATION_BLOCKED_NO_PASSENGER"
                return 0.0, 0.0, 0.0, "FINAL_ALIGN_TRANSLATION_BLOCKED_NO_PASSENGER"
            self.last_reason_code = "ESCORT_FINAL_YAW_ALIGN_PASS"
            return 0.0, 0.0, angular_z_out, "ESCORT_FINAL_YAW_ALIGN_PASS"

        # 1. Distance validation & 2.5m / 2.2m hysteresis stop (unchanged)
        dist = self.latest_session_state.get("person_distance_m")
        if dist is None or not isinstance(dist, (int, float)) or not math.isfinite(dist) or dist <= 0.0:
            self.last_reason_code = "INVALID_DISTANCE"
            return 0.0, 0.0, 0.0, "INVALID_DISTANCE"

        if self.distance_stop_latched:
            if dist <= self.limits.resume_dist:
                self.distance_stop_latched = False
            else:
                self.last_reason_code = "DISTANCE_STOP_LATCHED"
                return 0.0, 0.0, 0.0, "DISTANCE_STOP_LATCHED"

        if dist >= self.limits.stop_dist:
            self.distance_stop_latched = True
            self.last_reason_code = "DISTANCE_EXCEEDED_STOP"
            return 0.0, 0.0, 0.0, "DISTANCE_EXCEEDED_STOP"

        # 2. Distance linear scaling (2.0-2.5m, unchanged)
        if dist > self.limits.safe_dist_max:
            scale = max(
                0.0,
                1.0 - (dist - self.limits.safe_dist_max) / (self.limits.stop_dist - self.limits.safe_dist_max),
            )
            v_x_allowed = min(linear_x_in, linear_x_in * scale)
        else:
            v_x_allowed = max(0.0, linear_x_in)
        v_x_before_cp = max(0.0, min(self.limits.max_linear_x, v_x_allowed))

        # 3. Decoupled Corner Pacing (ONLY caps forward linear.x; never touches vy or omega)
        pace_scale = compute_corner_pace_scale(
            dist=float(dist),
            angular_z_in=float(angular_z_in),
            pacing_mode=self.pacing_mode,
            d_start=self.cp_d_start,
            d_ramp_span=self.cp_d_ramp_span,
            w_thresh=self.cp_w_thresh,
            w_ramp_span=self.cp_w_ramp_span,
            min_scale=self.cp_min_scale,
        )
        cp_cap = self.limits.max_linear_x * pace_scale
        cp_active = (pace_scale < 0.9999) and (cp_cap < v_x_before_cp - 1e-5)
        v_x_allowed = min(v_x_before_cp, cp_cap)

        # 4. Lateral offset & continuous deadband trimming (frozen RX_B40_KP050_TM15)
        raw_offset = self.last_valid_observation.get("center_offset_x_norm")
        if (
            raw_offset is None
            or isinstance(raw_offset, bool)
            or not isinstance(raw_offset, (int, float))
            or not math.isfinite(raw_offset)
        ):
            self.last_reason_code = "INVALID_LATERAL_POSITION"
            return 0.0, 0.0, 0.0, "INVALID_LATERAL_POSITION"
        offset = float(raw_offset)

        near_edge_obs = bool(self.last_valid_observation.get("near_edge", False))
        near_edge_off = abs(offset) > self.limits.near_edge_threshold
        near_edge = near_edge_obs or near_edge_off

        delta_omega = compute_reactive_trim(
            offset=offset,
            deadband_offset=self.limits.deadband_offset,
            trim_kp=self.limits.trim_kp,
            trim_angular_max=self.limits.trim_angular_max,
            trim_law="continuous",
        )

        # 5. Near-edge slowdown & opposing-turn conflict stop (preserved intact)
        if near_edge:
            v_x_allowed *= self.limits.near_edge_linear_scale
            if (delta_omega < -0.05 and angular_z_in > 0.05) or (delta_omega > 0.05 and angular_z_in < -0.05):
                self.last_reactive_debug = {
                    "offset": offset,
                    "dist": float(dist),
                    "pace_scale": round(pace_scale, 4),
                    "cp_active": cp_active,
                    "delta_omega": delta_omega,
                    "omega_nav_in": float(angular_z_in),
                    "omega_out": 0.0,
                    "near_edge_eff": True,
                    "nav_cancelled": True,
                    "nav_reversed": False,
                }
                self.last_reason_code = "NAV2_EDGE_TURNING_CONFLICT_STOP"
                return 0.0, 0.0, 0.0, "NAV2_EDGE_TURNING_CONFLICT_STOP"

        angular_z_out = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, angular_z_in + delta_omega))
        linear_x_out = max(0.0, min(self.limits.max_linear_x, v_x_allowed))
        linear_y_out = self._compute_allowed_vy(linear_y_in, now_mono)

        w_nav_c = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, float(angular_z_in)))
        nav_sig = abs(w_nav_c) > 0.03
        opposing = nav_sig and (delta_omega * w_nav_c < -1e-4)
        reversed_dir = opposing and (angular_z_out * w_nav_c < -1e-4)
        cancelled = opposing and (reversed_dir or (abs(angular_z_out) <= 0.25 * abs(w_nav_c)))

        self.last_reactive_debug = {
            "offset": offset,
            "dist": float(dist),
            "pace_scale": round(pace_scale, 4),
            "cp_active": cp_active,
            "delta_omega": delta_omega,
            "omega_nav_in": float(angular_z_in),
            "omega_out": float(angular_z_out),
            "near_edge_eff": near_edge,
            "nav_cancelled": cancelled,
            "nav_reversed": reversed_dir,
        }
        self.last_reason_code = "ESCORT_VELOCITY_PASS"
        return linear_x_out, linear_y_out, angular_z_out, "ESCORT_VELOCITY_PASS"
