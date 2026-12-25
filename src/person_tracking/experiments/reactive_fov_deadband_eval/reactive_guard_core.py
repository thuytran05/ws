#!/usr/bin/env python3
"""Reactive (non-predictive) FOV velocity guard for experimental comparison.

Subclasses production VelocityGuard without modifying any production file.
Forces predictive_fov_enabled = False (no future rollout, no passenger velocity
prediction, no candidate set, no multi-objective cost) while preserving 100% of
production safety gates, distance modulation/hysteresis, rear-camera sign
convention, near-edge slowdown & conflict stop, lateral clearance, and velocity
clamping.

Supports two angular trimming laws:
- Rule A ("step", production legacy non-predictive law):
    if |e| <= b: delta_omega = 0
    else:        delta_omega = clamp(-Kp * e, -trim_angular_max, trim_angular_max)
- Rule B ("continuous", continuous deadband law):
    err = sign(e) * max(0, |e| - b)
    delta_omega = clamp(-Kp * err, -trim_angular_max, trim_angular_max)
"""

import math
import time
from typing import Dict, Optional, Tuple

from person_tracking.velocity_guard import GuardLimits, VelocityGuard


def compute_reactive_trim(
    offset: float,
    deadband_offset: float,
    trim_kp: float,
    trim_angular_max: float,
    trim_law: str = "continuous",
) -> float:
    """Pure mathematical helper for Rule A ('step') and Rule B ('continuous').

    Rear-camera sign convention:
    - offset > 0 (passenger on right side of rear image) -> CW rotation (delta_omega < 0)
    - offset < 0 (passenger on left side of rear image)  -> CCW rotation (delta_omega > 0)
    """
    e = float(offset)
    b = max(0.0, float(deadband_offset))
    kp = max(0.0, float(trim_kp))
    w_max = max(0.0, float(trim_angular_max))

    if abs(e) <= b:
        return 0.0

    if trim_law == "step":
        raw = -kp * e
    elif trim_law == "continuous":
        sign_e = 1.0 if e > 0.0 else -1.0
        err = sign_e * max(0.0, abs(e) - b)
        raw = -kp * err
    else:
        raise ValueError(f"Unsupported trim_law: {trim_law!r} (expected 'step' or 'continuous')")

    return max(-w_max, min(w_max, raw))


class ReactiveVelocityGuard(VelocityGuard):
    """Non-predictive VelocityGuard supporting Rule A ('step') and Rule B ('continuous').

    Does NOT add any ad-hoc anti-cancellation bypass so we can objectively measure
    whether continuous deadband + parameter tuning resolves Nav2 yaw cancellation.
    """

    def __init__(
        self,
        limits: Optional[GuardLimits] = None,
        trim_law: str = "continuous",
        ignore_obs_near_edge_flag: bool = False,
    ):
        if trim_law not in ("step", "continuous"):
            raise ValueError(f"Unsupported trim_law: {trim_law!r}")
        lim = limits or GuardLimits()
        lim.predictive_fov_enabled = False
        super().__init__(limits=lim)
        self.trim_law = trim_law
        # Default False mirrors production (obs["near_edge"] OR |e| > near_edge_threshold).
        # Set True ONLY in diagnostic tests to isolate VelocityGuard threshold from perception flag.
        self.ignore_obs_near_edge_flag = bool(ignore_obs_near_edge_flag)
        self.last_reactive_debug: Dict = {}

    def process_velocity(self, now_mono: Optional[float] = None) -> Tuple[float, float, float, str]:
        if now_mono is None:
            now_mono = time.monotonic()

        self.last_reactive_debug = {}
        # Guarantee predictive mode stays disabled even if limits mutated externally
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

        # Zero Nav2 Command Invariance
        if abs(linear_x_in) < 1e-4 and abs(linear_y_in) < 1e-4 and abs(angular_z_in) < 1e-4:
            self.last_reason_code = "ZERO_NAV2_CMD"
            return 0.0, 0.0, 0.0, "ZERO_NAV2_CMD"

        # Final XY alignment exemption (unchanged from production VelocityGuard)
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

        # Distance calculation & hysteresis stop (2.5m stop / 2.2m resume, unchanged)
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

        # Linear speed modulation based on distance (2.0-2.5m linear ramp, unchanged)
        if dist > self.limits.safe_dist_max:
            scale = max(
                0.0,
                1.0 - (dist - self.limits.safe_dist_max) / (self.limits.stop_dist - self.limits.safe_dist_max),
            )
            v_x_allowed = min(linear_x_in, linear_x_in * scale)
        else:
            v_x_allowed = max(0.0, linear_x_in)

        # Lateral offset validation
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
        near_edge = near_edge_off if self.ignore_obs_near_edge_flag else (near_edge_obs or near_edge_off)

        delta_omega = compute_reactive_trim(
            offset=offset,
            deadband_offset=self.limits.deadband_offset,
            trim_kp=self.limits.trim_kp,
            trim_angular_max=self.limits.trim_angular_max,
            trim_law=self.trim_law,
        )

        # Near-edge slowdown & opposing-turn conflict stop (preserved intact)
        if near_edge:
            v_x_allowed *= self.limits.near_edge_linear_scale
            if (delta_omega < -0.05 and angular_z_in > 0.05) or (delta_omega > 0.05 and angular_z_in < -0.05):
                self.last_reactive_debug = {
                    "offset": offset,
                    "delta_omega": delta_omega,
                    "omega_nav_in": float(angular_z_in),
                    "omega_out": 0.0,
                    "near_edge_obs": near_edge_obs,
                    "near_edge_off": near_edge_off,
                    "near_edge_eff": True,
                    "edge_conflict_stop": True,
                    "nav_opposing_trim": True,
                    "nav_cancelled": True,
                    "nav_reversed": False,
                }
                self.last_reason_code = "NAV2_EDGE_TURNING_CONFLICT_STOP"
                return 0.0, 0.0, 0.0, "NAV2_EDGE_TURNING_CONFLICT_STOP"

        angular_z_out = angular_z_in + delta_omega
        angular_z_out = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, angular_z_out))
        linear_x_out = max(0.0, min(self.limits.max_linear_x, v_x_allowed))
        linear_y_out = self._compute_allowed_vy(linear_y_in, now_mono)

        # Diagnostics: quantify Nav2 yaw cancellation / reversal caused by trim
        w_nav_c = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, float(angular_z_in)))
        nav_sig = abs(w_nav_c) > 0.03
        opposing = nav_sig and (delta_omega * w_nav_c < -1e-4)
        reversed_dir = opposing and (angular_z_out * w_nav_c < -1e-4)
        cancelled = opposing and (reversed_dir or (abs(angular_z_out) <= 0.25 * abs(w_nav_c)))

        self.last_reactive_debug = {
            "offset": offset,
            "delta_omega": delta_omega,
            "omega_nav_in": float(angular_z_in),
            "omega_out": float(angular_z_out),
            "near_edge_obs": near_edge_obs,
            "near_edge_off": near_edge_off,
            "near_edge_eff": near_edge,
            "edge_conflict_stop": False,
            "nav_opposing_trim": opposing,
            "nav_cancelled": cancelled,
            "nav_reversed": reversed_dir,
        }
        self.last_reason_code = "ESCORT_VELOCITY_PASS"
        return linear_x_out, linear_y_out, angular_z_out, "ESCORT_VELOCITY_PASS"
