"""Velocity Guard module for escort robot in person_tracking Phase 7 & 8.

Safety Principles & Specifications:
1. Topic Chain:
   Nav2 cmd_vel_smoothed -> escort_velocity_guard -> cmd_vel_guarded -> Collision Monitor -> cmd_vel -> base.
   Strictly ZERO /cmd_vel publishers in person_tracking.
   No twist_mux in the chain.

2. Active Continuous Zeroing:
   Default output is strictly all-zero Twist at 20 Hz.
   Zero output triggered immediately on ANY violation or non-NAVIGATING state
   (IDLE, LOCKED_WAIT_DESTINATION, WAITING_FOR_PASSENGER, ABORTING, ARRIVED, FAULT).

3. Motion Gating Conditions (ALL must pass for non-zero output):
   - FSM state is NAVIGATING and locked == True.
   - Heartbeat from /tracking/session_state is fresh (<= 1.0s).
   - Valid observation from bound session, source, and track has been received.
   - Passenger observation is fresh (<= 0.40s) and obs_fresh == True.
   - Verified depth only: depth_proven == True and depth_valid == True.
     If UNVERIFIED_ALIGNMENT, missing, or invalid depth -> degraded zero velocity.
   - Fresh cmd_vel_smoothed received (<= 0.20s).
   - cmd_vel_smoothed was received strictly AFTER the motion gate opened (no stale buffered commands).
   - Old cmd_vel revoked on any state transition, stale observation, or session change.

4. Distance-Based Speed Limiting:
   - Safe zone [1.2m, 2.0m]: pass-through Nav2 speed (v_x = v_x_in).
   - Range (2.0m, 2.5m]: linear ceiling reduction: scale = (1.0 - (d - 2.0) / 0.5).
     v_x = min(v_x_in, v_x_in * scale).
   - Boundary at d >= 2.5m: stop completely (v_x = 0, omega = 0), latch distance stop.
     Robot must NOT yaw or turn when distance requires stop.
   - Hysteresis: while latched, remain stopped until passenger returns to <= 2.2m.
   - Below 1.2m: safe close range, maintain Nav2 speed, never accelerate, never reverse (v_x >= 0).
   - Keep linear.y = 0.0 strictly.

5. Angular Trimming (Continuous Deadband Delta omega), Corner Pacing & Conflict Resolution:
   - Rear camera coordinate transform (faces backward):
     * center_offset_x_norm > 0 (target on right in rear image) -> CW rotation (delta_omega < 0).
     * center_offset_x_norm < 0 (target on left in rear image) -> CCW rotation (delta_omega > 0).
   - Continuous deadband (Rule B, default b = 0.40, Kp = 0.50, |Delta omega| <= 0.15 rad/s):
     * error = sign(offset) * max(0, |offset| - deadband_offset)
     * delta_omega = clip(-trim_kp * error, -trim_angular_max, trim_angular_max)
   - Decoupled continuous bilinear corner pacing (default d_start = 1.50 m, d_span = 0.50 m,
     w_th = 0.05 rad/s, w_span = 0.10 rad/s, min_scale = 0.30):
     * Caps ONLY forward linear.x; never alters linear.y or angular.z.
     * w_fac = clip((|omega_in| - w_th) / w_span, 0, 1)
     * d_fac = clip((d - d_start) / d_span, 0, 1)
     * pace_scale = 1 - (1 - min_scale) * w_fac * d_fac
     * v_x_allowed = min(v_x_before_cp, max_linear_x * pace_scale)
   - Near-edge speed reduction: |offset| > 0.70 -> reduce linear speed by 50%.
   - Zero Nav2 Command Invariance: if Nav2 cmd is 0 (v_x == 0 and omega == 0) -> output 0.
   - Conflict Resolution: if Nav2 turn opposes trimming at the edge, prioritize stop/wait.
     * offset > 0.70 (trim CW, delta_omega < -0.05) and Nav2 omega_in > 0.05 (CCW) -> stop/wait.
     * offset < -0.70 (trim CCW, delta_omega > 0.05) and Nav2 omega_in < -0.05 (CW) -> stop/wait.
   - Predictive FOV mode is preserved intact in source but disabled by default
     (predictive_fov_enabled = False).
"""

from dataclasses import dataclass
import math
import time
from typing import Optional, Tuple


@dataclass
class GuardLimits:
    safe_dist_min: float = 1.2
    safe_dist_max: float = 2.0
    stop_dist: float = 2.5
    resume_dist: float = 2.2
    max_linear_x: float = 0.50
    max_linear_y: float = 0.20
    allow_lateral_y: bool = False
    lateral_side_clearance_m: float = 0.45
    max_angular_z: float = 0.40
    trim_angular_max: float = 0.15
    deadband_offset: float = 0.40
    trim_kp: float = 0.50
    near_edge_threshold: float = 0.70
    near_edge_linear_scale: float = 0.50
    corner_pacing_enabled: bool = True
    corner_pacing_dist_start: float = 1.50
    corner_pacing_dist_span: float = 0.50
    corner_pacing_omega_thresh: float = 0.05
    corner_pacing_omega_span: float = 0.10
    corner_pacing_min_scale: float = 0.30
    cmd_stale_timeout_sec: float = 0.20
    passenger_timeout_sec: float = 0.40
    heartbeat_timeout_sec: float = 1.0
    predictive_fov_enabled: bool = False
    camera_hfov_deg: float = 60.0
    camera_x_offset: float = 0.20
    predictive_horizon_sec: float = 0.80
    predictive_fov_limit: float = 0.88
    predictive_fov_soft_zone: float = 0.55
    manual_hold_timeout_sec: float = 0.35
    manual_reverse_enabled: bool = True
    manual_max_reverse_linear_x: float = 0.15
    manual_reverse_require_scan: bool = True
    scan_timeout_sec: float = 1.0
    inner_corner_dist_thresh: float = 0.85
    inner_corner_person_dist_safe: float = 1.50
    inner_corner_person_dist_crawl: float = 1.75


class VelocityGuard:
    """Core mathematical engine and safety policy for velocity modulation and gating."""

    def __init__(self, limits: Optional[GuardLimits] = None):
        self.limits = limits or GuardLimits()

        # Motion gate timing
        self.motion_gate_opened_mono_time: float = 0.0
        self.is_gate_open: bool = False

        # Freshness timestamps (monotonic)
        self.last_cmd_vel_mono_time: float = 0.0
        self.last_session_state_mono_time: float = 0.0
        self.last_observation_mono_time: float = 0.0
        self.last_camera_frame_mono_time: float = 0.0
        self.last_passenger_seen_mono_time: float = 0.0

        # Session, source and goal binding
        self.current_session_id: str = ""
        self.bound_track_id: Optional[int] = None
        self.bound_source_session_id: str = ""
        self.bound_mission_id: Optional[str] = None
        self.bound_goal_attempt_id: Optional[str] = None
        self.bound_nav2_uuid: Optional[str] = None
        self.last_heartbeat_stamp: Tuple[int, int] = (-1, -1)
        self.last_received_obs_stamp: Tuple[int, int] = (-1, -1)
        self.last_valid_obs_stamp: Tuple[int, int] = (-1, -1)
        self.last_obs_stamp: Tuple[int, int] = (-1, -1)
        self.last_valid_observation: Optional[dict] = None
        self.valid_obs_count: int = 0
        self.latest_position_invalid: bool = False
        self.latest_depth_invalid: bool = False
        self.camera_ready: bool = True
        self.camera_readiness_reason: str = ""

        # Latest inputs
        self.latest_session_state: Optional[dict] = None
        self.latest_observation: Optional[dict] = None
        self.latest_cmd_vel: Optional[dict] = None  # {linear_x, linear_y, angular_z}

        # Distance stop hysteresis latch
        self.distance_stop_latched: bool = False

        # Robot odom & passenger relative kinematics (for predictive FOV regulation)
        self.latest_odom: Optional[dict] = None
        self.last_odom_mono_time: float = 0.0
        self._prev_p_base: Optional[Tuple[float, float, float]] = None
        self._person_vel_base: Tuple[float, float] = (0.0, 0.0)
        self.last_predicted_max_offset: float = 0.0

        # Real-robot LiDAR inner-corner clearance (left / right side sectors)
        self.inner_left_dist: float = float('inf')
        self.inner_right_dist: float = float('inf')
        self.last_scan_mono_time: float = 0.0

        # Manual hold-to-drive teleop state (only active when idle & unlocked)
        self.latest_manual_cmd: Optional[dict] = None
        self.last_manual_cmd_mono_time: float = 0.0

        # Diagnostics
        self.last_reason_code: str = "INITIAL_ZERO"
        self.last_corner_pace_scale: float = 1.0
        self.last_corner_pacing_active: bool = False
        self.last_delta_omega: float = 0.0

    def compute_continuous_deadband_trim(self, offset: float) -> float:
        """Compute continuous deadband angular trim delta_omega (Rule B).

        Rear-camera sign convention:
        - offset > 0 (target right in rear image) -> CW rotation (delta_omega < 0)
        - offset < 0 (target left in rear image)  -> CCW rotation (delta_omega > 0)
        """
        e = float(offset)
        b = max(0.0, float(self.limits.deadband_offset))
        kp = max(0.0, float(self.limits.trim_kp))
        w_max = max(0.0, float(self.limits.trim_angular_max))
        if abs(e) <= b:
            return 0.0
        sign_e = 1.0 if e > 0.0 else -1.0
        error = sign_e * max(0.0, abs(e) - b)
        raw = -kp * error
        return max(-w_max, min(w_max, raw))

    def compute_corner_pace_scale(self, dist: float, angular_z_in: float) -> float:
        """Compute C0-continuous bilinear forward speed ceiling multiplier in [min_scale, 1.0].

        Applies ONLY to forward linear.x; never alters linear.y or angular.z.
        """
        if not self.limits.corner_pacing_enabled:
            return 1.0
        d = float(dist)
        w = abs(float(angular_z_in))
        w_th = float(self.limits.corner_pacing_omega_thresh)
        d_start = float(self.limits.corner_pacing_dist_start)
        if w <= w_th or d <= d_start:
            return 1.0
        w_span = max(1e-6, float(self.limits.corner_pacing_omega_span))
        d_span = max(1e-6, float(self.limits.corner_pacing_dist_span))
        min_scale = float(self.limits.corner_pacing_min_scale)
        w_fac = min(1.0, max(0.0, (w - w_th) / w_span))
        d_fac = min(1.0, max(0.0, (d - d_start) / d_span))
        return 1.0 - (1.0 - min_scale) * w_fac * d_fac

    def update_session_state(self, session_payload: dict, now_mono: Optional[float] = None):
        if now_mono is None:
            now_mono = time.monotonic()

        # Reject out-of-order or stale heartbeat after restart / delay
        stamp = session_payload.get("stamp", {})
        hb_sec = stamp.get("sec", -1)
        hb_nanosec = stamp.get("nanosec", -1)
        if isinstance(hb_sec, int) and isinstance(hb_nanosec, int) and hb_sec >= 0:
            if (hb_sec, hb_nanosec) < self.last_heartbeat_stamp:
                # Stale heartbeat from before restart or network delay: reject!
                return
            self.last_heartbeat_stamp = (hb_sec, hb_nanosec)

        new_sess_id = session_payload.get("session_id", "")
        # Session changed: reset session-bound state and revoke old commands
        if new_sess_id != self.current_session_id:
            self.current_session_id = new_sess_id
            self.bound_track_id = session_payload.get("person_track_id")
            self.bound_source_session_id = session_payload.get("source_session_id", "")
            self.bound_mission_id = session_payload.get("mission_id")
            self.bound_goal_attempt_id = session_payload.get("goal_attempt_id")
            self.bound_nav2_uuid = session_payload.get("nav2_uuid")
            self.last_received_obs_stamp = (-1, -1)
            self.last_valid_obs_stamp = (-1, -1)
            self.last_obs_stamp = (-1, -1)
            self.last_valid_observation = None
            self.valid_obs_count = 0
            self.latest_position_invalid = False
            self.latest_depth_invalid = False
            self.camera_ready = True
            self.camera_readiness_reason = ""
            self.last_observation_mono_time = 0.0
            self.last_camera_frame_mono_time = 0.0
            self.last_passenger_seen_mono_time = 0.0
            self.latest_cmd_vel = None
            self.motion_gate_opened_mono_time = 0.0
            self.is_gate_open = False
            self.distance_stop_latched = False
        else:
            self.bound_track_id = session_payload.get("person_track_id")
            src_sess = session_payload.get("source_session_id", "")
            if src_sess:
                self.bound_source_session_id = src_sess

            new_goal_attempt = session_payload.get("goal_attempt_id")
            new_mission_id = session_payload.get("mission_id")
            new_nav2_uuid = session_payload.get("nav2_uuid")

            # Detect goal change even within the same session
            goal_changed = (
                self.bound_goal_attempt_id is not None
                and new_goal_attempt is not None
                and new_goal_attempt != self.bound_goal_attempt_id
            ) or (
                self.bound_mission_id is not None
                and new_mission_id is not None
                and new_mission_id != self.bound_mission_id
            )

            if goal_changed:
                # Cancel/clear cached cmd_vel when goal changes, even within same session!
                self.latest_cmd_vel = None
                self.motion_gate_opened_mono_time = now_mono

            self.bound_mission_id = new_mission_id
            self.bound_goal_attempt_id = new_goal_attempt
            self.bound_nav2_uuid = new_nav2_uuid

        prev_state = self.latest_session_state.get("state") if self.latest_session_state else None
        curr_state = session_payload.get("state")
        locked = session_payload.get("locked", False)

        self.latest_session_state = session_payload
        self.last_session_state_mono_time = now_mono

        # Track motion gate opening event: heartbeat MUST NOT reopen gate while obs fault/camera block is active
        if curr_state == "NAVIGATING" and locked:
            final_align = bool(session_payload.get("final_xy_reached", False))
            session_obs_ok = (
                session_payload.get("obs_fresh") is True
                and session_payload.get("depth_proven") is True
                and session_payload.get("position_valid") is True
            )
            has_valid_obs = (
                self.camera_ready
                and not self.latest_position_invalid
                and not self.latest_depth_invalid
                and session_obs_ok
                and self.valid_obs_count > 0
                and self.last_valid_observation is not None
                and (now_mono - self.last_passenger_seen_mono_time <= self.limits.passenger_timeout_sec)
                and self.last_valid_obs_stamp >= self.last_received_obs_stamp
            )
            if final_align and self.camera_ready and self._is_camera_stream_fresh(now_mono):
                if not self.is_gate_open or prev_state != "NAVIGATING":
                    self.motion_gate_opened_mono_time = now_mono
                    self.is_gate_open = True
                    self.latest_cmd_vel = None
            elif has_valid_obs:
                # Only open on fresh transition into NAVIGATING; if already in NAVIGATING with closed gate,
                # require a new valid observation to reopen.
                if prev_state != "NAVIGATING":
                    self.motion_gate_opened_mono_time = now_mono
                    self.is_gate_open = True
                    self.latest_cmd_vel = None
            else:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                self.motion_gate_opened_mono_time = 0.0
        else:
            self.is_gate_open = False
            self.latest_cmd_vel = None  # Revoke old cmd_vel on WAIT/ABORT/FAULT/etc.
            self.motion_gate_opened_mono_time = 0.0
            self.distance_stop_latched = False

    def update_observation(self, obs_payload: dict, now_mono: Optional[float] = None):
        """Validate observation stamp/sequence, session/track binding, and observation quality.
        
        Heartbeat, empty frames, repeated frames, wrong source frames, or invalid/unconfirmed
        candidates MUST NOT extend passenger seen time!
        """
        if now_mono is None:
            now_mono = time.monotonic()

        if not isinstance(obs_payload, dict):
            return

        # 1. Validate stamp
        stamp = obs_payload.get("stamp")
        if not isinstance(stamp, dict):
            return
        sec = stamp.get("sec")
        nanosec = stamp.get("nanosec")
        if not isinstance(sec, int) or not isinstance(nanosec, int):
            return
        if sec < 0 or nanosec < 0 or nanosec >= 1_000_000_000:
            return
        if sec == 0 and nanosec == 0:
            return  # Stamp 0/0 is invalid

        # 2. Validate source session and monotonic received-frame sequence BEFORE error/camera checks
        src_sess = str(obs_payload.get("source_session_id", ""))
        if not src_sess:
            return
        if self.bound_source_session_id and src_sess != self.bound_source_session_id:
            # Different source session: do not advance received stamp or extend seen time
            return
        if (sec, nanosec) <= self.last_received_obs_stamp:
            # Duplicate or out-of-order older frame: MUST NOT clear error state or reopen motion!
            return
        self.last_received_obs_stamp = (sec, nanosec)

        # 2b. Camera readiness gate: persistently block until camera_ready!=False AND fresh valid obs arrives
        if obs_payload.get("camera_ready", True) is False:
            self.camera_ready = False
            raw_cam_reason = str(obs_payload.get("camera_readiness_reason") or "CAMERA_NOT_READY")
            self.camera_readiness_reason = raw_cam_reason if "CAMERA" in raw_cam_reason else f"CAMERA_NOT_READY:{raw_cam_reason}"
            self.is_gate_open = False
            self.latest_cmd_vel = None
            self.motion_gate_opened_mono_time = 0.0
            self._prev_p_base = None
            self._person_vel_base = (0.0, 0.0)
            self.last_reason_code = self.camera_readiness_reason
            return

        # Fresh, in-order, matching-source frame from ready camera (separate from passenger seen time!)
        self.last_camera_frame_mono_time = now_mono
        self.last_observation_mono_time = now_mono

        # 3. Match candidate for bound locked track ID
        track_id = self.bound_track_id
        if track_id is None and self.latest_session_state:
            track_id = self.latest_session_state.get("person_track_id")
        if track_id is None:
            return

        candidates = obs_payload.get("candidates", [])
        if not isinstance(candidates, list) or len(candidates) == 0:
            return

        matched = None
        for c in candidates:
            if c.get("track_id") == track_id:
                matched = c
                break

        if matched is None:
            return

        # 4. Validate candidate quality, shoulder lateral position ([-1, 1]) & torso depth
        if not matched.get("is_confirmed", False):
            return
        if matched.get("is_ambiguous", False):
            return

        offset = matched.get("center_offset_x_norm")
        pos_valid = (
            matched.get("position_valid") is True
            and offset is not None
            and not isinstance(offset, bool)
            and isinstance(offset, (int, float))
            and math.isfinite(offset)
            and -1.0 <= float(offset) <= 1.0
        )
        if not pos_valid:
            # Never reuse stale offset e or buffered cmd_vel when shoulder observation became invalid
            self.latest_position_invalid = True
            self.is_gate_open = False
            self.latest_cmd_vel = None
            self.motion_gate_opened_mono_time = 0.0
            self._prev_p_base = None
            self._person_vel_base = (0.0, 0.0)
            return

        depth = matched.get("torso_depth_m")
        depth_ok = (
            matched.get("depth_valid") is True
            and depth is not None
            and not isinstance(depth, bool)
            and isinstance(depth, (int, float))
            and math.isfinite(depth)
            and float(depth) > 0.0
        )
        if not depth_ok:
            # Never reuse stale depth d or buffered cmd_vel when torso depth became invalid
            self.latest_depth_invalid = True
            self.is_gate_open = False
            self.latest_cmd_vel = None
            self.motion_gate_opened_mono_time = 0.0
            self._prev_p_base = None
            self._person_vel_base = (0.0, 0.0)
            return

        # All validation passed: camera is confirmed ready and observation is fresh & valid
        if not self.bound_source_session_id:
            self.bound_source_session_id = src_sess

        self.camera_ready = True
        self.camera_readiness_reason = ""
        self.last_valid_obs_stamp = (sec, nanosec)
        self.last_obs_stamp = (sec, nanosec)
        self.last_passenger_seen_mono_time = now_mono
        self.last_observation_mono_time = now_mono
        self.last_valid_observation = matched
        self.latest_observation = obs_payload
        self.valid_obs_count += 1
        self.latest_position_invalid = False
        self.latest_depth_invalid = False
        if self.limits.predictive_fov_enabled:
            self._update_passenger_kinematics(float(depth), float(offset), float(sec) + float(nanosec) * 1e-9, now_mono)

        # Open gate only if session is NAVIGATING, locked, and session-level flags are valid
        if (
            self.latest_session_state
            and self.latest_session_state.get("state") == "NAVIGATING"
            and self.latest_session_state.get("locked", False)
            and self.latest_session_state.get("obs_fresh") is True
            and self.latest_session_state.get("depth_proven") is True
            and self.latest_session_state.get("position_valid") is True
        ):
            if not self.is_gate_open:
                self.is_gate_open = True
                self.motion_gate_opened_mono_time = now_mono
                self.latest_cmd_vel = None  # Clear any pre-recovery commands


    def update_manual_cmd(
        self,
        active: bool,
        linear_x: float = 0.0,
        linear_y: float = 0.0,
        angular_z: float = 0.0,
        press_id: str = "",
        now_mono: Optional[float] = None,
    ):
        if now_mono is None:
            now_mono = time.monotonic()
        if not active:
            self.latest_manual_cmd = None
            self.last_manual_cmd_mono_time = 0.0
            return
        try:
            lx = float(linear_x)
            ly = float(linear_y)
            az = float(angular_z)
        except (TypeError, ValueError):
            self.latest_manual_cmd = None
            self.last_manual_cmd_mono_time = 0.0
            return
        if not (math.isfinite(lx) and math.isfinite(ly) and math.isfinite(az)):
            self.latest_manual_cmd = None
            self.last_manual_cmd_mono_time = 0.0
            return
        self.latest_manual_cmd = {
            "active": True,
            "linear_x": lx,
            "linear_y": 0.0,
            "angular_z": az,
            "press_id": str(press_id or ""),
        }
        self.last_manual_cmd_mono_time = now_mono

    def evaluate_manual_teleop(self, now_mono: float) -> Tuple[float, float, float, str]:
        if not self.latest_manual_cmd or not self.latest_manual_cmd.get("active", False):
            return 0.0, 0.0, 0.0, "MANUAL_INACTIVE"
        if (now_mono - self.last_manual_cmd_mono_time) > self.limits.manual_hold_timeout_sec:
            self.latest_manual_cmd = None
            return 0.0, 0.0, 0.0, "MANUAL_TIMEOUT_ZERO"
        if self.latest_session_state:
            locked = bool(self.latest_session_state.get("locked", False))
            st = str(self.latest_session_state.get("state", "IDLE")).upper()
            if locked or st in ("NAVIGATING", "WAITING_FOR_PASSENGER", "PAUSED", "ABORTING", "LOCKED_WAIT_DESTINATION"):
                self.latest_manual_cmd = None
                return 0.0, 0.0, 0.0, "MANUAL_BLOCKED_BY_ESCORT_SESSION"
        lx = float(self.latest_manual_cmd["linear_x"])
        if lx < 0.0:
            if not self.limits.manual_reverse_enabled or self.limits.manual_max_reverse_linear_x <= 0.0:
                return 0.0, 0.0, 0.0, "MANUAL_REVERSE_DISABLED"
            if self.limits.manual_reverse_require_scan and (
                self.last_scan_mono_time <= 0.0
                or (now_mono - self.last_scan_mono_time) > self.limits.scan_timeout_sec
            ):
                return 0.0, 0.0, 0.0, "MANUAL_REVERSE_SCAN_UNAVAILABLE"
            vx = max(-self.limits.manual_max_reverse_linear_x, lx)
        else:
            vx = min(self.limits.max_linear_x, lx)
        wz = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, float(self.latest_manual_cmd["angular_z"])))
        return vx, 0.0, wz, "MANUAL_TELEOP_PASS"

    def update_cmd_vel(self, linear_x: float, linear_y: float, angular_z: float, now_mono: Optional[float] = None):
        if now_mono is None:
            now_mono = time.monotonic()
        # Discard any velocity command received while motion gate is closed
        if not self.is_gate_open:
            self.latest_cmd_vel = None
            return
        try:
            lx = float(linear_x)
            ly = float(linear_y)
            az = float(angular_z)
        except (TypeError, ValueError):
            lx, ly, az = float("nan"), float("nan"), float("nan")

        self.latest_cmd_vel = {
            "linear_x": lx,
            "linear_y": ly,
            "angular_z": az,
        }
        self.last_cmd_vel_mono_time = now_mono

    def _is_camera_stream_fresh(self, now_mono: float) -> bool:
        """Return True iff a fresh, in-order, matching-source camera frame arrived within timeout."""
        if self.last_camera_frame_mono_time <= 0.0:
            return False
        return (now_mono - self.last_camera_frame_mono_time) <= self.limits.passenger_timeout_sec

    def evaluate_motion_gate(self, now_mono: Optional[float] = None) -> Tuple[bool, str]:
        if now_mono is None:
            now_mono = time.monotonic()

        if self.latest_session_state is None:
            return False, "NO_SESSION_STATE"

        # 1. Heartbeat check (<= 1.0s)
        heartbeat_age = now_mono - self.last_session_state_mono_time
        if heartbeat_age > self.limits.heartbeat_timeout_sec:
            self.is_gate_open = False
            return False, "HEARTBEAT_STALE"

        # 2. State & Lock check (must be NAVIGATING, locked == True, and NOT user_paused)
        state = self.latest_session_state.get("state")
        locked = self.latest_session_state.get("locked", False)
        if not locked or state != "NAVIGATING":
            self.is_gate_open = False
            self.latest_cmd_vel = None
            return False, f"GATE_CLOSED_{state}"
        if self.latest_session_state.get("user_paused") is True:
            self.is_gate_open = False
            self.latest_cmd_vel = None
            return False, "GATE_CLOSED_USER_PAUSED"

        # 2b. Persistent camera readiness block ALWAYS applies (never bypassed by final_xy_reached)
        if not self.camera_ready:
            self.is_gate_open = False
            self.latest_cmd_vel = None
            return False, self.camera_readiness_reason or "CAMERA_NOT_READY"

        final_align = bool(self.latest_session_state.get("final_xy_reached", False))

        if final_align:
            # 2c. Live camera observation stream freshness ALWAYS applies during final_xy_reached
            # (uses camera frame arrival time, NOT last passenger seen time!)
            if self.last_camera_frame_mono_time <= 0.0:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                return False, "NO_OBSERVATION_STREAM"
            if (now_mono - self.last_camera_frame_mono_time) > self.limits.passenger_timeout_sec:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                return False, "OBSERVATION_STREAM_STALE"
        else:

            # 3. Observation validation: must have at least one valid observation from start
            if self.valid_obs_count == 0 or self.last_valid_observation is None or self.last_passenger_seen_mono_time <= 0.0:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                return False, "NO_VALID_OBSERVATION"

            # 4. Observation freshness (<= 0.40s)
            obs_fresh = self.latest_session_state.get("obs_fresh") is True
            obs_age = now_mono - self.last_passenger_seen_mono_time
            if obs_age > self.limits.passenger_timeout_sec or not obs_fresh:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                return False, "OBSERVATION_AGE_EXCEEDED" if obs_age > self.limits.passenger_timeout_sec else "OBSERVATION_STALE"

            # 5. Lateral shoulder position validity check (never use stale e or e=0 fallback!)
            if self.latest_session_state.get("position_valid") is not True or self.latest_position_invalid:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                return False, "INVALID_LATERAL_POSITION"

            # 6. Depth validity check (verified torso depth required!)
            if self.latest_session_state.get("depth_proven") is not True or self.latest_depth_invalid:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                return False, "DEGRADED_UNVERIFIED_DEPTH"

            if self.last_valid_observation.get("depth_valid") is not True:
                self.is_gate_open = False
                self.latest_cmd_vel = None
                return False, "DEGRADED_UNVERIFIED_DEPTH"

        # Stale/invalid recovery handling: if gate was closed, open now and require a fresh post-recovery cmd_vel
        if not self.is_gate_open:
            self.is_gate_open = True
            self.motion_gate_opened_mono_time = now_mono
            self.latest_cmd_vel = None
            return False, "NO_CMD_VEL"

        # 6. Nav2 cmd_vel existence and arrival ordering
        if self.latest_cmd_vel is None:
            return False, "NO_CMD_VEL"

        if self.last_cmd_vel_mono_time < self.motion_gate_opened_mono_time:
            return False, "CMD_RECEIVED_BEFORE_GATE_OPENED"

        # 7. Nav2 cmd_vel freshness (<= 0.20s)
        cmd_age = now_mono - self.last_cmd_vel_mono_time
        if cmd_age > self.limits.cmd_stale_timeout_sec:
            return False, "CMD_VEL_STALE"

        return True, ("MOTION_GATE_FINAL_ALIGN" if final_align else "MOTION_GATE_OPEN")

    def evaluate_resume_readiness(self, now_mono: Optional[float] = None) -> Tuple[bool, str]:
        """Read-only safety readiness check for resuming from an active user PAUSED state."""
        if now_mono is None:
            now_mono = time.monotonic()
        if self.latest_session_state is None:
            return False, "NO_SESSION_STATE"
        if (now_mono - self.last_session_state_mono_time) > self.limits.heartbeat_timeout_sec:
            return False, "HEARTBEAT_STALE"
        if not self.latest_session_state.get("locked", False):
            return False, "NOT_LOCKED"
        if str(self.latest_session_state.get("state", "")).upper() == "PAUSED":
            if "pause_confirmed" not in self.latest_session_state:
                return False, "PAUSE_CONFIRMED_MISSING"
            raw_pc = self.latest_session_state.get("pause_confirmed")
            if not isinstance(raw_pc, bool):
                return False, "PAUSE_CONFIRMED_INVALID"
            if raw_pc is not True:
                return False, "PAUSE_NOT_CONFIRMED"
        if not self.camera_ready:
            return False, self.camera_readiness_reason or "CAMERA_NOT_READY"
        if self.valid_obs_count == 0 or self.last_valid_observation is None or self.last_passenger_seen_mono_time <= 0.0:
            return False, "NO_VALID_OBSERVATION"
        if (now_mono - self.last_passenger_seen_mono_time) > self.limits.passenger_timeout_sec:
            return False, "OBSERVATION_AGE_EXCEEDED"
        if self.latest_session_state.get("obs_fresh") is not True:
            return False, "OBSERVATION_STALE"
        if self.latest_session_state.get("position_valid") is not True or self.latest_position_invalid:
            return False, "INVALID_LATERAL_POSITION"
        if self.latest_session_state.get("depth_proven") is not True or self.latest_depth_invalid:
            return False, "DEGRADED_UNVERIFIED_DEPTH"
        depth = self.last_valid_observation.get("torso_depth_m")
        if depth is None or not math.isfinite(float(depth)) or float(depth) <= 0.0:
            return False, "DEGRADED_UNVERIFIED_DEPTH"
        if float(depth) > self.limits.resume_dist:
            return False, "DISTANCE_EXCEEDS_RESUME_LIMIT"
        offset = self.last_valid_observation.get("center_offset_x_norm")
        if offset is None or not math.isfinite(float(offset)) or abs(float(offset)) >= self.limits.near_edge_threshold:
            return False, "PASSENGER_NEAR_FOV_EDGE"
        if bool(self.last_valid_observation.get("near_edge", False)):
            return False, "PASSENGER_NEAR_FOV_EDGE"
        return True, "READY"

    def process_velocity(self, now_mono: Optional[float] = None) -> Tuple[float, float, float, str]:
        if now_mono is None:
            now_mono = time.monotonic()

        self.last_corner_pace_scale = 1.0
        self.last_corner_pacing_active = False
        self.last_delta_omega = 0.0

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

        # Sanity check: NaN/Inf on velocity inputs -> clamp to zero
        for val in (linear_x_in, linear_y_in, angular_z_in):
            if val is None or not isinstance(val, (int, float)) or not math.isfinite(val):
                self.last_reason_code = "INVALID_NUMERIC_VALUE"
                return 0.0, 0.0, 0.0, "INVALID_NUMERIC_VALUE"

        # Invariant: Zero Nav2 command -> Zero output (no self-motion!)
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

            # Without valid passenger observation during final alignment: disallow ALL translation,
            # allowing bounded in-place yaw rotation only.
            if abs(angular_z_out) < 1e-4:
                self.last_reason_code = "FINAL_ALIGN_TRANSLATION_BLOCKED_NO_PASSENGER"
                return 0.0, 0.0, 0.0, "FINAL_ALIGN_TRANSLATION_BLOCKED_NO_PASSENGER"
            self.last_reason_code = "ESCORT_FINAL_YAW_ALIGN_PASS"
            return 0.0, 0.0, angular_z_out, "ESCORT_FINAL_YAW_ALIGN_PASS"

        # Distance calculation
        dist = self.latest_session_state.get("person_distance_m")
        if dist is None or not isinstance(dist, (int, float)) or not math.isfinite(dist) or dist <= 0.0:
            self.last_reason_code = "INVALID_DISTANCE"
            return 0.0, 0.0, 0.0, "INVALID_DISTANCE"

        # Boundary condition at d >= 2.5m: robot must NOT yaw/turn when distance requires stop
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

        # Linear speed modulation based on distance
        if dist > self.limits.safe_dist_max:
            # Linear scaling from 1.0 down to 0.0 between 2.0m and 2.5m
            scale = max(0.0, 1.0 - (dist - self.limits.safe_dist_max) / (self.limits.stop_dist - self.limits.safe_dist_max))
            v_x_allowed = min(linear_x_in, linear_x_in * scale)
        elif dist < self.limits.safe_dist_min:
            # Below 1.2m: safe close range, maintain Nav2 speed, do not accelerate, never reverse
            v_x_allowed = max(0.0, linear_x_in)
        else:
            # Safe zone [1.2m, 2.0m]: pass-through Nav2 speed
            v_x_allowed = max(0.0, linear_x_in)

        # Angular trimming calculation using last valid observation (never default None to 0.0)
        raw_offset = self.last_valid_observation.get("center_offset_x_norm")
        if raw_offset is None or isinstance(raw_offset, bool) or not isinstance(raw_offset, (int, float)) or not math.isfinite(raw_offset):
            self.last_reason_code = "INVALID_LATERAL_POSITION"
            return 0.0, 0.0, 0.0, "INVALID_LATERAL_POSITION"
        offset = float(raw_offset)

        near_edge = bool(self.last_valid_observation.get("near_edge", False)) or abs(offset) > self.limits.near_edge_threshold

        delta_omega = self.compute_continuous_deadband_trim(offset)
        self.last_delta_omega = delta_omega

        if self.limits.predictive_fov_enabled and (abs(angular_z_in) > 0.05 or abs(offset) > 0.35 or near_edge):
            # Corner pacing: when turning a corner, slow linear progress if passenger lags > 1.65m
            # so the passenger reaches the intersection before inner-corner wall occlusion.
            v_turn_cap = max(0.0, min(self.limits.max_linear_x, v_x_allowed))
            # Preserve Nav2 planned turning curvature when angular_z_in exceeds max_angular_z
            if abs(angular_z_in) > self.limits.max_angular_z > 1e-4:
                curv_scale = max(0.40, self.limits.max_angular_z / abs(angular_z_in))
                v_turn_cap = min(v_turn_cap, max(0.0, linear_x_in) * curv_scale)
            if abs(angular_z_in) > 0.10 and float(dist) > 1.65:
                turn_pace = max(0.25, 1.0 - (float(dist) - 1.65) / 0.60)
                v_turn_cap = min(v_turn_cap, self.limits.max_linear_x * turn_pace)
            # Pre-corner wall-occlusion prevention using ONLY real /scan + observed depth:
            # When turning sharply near an inner corner wall while passenger is > 1.50m behind,
            # slow forward advance so the passenger catches up before the wall cuts line-of-sight.
            if abs(angular_z_in) > 0.25 and (now_mono - self.last_scan_mono_time) <= 1.0:
                inner_d = self.inner_left_dist if angular_z_in > 0.0 else self.inner_right_dist
                if inner_d < self.limits.inner_corner_dist_thresh and float(dist) > self.limits.inner_corner_person_dist_safe:
                    ratio = min(1.0, max(0.0, (float(dist) - self.limits.inner_corner_person_dist_safe) / max(0.05, self.limits.inner_corner_person_dist_crawl - self.limits.inner_corner_person_dist_safe)))
                    crawl_cap = 0.18 - ratio * 0.12  # 0.18 -> 0.06 m/s
                    v_turn_cap = min(v_turn_cap, crawl_cap)
            v_y_allowed = self._compute_allowed_vy(linear_y_in, now_mono)
            vx_sel, vy_sel, wz_sel, pred_off, pred_reason = self._select_predictive_twist(
                v_x_allowed=v_turn_cap,
                v_y_allowed=v_y_allowed,
                angular_z_in=angular_z_in,
                depth=float(dist),
                offset=offset,
            )
            self.last_predicted_max_offset = pred_off
            self.last_reason_code = pred_reason
            return vx_sel, vy_sel, wz_sel, pred_reason

        # Decoupled continuous bilinear corner pacing (non-predictive production mode):
        # Caps ONLY forward linear.x; never modifies linear.y or angular.z.
        v_x_before_cp = max(0.0, min(self.limits.max_linear_x, v_x_allowed))
        pace_scale = self.compute_corner_pace_scale(dist=float(dist), angular_z_in=float(angular_z_in))
        cp_cap = self.limits.max_linear_x * pace_scale
        self.last_corner_pace_scale = pace_scale
        self.last_corner_pacing_active = (pace_scale < 0.9999) and (cp_cap < v_x_before_cp - 1e-5)
        v_x_allowed = min(v_x_before_cp, cp_cap)

        # Near edge handling & conflict resolution
        if near_edge:
            v_x_allowed *= self.limits.near_edge_linear_scale
            if (delta_omega < -0.05 and angular_z_in > 0.05) or (delta_omega > 0.05 and angular_z_in < -0.05):
                self.last_reason_code = "NAV2_EDGE_TURNING_CONFLICT_STOP"
                return 0.0, 0.0, 0.0, "NAV2_EDGE_TURNING_CONFLICT_STOP"

        angular_z_out = angular_z_in + delta_omega
        angular_z_out = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, angular_z_out))
        linear_x_out = max(0.0, min(self.limits.max_linear_x, v_x_allowed))
        linear_y_out = self._compute_allowed_vy(linear_y_in, now_mono)
        self.last_reason_code = "ESCORT_VELOCITY_PASS"
        return linear_x_out, linear_y_out, angular_z_out, "ESCORT_VELOCITY_PASS"

    def _compute_allowed_vy(self, linear_y_in: float, now_mono: float) -> float:
        if not self.limits.allow_lateral_y or self.limits.max_linear_y <= 0.0:
            return 0.0
        vy = max(-self.limits.max_linear_y, min(self.limits.max_linear_y, float(linear_y_in)))
        if abs(vy) < 1e-4:
            return 0.0
        if (now_mono - self.last_scan_mono_time) > self.limits.scan_timeout_sec:
            return 0.0
        if vy > 0.0 and self.inner_left_dist < self.limits.lateral_side_clearance_m:
            return 0.0
        if vy < 0.0 and self.inner_right_dist < self.limits.lateral_side_clearance_m:
            return 0.0
        return vy

    def update_scan_sectors(self, left_min_m: float, right_min_m: float, now_mono: Optional[float] = None):
        if now_mono is None:
            now_mono = time.monotonic()
        self.inner_left_dist = float(left_min_m) if math.isfinite(left_min_m) else float('inf')
        self.inner_right_dist = float(right_min_m) if math.isfinite(right_min_m) else float('inf')
        self.last_scan_mono_time = now_mono

    def update_odom(self, linear_x: float, linear_y: float, angular_z: float, now_mono: Optional[float] = None):
        if now_mono is None:
            now_mono = time.monotonic()
        if all(isinstance(v, (int, float)) and math.isfinite(v) for v in (linear_x, linear_y, angular_z)):
            self.latest_odom = {"linear_x": float(linear_x), "linear_y": float(linear_y), "angular_z": float(angular_z)}
            self.last_odom_mono_time = now_mono

    def _update_passenger_kinematics(self, depth: float, offset: float, obs_t: float, now_mono: float):
        tan_half = math.tan(math.radians(self.limits.camera_hfov_deg / 2.0))
        x_opt = depth * offset * tan_half
        x_base = self.limits.camera_x_offset - depth
        y_base = x_opt

        if self._prev_p_base is not None:
            px, py, pt = self._prev_p_base
            dt = obs_t - pt
            if 0.02 <= dt <= 0.25:
                dp_x = (x_base - px) / dt
                dp_y = (y_base - py) / dt
                if self.latest_odom and (now_mono - self.last_odom_mono_time) <= 0.25:
                    vx_r = self.latest_odom["linear_x"]
                    vy_r = self.latest_odom["linear_y"]
                    wz_r = self.latest_odom["angular_z"]
                else:
                    vx_r, vy_r, wz_r = 0.0, 0.0, 0.0
                vx_true = dp_x + (vx_r - wz_r * y_base)
                vy_true = dp_y + (vy_r + wz_r * x_base)
                spd = math.hypot(vx_true, vy_true)
                if spd > 0.70:
                    scale = 0.70 / spd
                    vx_true *= scale
                    vy_true *= scale
                alpha = 0.25
                ovx, ovy = self._person_vel_base
                self._person_vel_base = ((1.0 - alpha) * ovx + alpha * vx_true, (1.0 - alpha) * ovy + alpha * vy_true)
            elif dt > 0.25 or dt < 0.0:
                self._person_vel_base = (0.0, 0.0)
        self._prev_p_base = (x_base, y_base, obs_t)

    def _select_predictive_twist(
        self, v_x_allowed: float, angular_z_in: float, depth: float, offset: float, v_y_allowed: float = 0.0
    ) -> Tuple[float, float, float, float, str]:
        tan_half = math.tan(math.radians(self.limits.camera_hfov_deg / 2.0))
        x0 = self.limits.camera_x_offset - depth
        y0 = depth * offset * tan_half
        pvx, pvy = self._person_vel_base

        w_nav = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, angular_z_in))
        w_trim = 0.0
        if abs(offset) > self.limits.deadband_offset:
            w_trim = max(-self.limits.trim_angular_max, min(self.limits.trim_angular_max, -self.limits.trim_kp * offset))
        w_assist = max(-self.limits.max_angular_z, min(self.limits.max_angular_z, w_nav + w_trim))

        w_options = [w_nav]
        if abs(w_nav) > 0.04:
            w_options.extend([0.5 * w_nav, 0.25 * w_nav, 0.0])
        if abs(w_nav) <= 0.12 or (w_assist * w_nav >= 0.0):
            if abs(w_assist - w_nav) > 0.01:
                w_options.append(w_assist)

        vy_options = [v_y_allowed, 0.0] if abs(v_y_allowed) > 1e-4 else [0.0]
        candidates = []
        for sv in (1.0, 0.65, 0.35, 0.15):
            vc = v_x_allowed * sv
            if vc > 1e-4:
                for vyc in vy_options:
                    for wc in w_options:
                        candidates.append((vc, vyc, wc))
        if abs(w_nav) > 0.02:
            candidates.append((0.0, 0.0, w_nav))
        candidates.append((0.0, 0.0, 0.0))

        steps = (0.2, 0.4, 0.6, 0.8)
        best_moving = None
        best_moving_cost = float("inf")
        best_any_offset = abs(offset)

        curr_abs_off = abs(offset)
        in_outer_band = curr_abs_off > self.limits.predictive_fov_limit
        for vc, vyc, wc in candidates:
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
                    if off_pred >= 0.95:
                        valid = False
                        break
                elif off_pred > self.limits.predictive_fov_limit:
                    valid = False
                    break
            if valid and in_outer_band and last_off >= curr_abs_off - 0.015:
                valid = False

            if valid:
                prog_reward = -2.0 * (vc / max(v_x_allowed, 1e-4))
                yaw_pen = 5.0 * abs(wc - w_nav)  # Nav2 owns yaw; only deviate if w_nav violates FOV
                fov_pen = 1.5 * max(0.0, max_off - self.limits.predictive_fov_soft_zone)
                cost = prog_reward + yaw_pen + fov_pen
                if cost < best_moving_cost:
                    best_moving_cost = cost
                    best_moving = (vc, vyc, wc, max_off)
            best_any_offset = min(best_any_offset, max_off)

        if best_moving is not None:
            vc, vyc, wc, max_off = best_moving
            reason = "ESCORT_PREDICTIVE_PASS" if abs(vc - v_x_allowed) < 1e-3 else "ESCORT_PREDICTIVE_SLOW"
            return vc, vyc, wc, max_off, reason

        return 0.0, 0.0, 0.0, best_any_offset, "ESCORT_PREDICTIVE_FOV_WAIT"
