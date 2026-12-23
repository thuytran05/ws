"""Passenger lock and gesture management module for person_tracking Phase 4 & Phase 6.

Implements ADR-01 (Single Lock Authority):
- Ingests /tracking/observation frames.
- Analyzes 17 body keypoints for one-hand raise gesture.
- Requires gesture hold duration >= gesture_hold_time_sec (default 1.5s).
- Rejects missing, zero (0/0), duplicate, backwards, or gapped timestamps (>0.25s).
- Disambiguates multiple candidates strictly using valid torso depth (no bbox-area fallback).
- Transitions FSM through states:
    IDLE -> LOCKED_WAIT_DESTINATION -> NAVIGATING -> WAITING_FOR_PASSENGER -> ABORTING / ARRIVED / FAULT.
- Decouples raw camera frame arrival time from locked passenger observation time.
- Enforces safety thresholds: grace 0.25s, WAIT/stop 0.40s, ABORT 1.20s.
- Latching stop in ABORTING: cannot be resumed by new detections or matching IDs.
- Terminal result confirmation from Voice required before resetting to IDLE.
"""

from dataclasses import dataclass
from enum import Enum
import math
import time
from typing import Dict, List, Optional, Tuple
import uuid


class TrackingState(str, Enum):
    IDLE = "IDLE"
    LOCKED_WAIT_DESTINATION = "LOCKED_WAIT_DESTINATION"
    NAVIGATING = "NAVIGATING"
    PAUSED = "PAUSED"
    WAITING_FOR_PASSENGER = "WAITING_FOR_PASSENGER"
    ABORTING = "ABORTING"
    ARRIVED = "ARRIVED"
    FAULT = "FAULT"


@dataclass
class GestureTrackState:
    last_stamp_total: float  # stamp_sec + stamp_nanosec * 1e-9
    accumulated_hold_sec: float = 0.0


@dataclass
class SessionStateSnapshot:
    schema_version: str
    stamp_sec: int
    stamp_nanosec: int
    last_observation_stamp: Dict[str, int]
    obs_fresh: bool
    sequence_num: int
    session_id: str
    state: str
    locked: bool
    person_track_id: Optional[int]
    person_distance_m: Optional[float]
    depth_proven: bool
    confidence: float
    reason_code: str
    source_session_id: str = ""
    mission_id: Optional[str] = None
    goal_attempt_id: Optional[str] = None
    nav2_uuid: Optional[str] = None
    final_xy_reached: bool = False
    position_valid: bool = True
    user_paused: bool = False
    pause_confirmed: bool = False
    auto_stop_active: bool = False
    auto_stop_reason: str = ""
    near_edge: bool = False
    camera_ready: bool = True


class PassengerLockManager:
    """Core logic for hand raise detection, passenger selection, and session FSM lifecycle."""

    def __init__(
        self,
        gesture_hold_time_sec: float = 1.5,
        min_keypoint_conf: float = 0.35,
        max_ambiguity_ratio: float = 0.20,
        grace_period_sec: float = 0.25,
        visibility_stop_sec: float = 0.40,
        visibility_abort_sec: float = 1.20,
    ):
        self.gesture_hold_time_sec = gesture_hold_time_sec
        self.min_keypoint_conf = min_keypoint_conf
        self.max_ambiguity_ratio = max_ambiguity_ratio
        self.grace_period_sec = grace_period_sec
        self.visibility_stop_sec = visibility_stop_sec
        self.visibility_abort_sec = visibility_abort_sec

        # FSM State
        self.state = TrackingState.IDLE
        self.locked = False
        self.session_id: str = ""
        self.locked_track_id: Optional[int] = None
        self.locked_source_session_id: str = ""
        self.locked_distance_m: Optional[float] = None
        self.locked_depth_proven: bool = False
        self.locked_position_valid: bool = False
        self.locked_confidence: float = 0.0
        self.reason_code: str = "NO_LOCK"
        self.sequence_num: int = 0
        self.unconfirmed_terminal: bool = False
        self.camera_ready: bool = True
        self.camera_readiness_reason: str = ""

        # Gesture tracking: (source_session_id, track_id) -> GestureTrackState
        self.gesture_state: Dict[Tuple[str, int], GestureTrackState] = {}
        self.gesture_raise_start: Dict[int, float] = {}

        # Timing decoupled:
        # 1) last_observation_mono_time: when ANY valid observation stream frame arrived
        self.last_observation_stamp: Dict[str, int] = {"sec": 0, "nanosec": 0}
        self.last_observation_mono_time: float = 0.0

        # 2) last_locked_passenger_seen_mono_time: when the LOCKED passenger was specifically seen
        self.last_locked_passenger_stamp: Dict[str, int] = {"sec": 0, "nanosec": 0}
        self.last_locked_passenger_seen_mono_time: float = 0.0
        self.last_valid_control_obs_mono_time: float = 0.0
        self.last_locked_passenger_near_edge: bool = False

        # Source session tracking for isolating replay/switch
        self.current_source_session_id: str = ""
        self.past_source_session_ids: set = set()

        # Voice goal binding
        self.bound_mission_id: Optional[str] = None
        self.bound_goal_attempt_id: Optional[str] = None
        self.bound_nav2_uuid: Optional[str] = None
        self.final_xy_reached: bool = False
        self.user_paused: bool = False
        self.pause_confirmed: bool = False
        self.paused_goal_attempt_ids: set = set()

    def reset_session(self, reason: str = "SESSION_RESET"):
        """Reset lock and return to IDLE state."""
        self.state = TrackingState.IDLE
        self.locked = False
        self.session_id = ""
        self.locked_track_id = None
        self.locked_source_session_id = ""
        self.locked_distance_m = None
        self.locked_depth_proven = False
        self.locked_position_valid = False
        self.locked_confidence = 0.0
        self.reason_code = reason
        self.last_locked_passenger_seen_mono_time = 0.0
        self.last_valid_control_obs_mono_time = 0.0
        self.last_locked_passenger_stamp = {"sec": 0, "nanosec": 0}
        self.last_locked_passenger_near_edge = False
        self.bound_mission_id = None
        self.bound_goal_attempt_id = None
        self.bound_nav2_uuid = None
        self.final_xy_reached = False
        self.user_paused = False
        self.pause_confirmed = False
        self.paused_goal_attempt_ids.clear()
        self.camera_ready = True
        self.camera_readiness_reason = ""
        self.gesture_state.clear()
        self.gesture_raise_start.clear()

    @staticmethod
    def _has_valid_distance(cand: dict) -> bool:
        """Return True iff candidate explicitly proves valid, finite positive torso depth."""
        if cand.get("depth_valid") is not True:
            return False
        depth = cand.get("torso_depth_m")
        return (
            depth is not None
            and not isinstance(depth, bool)
            and isinstance(depth, (int, float))
            and math.isfinite(depth)
            and float(depth) > 0.0
        )

    @staticmethod
    def _has_valid_position(cand: dict) -> bool:
        """Return True iff candidate explicitly proves valid lateral offset in [-1.0, 1.0]."""
        if cand.get("position_valid") is not True:
            return False
        off = cand.get("center_offset_x_norm")
        return (
            off is not None
            and not isinstance(off, bool)
            and isinstance(off, (int, float))
            and math.isfinite(off)
            and -1.0 <= float(off) <= 1.0
        )

    def is_hand_raised(self, keypoints: List[List[float]]) -> bool:
        """Check if left or right wrist is vertically higher than corresponding shoulder."""
        if not keypoints or len(keypoints) < 11:
            return False

        # Left side: shoulder=5, wrist=9
        ls = keypoints[5]
        lw = keypoints[9]
        left_raised = (
            len(ls) >= 3 and len(lw) >= 3 and
            ls[2] >= self.min_keypoint_conf and lw[2] >= self.min_keypoint_conf and
            lw[1] < ls[1]  # In pixel coordinates, lower y is vertically higher
        )

        # Right side: shoulder=6, wrist=10
        rs = keypoints[6]
        rw = keypoints[10]
        right_raised = (
            len(rs) >= 3 and len(rw) >= 3 and
            rs[2] >= self.min_keypoint_conf and rw[2] >= self.min_keypoint_conf and
            rw[1] < rs[1]
        )

        return left_raised or right_raised

    def is_observation_fresh(self, current_time_sec: float) -> bool:
        """Check if camera is ready and observation stream + locked passenger visibility are fresh (<= 0.40s)."""
        if not self.camera_ready:
            return False
        if self.last_observation_mono_time <= 0.0:
            return False
        stream_age = current_time_sec - self.last_observation_mono_time
        if stream_age > self.visibility_stop_sec:
            return False
        if self.locked:
            if self.last_locked_passenger_seen_mono_time <= 0.0:
                return False
            passenger_age = current_time_sec - self.last_locked_passenger_seen_mono_time
            if passenger_age > self.visibility_stop_sec:
                return False
        return True

    def is_control_observation_fresh(self, current_time_sec: float) -> bool:
        """Return True iff locked passenger has fresh, valid lateral position and torso depth."""
        if not self.is_observation_fresh(current_time_sec):
            return False
        if not self.locked:
            return False
        if not self.locked_position_valid or not self.locked_depth_proven or self.locked_distance_m is None:
            return False
        if self.last_valid_control_obs_mono_time <= 0.0:
            return False
        return (current_time_sec - self.last_valid_control_obs_mono_time) <= self.visibility_stop_sec

    def _update_watchdog(self, current_time_sec: float):
        """Evaluate timeouts for visibility AND valid control data according to project thresholds."""
        if not self.locked:
            return

        # Check raw stream staleness FIRST (camera freeze or detector killed ALWAYS applies,
        # even during final_xy_reached!)
        if self.last_observation_mono_time > 0.0:
            stream_age = current_time_sec - self.last_observation_mono_time
            if stream_age >= self.visibility_abort_sec and self.state in (TrackingState.NAVIGATING, TrackingState.WAITING_FOR_PASSENGER):
                self.state = TrackingState.ABORTING
                self.reason_code = "OBSERVATION_STALE_ABORT"
                return
            elif stream_age >= self.visibility_stop_sec and self.state == TrackingState.NAVIGATING:
                self.state = TrackingState.WAITING_FOR_PASSENGER
                self.reason_code = "OBSERVATION_STALE_WAIT"
                return

        if self.state == TrackingState.NAVIGATING and self.final_xy_reached and self.camera_ready:
            self.reason_code = "FINAL_YAW_ALIGN_EXEMPT"
            return

        # Distinguish raw RGB track visibility from valid control data (position + depth)
        if self.last_locked_passenger_seen_mono_time > 0.0:
            unseen_sec = current_time_sec - self.last_locked_passenger_seen_mono_time
        else:
            unseen_sec = 999.0

        if self.last_valid_control_obs_mono_time > 0.0:
            control_invalid_sec = current_time_sec - self.last_valid_control_obs_mono_time
        else:
            control_invalid_sec = 999.0

        if self.state == TrackingState.NAVIGATING:
            if unseen_sec >= self.visibility_abort_sec:
                self.state = TrackingState.ABORTING
                self.reason_code = "VISIBILITY_TIMEOUT_ABORT"
            elif control_invalid_sec >= self.visibility_abort_sec:
                self.state = TrackingState.ABORTING
                self.reason_code = "CONTROL_DATA_TIMEOUT_ABORT"
            elif unseen_sec >= self.visibility_stop_sec:
                self.state = TrackingState.WAITING_FOR_PASSENGER
                self.reason_code = "VISIBILITY_TIMEOUT_STOP"
            elif control_invalid_sec >= self.visibility_stop_sec:
                self.state = TrackingState.WAITING_FOR_PASSENGER
                self.reason_code = (
                    "LOCKED_POSITION_INVALID_WAIT"
                    if not self.locked_position_valid
                    else "LOCKED_DEPTH_INVALID_WAIT"
                )
            elif unseen_sec >= self.grace_period_sec:
                self.reason_code = "LOCKED_TARGET_TEMPORARILY_UNSEEN"
            elif unseen_sec > 0.05:
                self.reason_code = "LOCKED_TARGET_GRACE_PERIOD"

        elif self.state == TrackingState.WAITING_FOR_PASSENGER:
            if unseen_sec >= self.visibility_abort_sec:
                self.state = TrackingState.ABORTING
                self.reason_code = "VISIBILITY_TIMEOUT_ABORT"
            elif control_invalid_sec >= self.visibility_abort_sec:
                self.state = TrackingState.ABORTING
                self.reason_code = "CONTROL_DATA_TIMEOUT_ABORT"
            elif unseen_sec >= self.visibility_stop_sec:
                self.reason_code = "VISIBILITY_TIMEOUT_STOP"
            elif not self.locked_position_valid:
                self.reason_code = "LOCKED_POSITION_INVALID_WAIT"
            elif not self.locked_depth_proven:
                self.reason_code = "LOCKED_DEPTH_INVALID_WAIT"
            else:
                self.reason_code = "VISIBILITY_TIMEOUT_STOP"

        elif self.state == TrackingState.PAUSED:
            # Active user pause (pending stop or confirmed): NEVER auto-transition to NAVIGATING
            # and NEVER override user_paused/pause_confirmed. Keep monitoring sensor/passenger conditions.
            prefix = "USER_PAUSED" if self.pause_confirmed else "USER_PAUSED_PENDING_STOP"
            if not self.camera_ready:
                self.reason_code = self.camera_readiness_reason or "CAMERA_NOT_READY"
            elif self.last_observation_mono_time > 0.0 and (current_time_sec - self.last_observation_mono_time) >= self.visibility_stop_sec:
                self.reason_code = f"{prefix}_OBSERVATION_STALE"
            elif unseen_sec >= self.visibility_stop_sec:
                self.reason_code = f"{prefix}_PASSENGER_UNSEEN"
            elif not self.locked_position_valid:
                self.reason_code = f"{prefix}_POSITION_INVALID"
            elif not self.locked_depth_proven:
                self.reason_code = f"{prefix}_DEPTH_INVALID"
            else:
                self.reason_code = prefix

        elif self.state == TrackingState.LOCKED_WAIT_DESTINATION:
            if not self.camera_ready:
                self.reason_code = self.camera_readiness_reason or "CAMERA_NOT_READY"
            elif unseen_sec >= self.visibility_stop_sec:
                self.reason_code = "PASSENGER_TEMPORARILY_UNSEEN"
            elif not self.locked_position_valid:
                self.reason_code = "LOCKED_POSITION_INVALID"
            elif not self.locked_depth_proven:
                self.reason_code = "LOCKED_DEPTH_INVALID"

    def process_observation(self, obs_payload: dict, current_time_sec: Optional[float] = None) -> SessionStateSnapshot:
        """Process an incoming /tracking/observation payload and update session state."""
        if current_time_sec is None:
            current_time_sec = time.monotonic()

        self.sequence_num += 1

        # Invariant: If unconfirmed terminal, block all new sessions and observations!
        if self.unconfirmed_terminal:
            self.reason_code = "UNCONFIRMED_TERMINAL_BLOCK"
            stamp_dict = obs_payload.get("stamp", {})
            s_sec = stamp_dict.get("sec", 0) if isinstance(stamp_dict, dict) else 0
            s_nsec = stamp_dict.get("nanosec", 0) if isinstance(stamp_dict, dict) else 0
            return self._make_snapshot(s_sec, s_nsec, current_time_sec)
        stamp_sec = obs_payload.get("stamp", {}).get("sec", 0)
        stamp_nanosec = obs_payload.get("stamp", {}).get("nanosec", 0)
        source_session_id = obs_payload.get("source_session_id", "")
        candidates = obs_payload.get("candidates", [])

        stamp_dict = obs_payload.get("stamp")
        has_valid_stamp = (
            isinstance(stamp_dict, dict) and
            isinstance(stamp_dict.get("sec"), int) and
            isinstance(stamp_dict.get("nanosec"), int) and
            not isinstance(stamp_dict.get("sec"), bool) and
            not isinstance(stamp_dict.get("nanosec"), bool) and
            stamp_dict["sec"] >= 0 and
            0 <= stamp_dict["nanosec"] < 1_000_000_000
        )
        if has_valid_stamp:
            stamp_sec = stamp_dict["sec"]
            stamp_nanosec = stamp_dict["nanosec"]
            t_obs = stamp_sec + stamp_nanosec * 1e-9
            is_zero_stamp = (stamp_sec == 0 and stamp_nanosec == 0)
        else:
            stamp_sec = 0
            stamp_nanosec = 0
            t_obs = -1.0  # Invalid stamp marker
            is_zero_stamp = True

        # Handle source session tracking:
        if source_session_id != self.current_source_session_id:
            if source_session_id in self.past_source_session_ids:
                # Late frame from old source session: drop completely
                return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)
            else:
                if self.current_source_session_id:
                    self.past_source_session_ids.add(self.current_source_session_id)
                self.current_source_session_id = source_session_id
                # Reset sequence baseline with sentinel so frame 1 (even at 0/epoch) is not dropped as old
                self.last_observation_stamp = {"sec": -1, "nanosec": -1}

        # Check old or duplicate observation
        last_t = self.last_observation_stamp["sec"] + self.last_observation_stamp["nanosec"] * 1e-9
        is_old_frame = (has_valid_stamp and last_t >= 0.0 and t_obs <= last_t)

        # Invariant A.2: Stamp 0/0, missing, or backwards stamp CANNOT extend observation freshness
        prev_obs_mono = self.last_observation_mono_time
        if has_valid_stamp and not is_old_frame and not is_zero_stamp:
            self.last_observation_stamp = {"sec": stamp_sec, "nanosec": stamp_nanosec}
            self.last_observation_mono_time = current_time_sec

        # -------------------------------------------------------------
        # 1. ALREADY LOCKED
        # -------------------------------------------------------------
        if self.locked:
            # Latched stop in ABORTING: cannot be unlatched or reset by new frames, matching ID, or source switch!
            if self.state == TrackingState.ABORTING:
                return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

            # Source session switch or reset during active lock
            if self.locked_source_session_id and source_session_id != self.locked_source_session_id:
                if self.state in (TrackingState.NAVIGATING, TrackingState.WAITING_FOR_PASSENGER):
                    self.state = TrackingState.ABORTING
                    self.reason_code = "SOURCE_RESET_DISCONNECT"
                    return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)
                else:
                    self.reset_session(reason="SOURCE_RESET_DISCONNECT")
                    return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

            # Invariant A.1a: Stream-stall abort deadline applies during final_xy_reached
            if self.state in (TrackingState.NAVIGATING, TrackingState.WAITING_FOR_PASSENGER) and self.final_xy_reached and prev_obs_mono > 0.0:
                if (current_time_sec - prev_obs_mono) >= self.visibility_abort_sec:
                    self.state = TrackingState.ABORTING
                    self.reason_code = "OBSERVATION_STALE_ABORT"
                    return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

            # Invariant A.1b: Check both RGB visibility AND control-data deadlines BEFORE accepting returning frame
            if not (self.state == TrackingState.NAVIGATING and self.final_xy_reached) and self.state in (TrackingState.NAVIGATING, TrackingState.WAITING_FOR_PASSENGER):
                time_since_last_seen = current_time_sec - self.last_locked_passenger_seen_mono_time if self.last_locked_passenger_seen_mono_time > 0.0 else 999.0
                if time_since_last_seen >= self.visibility_abort_sec:
                    self.state = TrackingState.ABORTING
                    self.reason_code = "VISIBILITY_TIMEOUT_ABORT"
                    return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)
                time_since_valid_ctrl = current_time_sec - self.last_valid_control_obs_mono_time if self.last_valid_control_obs_mono_time > 0.0 else 999.0
                if time_since_valid_ctrl >= self.visibility_abort_sec:
                    self.state = TrackingState.ABORTING
                    self.reason_code = "CONTROL_DATA_TIMEOUT_ABORT"
                    return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

            # Camera readiness failure on fresh in-order frame immediately invalidates locked control state
            camera_ready_flag = obs_payload.get("camera_ready", True) is not False
            if has_valid_stamp and not is_old_frame and not is_zero_stamp and not camera_ready_flag:
                self.camera_ready = False
                self.camera_readiness_reason = str(obs_payload.get("camera_readiness_reason") or "CAMERA_NOT_READY")
                self.locked_position_valid = False
                self.locked_depth_proven = False
                self.locked_distance_m = None
                self.reason_code = self.camera_readiness_reason
                self._update_watchdog(current_time_sec)
                return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

            # Search for locked candidate in valid, fresh frame (and camera ready)
            matched_cand = None
            if has_valid_stamp and not is_old_frame and camera_ready_flag:
                for cand in candidates:
                    if cand.get("track_id") == self.locked_track_id:
                        if not cand.get("is_ambiguous", False) and cand.get("is_confirmed", True):
                            matched_cand = cand
                        break

            if matched_cand is not None and not is_zero_stamp:
                # Track ID seen on RGB (raw visibility)
                self.last_locked_passenger_seen_mono_time = current_time_sec
                self.last_locked_passenger_stamp = {"sec": stamp_sec, "nanosec": stamp_nanosec}
                self.locked_confidence = matched_cand.get("confidence", 0.0)
                self.last_locked_passenger_near_edge = bool(matched_cand.get("near_edge", False))

                has_valid_dist = self._has_valid_distance(matched_cand)
                if has_valid_dist:
                    self.locked_distance_m = float(matched_cand.get("torso_depth_m"))
                    self.locked_depth_proven = True
                else:
                    self.locked_distance_m = None
                    self.locked_depth_proven = False

                has_valid_pos = self._has_valid_position(matched_cand)
                self.locked_position_valid = has_valid_pos
                control_obs_valid = has_valid_dist and has_valid_pos

                if control_obs_valid:
                    # Only clear camera_ready=False block once a fresh valid observation confirms recovery
                    self.camera_ready = True
                    self.camera_readiness_reason = ""
                    self.last_valid_control_obs_mono_time = current_time_sec
                    if self.state == TrackingState.WAITING_FOR_PASSENGER and not self.user_paused:
                        # Only auto-resume to NAVIGATING from automatic stop when NOT actively user-paused
                        self.state = TrackingState.NAVIGATING
                        self.reason_code = "PASSENGER_RETURNED_RESUMED"
                    elif self.state == TrackingState.PAUSED:
                        # Active user pause: stay strictly PAUSED even when passenger returns/recovers
                        self.reason_code = "USER_PAUSED" if self.pause_confirmed else "USER_PAUSED_PENDING_STOP"
                    elif self.state in (TrackingState.NAVIGATING, TrackingState.LOCKED_WAIT_DESTINATION):
                        self.reason_code = "LOCKED_TRACKING_ACTIVE"
                else:
                    # Track ID still present, but control data is invalid: do NOT extend valid control time
                    # and do NOT resume WAITING_FOR_PASSENGER -> NAVIGATING!
                    if not (self.state == TrackingState.NAVIGATING and self.final_xy_reached):
                        if not has_valid_pos:
                            self.reason_code = "LOCKED_POSITION_INVALID"
                        else:
                            self.reason_code = "LOCKED_DEPTH_INVALID"
            else:
                if not (self.state == TrackingState.NAVIGATING and self.final_xy_reached and self.camera_ready):
                    # Candidate not seen, ambiguous, or old frame:
                    # Distinguish confirmed OUT_OF_FOV from suspected edge loss
                    lost_ids = obs_payload.get("lost_track_ids", [])
                    if self.last_locked_passenger_near_edge:
                        if self.locked_track_id in lost_ids:
                            # Confirmed OUT_OF_FOV: was near edge and explicitly in lost_track_ids in next frame
                            if self.state in (TrackingState.NAVIGATING, TrackingState.WAITING_FOR_PASSENGER):
                                self.state = TrackingState.ABORTING
                                self.reason_code = "OUT_OF_FOV"
                                return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)
                        else:
                            # Missing or ambiguous near edge but not yet in lost_track_ids:
                            # Suspected loss at edge -> early stop / wait
                            if self.state == TrackingState.NAVIGATING:
                                self.state = TrackingState.WAITING_FOR_PASSENGER
                                self.reason_code = "EDGE_OCCLUSION_SUSPECTED"

            self._update_watchdog(current_time_sec)
            return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

        # -------------------------------------------------------------
        # 2. NOT LOCKED (Evaluating Gesture for Lock)
        # -------------------------------------------------------------
        # If unconfirmed terminal from previous mission: block new locks!
        if self.unconfirmed_terminal:
            self.reason_code = "UNCONFIRMED_TERMINAL_BLOCK"
            return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

        # Invariant: Observation stamp MUST be valid (has_valid_stamp == True).
        # Multiple frames repeating stamp 0/0 or missing stamps CANNOT accumulate time!
        if not has_valid_stamp:
            self.reason_code = "INVALID_STAMP_NO_ACCUMULATION"
            return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

        if obs_payload.get("camera_ready", True) is False:
            self.camera_ready = False
            self.camera_readiness_reason = str(obs_payload.get("camera_readiness_reason") or "CAMERA_NOT_READY")
            self.reason_code = self.camera_readiness_reason
            return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)
        self.camera_ready = True
        self.camera_readiness_reason = ""

        active_keys = set()
        eligible_candidates = []
        ambiguous_eligible_seen = False

        for cand in candidates:
            track_id = cand.get("track_id")
            if track_id is None or not cand.get("is_confirmed", False):
                continue

            cand_key = (source_session_id, track_id)
            active_keys.add(cand_key)
            kps = cand.get("keypoints", [])
            hand_up = self.is_hand_raised(kps)

            if hand_up:
                if cand_key not in self.gesture_state:
                    self.gesture_state[cand_key] = GestureTrackState(
                        last_stamp_total=t_obs,
                        accumulated_hold_sec=0.0,
                    )
                    self.gesture_raise_start[track_id] = t_obs
                else:
                    g_state = self.gesture_state[cand_key]
                    delta_t = t_obs - g_state.last_stamp_total

                    if delta_t <= 0.0:
                        # Duplicate or backwards stamp: do NOT accumulate hold time
                        pass
                    elif delta_t > 0.25:
                        # Gap exceeded max interval (0.25s): reset gesture timer for this track!
                        self.gesture_state[cand_key] = GestureTrackState(
                            last_stamp_total=t_obs,
                            accumulated_hold_sec=0.0,
                        )
                        self.gesture_raise_start[track_id] = t_obs
                    else:
                        g_state.accumulated_hold_sec += delta_t
                        g_state.last_stamp_total = t_obs

                g_state = self.gesture_state[cand_key]
                if g_state.accumulated_hold_sec >= self.gesture_hold_time_sec:
                    if not cand.get("is_ambiguous", False):
                        eligible_candidates.append((cand, g_state.accumulated_hold_sec))
                    else:
                        ambiguous_eligible_seen = True
            else:
                # Lowered hand resets the hold timer
                self.gesture_state.pop(cand_key, None)
                self.gesture_raise_start.pop(track_id, None)

        # Clean up gesture timers for track IDs / sessions no longer active
        for k in list(self.gesture_state.keys()):
            if k not in active_keys:
                self.gesture_state.pop(k, None)
                self.gesture_raise_start.pop(k[1], None)

        # Disambiguate and select passenger (valid depth & position required; NO bbox area fallback)
        if len(eligible_candidates) == 1:
            best_cand, _ = eligible_candidates[0]
            if self._has_valid_distance(best_cand) and self._has_valid_position(best_cand):
                self._lock_candidate(
                    best_cand,
                    source_session_id,
                    current_time_sec,
                    stamp_sec,
                    stamp_nanosec,
                    reason="HAND_RAISE_HELD_SINGLE",
                )
            elif not self._has_valid_distance(best_cand):
                self.reason_code = "LOCK_WAIT_VALID_DEPTH"
            else:
                self.reason_code = "LOCK_WAIT_VALID_POSITION"
        elif len(eligible_candidates) > 1:
            best_cand = self._select_nearest_candidate(eligible_candidates)
            if best_cand is not None:
                self._lock_candidate(
                    best_cand,
                    source_session_id,
                    current_time_sec,
                    stamp_sec,
                    stamp_nanosec,
                    reason="HAND_RAISE_HELD_NEAREST",
                )
            else:
                self.reason_code = "AMBIGUOUS_GESTURE"
        elif ambiguous_eligible_seen:
            self.reason_code = "AMBIGUOUS_CANDIDATE"

        return self._make_snapshot(stamp_sec, stamp_nanosec, current_time_sec)

    def _select_nearest_candidate(self, eligible_candidates: List[Tuple[dict, float]]) -> Optional[dict]:
        """Disambiguate multiple eligible candidates strictly using valid torso depth.

        Bounding-box area fallback is intentionally removed: if any eligible candidate
        lacks valid torso depth or valid lateral position, return None and keep waiting.
        """
        if not eligible_candidates:
            return None
        all_valid = all(
            self._has_valid_distance(c[0]) and self._has_valid_position(c[0])
            for c in eligible_candidates
        )
        if not all_valid:
            return None

        sorted_by_depth = sorted(eligible_candidates, key=lambda c: float(c[0]["torso_depth_m"]))
        return sorted_by_depth[0][0]

    def _lock_candidate(
        self,
        cand: dict,
        source_session_id: str,
        current_time_sec: float,
        stamp_sec: int,
        stamp_nanosec: int,
        reason: str,
    ):
        """Lock on the qualified candidate and transition FSM to LOCKED_WAIT_DESTINATION."""
        self.state = TrackingState.LOCKED_WAIT_DESTINATION
        self.locked = True
        self.session_id = str(uuid.uuid4())
        self.locked_track_id = cand.get("track_id")
        self.locked_source_session_id = source_session_id
        self.locked_confidence = cand.get("confidence", 0.0)
        self.last_locked_passenger_seen_mono_time = current_time_sec
        self.last_locked_passenger_stamp = {"sec": stamp_sec, "nanosec": stamp_nanosec}
        self.last_locked_passenger_near_edge = bool(cand.get("near_edge", False))

        if self._has_valid_distance(cand):
            self.locked_distance_m = float(cand.get("torso_depth_m"))
            self.locked_depth_proven = True
        else:
            self.locked_distance_m = None
            self.locked_depth_proven = False
        self.locked_position_valid = self._has_valid_position(cand)
        if self.locked_depth_proven and self.locked_position_valid:
            self.last_valid_control_obs_mono_time = current_time_sec

        self.reason_code = reason

    def on_destination_accepted(
        self,
        session_id: str,
        mission_id: Optional[str] = None,
        goal_attempt_id: Optional[str] = None,
        nav2_uuid: Optional[str] = None,
        current_time_sec: Optional[float] = None,
    ) -> Tuple[bool, str]:
        """Handle event: Voice accepts destination for the current session with strict goal binding."""
        if current_time_sec is None:
            current_time_sec = time.monotonic()

        if self.state not in (TrackingState.LOCKED_WAIT_DESTINATION, TrackingState.PAUSED):
            return False, f"INVALID_STATE_{self.state.value}"
        if not self.session_id or self.session_id != session_id:
            return False, "SESSION_ID_MISMATCH"
        if not mission_id or not goal_attempt_id:
            return False, "MISSING_GOAL_IDENTIFIERS"
        if goal_attempt_id in self.paused_goal_attempt_ids:
            return False, "STALE_PAUSED_GOAL_ATTEMPT_REJECTED"
        if self.state == TrackingState.PAUSED and self.pause_confirmed is not True:
            return False, "PAUSE_NOT_CONFIRMED"
        if self.state == TrackingState.PAUSED and self.bound_mission_id and mission_id != self.bound_mission_id:
            return False, "MISMATCHED_MISSION_ID"
        if self.unconfirmed_terminal:
            return False, "UNCONFIRMED_TERMINAL_BLOCK"
        if not self.camera_ready:
            return False, self.camera_readiness_reason or "CAMERA_NOT_READY"
        if not self.locked_position_valid:
            return False, "LOCKED_POSITION_INVALID"
        if not self.locked_depth_proven or self.locked_distance_m is None:
            return False, "LOCKED_DEPTH_INVALID"
        if not self.is_control_observation_fresh(current_time_sec):
            return False, "OBSERVATION_NOT_FRESH"

        was_paused = (self.state == TrackingState.PAUSED)
        self.user_paused = False
        self.pause_confirmed = False
        self.bound_mission_id = mission_id
        self.bound_goal_attempt_id = goal_attempt_id
        self.bound_nav2_uuid = nav2_uuid
        self.final_xy_reached = False
        self.state = TrackingState.NAVIGATING
        self.reason_code = "USER_RESUMED_NAVIGATING" if was_paused else "DESTINATION_ACCEPTED_START"
        return True, "OK"

    def on_voice_nav_status(self, status_payload: dict, current_time_sec: Optional[float] = None) -> Tuple[bool, str]:
        """Handle status updates from /voice/nav_status with strict terminal verification."""
        if current_time_sec is None:
            current_time_sec = time.monotonic()

        session_id = status_payload.get("session_id", "")
        if not session_id or session_id != self.session_id:
            # Stale or mismatched session status: completely ignore!
            return False, "IGNORED_STALE_SESSION"

        is_terminal = bool(status_payload.get("is_terminal", False))
        status = str(status_payload.get("status", "")).upper()
        nav_event = str(status_payload.get("nav_event", "")).upper()

        if is_terminal:
            if status == "UNKNOWN":
                return False, "TERMINAL_STATUS_UNKNOWN_REJECTED"

            # Check goal identifiers if bound
            m_id = status_payload.get("mission_id")
            g_id = status_payload.get("goal_attempt_id")
            if self.bound_mission_id and m_id and m_id != self.bound_mission_id:
                return False, "MISMATCHED_MISSION_ID"
            if self.bound_goal_attempt_id and g_id and g_id != self.bound_goal_attempt_id:
                return False, "MISMATCHED_GOAL_ATTEMPT_ID"
            uuid_val = status_payload.get("nav2_uuid")
            if self.bound_nav2_uuid and uuid_val and uuid_val != self.bound_nav2_uuid:
                return False, "MISMATCHED_NAV2_UUID"
            if self.bound_goal_attempt_id and not g_id:
                return False, "MISSING_GOAL_ATTEMPT_ID"

            if status == "SUCCEEDED":
                self.state = TrackingState.ARRIVED
                self.reason_code = "GOAL_SUCCEEDED"
                self.unconfirmed_terminal = False
                self.reset_session(reason="GOAL_SUCCEEDED_CLEANUP")
                return True, "TERMINAL_SUCCEEDED"
            elif status in ("CANCELED", "ABORTED"):
                self.unconfirmed_terminal = False
                self.reset_session(reason=f"GOAL_{status}_CLEANUP")
                return True, f"TERMINAL_{status}"
            else:
                return False, f"TERMINAL_INVALID_STATUS_{status}"

        if not is_terminal and (nav_event in ("ESCORT_PAUSED", "ESCORT_PAUSING") or status == "PAUSED"):
            if self.state in (TrackingState.ABORTING, TrackingState.FAULT, TrackingState.IDLE):
                return False, f"PAUSE_REJECTED_IN_{self.state.value}"
            m_id = status_payload.get("mission_id")
            if self.bound_mission_id and m_id and m_id != self.bound_mission_id:
                return False, "MISMATCHED_MISSION_ID"
            g_id = status_payload.get("goal_attempt_id")
            if self.bound_goal_attempt_id and g_id and g_id != self.bound_goal_attempt_id:
                return False, "MISMATCHED_GOAL_ATTEMPT_ID"

            # Fail-closed validation of pause_confirmed:
            # Missing, null (None), or non-bool values ("true", "false", 1, ...) MUST NEVER be
            # treated as confirmed pause. Legacy publishers omitting pause_confirmed cannot prove
            # old Nav2 goal termination, so they still engage immediate PAUSED stop (pause_confirmed=False)
            # while blocking resume until explicit boolean pause_confirmed=True or terminal arrives.
            has_pc = "pause_confirmed" in status_payload
            raw_pc = status_payload.get("pause_confirmed") if has_pc else None
            pc_is_valid_bool = has_pc and isinstance(raw_pc, bool)
            if not pc_is_valid_bool:
                if self.state == TrackingState.PAUSED and self.pause_confirmed is True:
                    return False, "INVALID_PAUSE_CONFIRMED_FIELD"
                if self.bound_goal_attempt_id:
                    self.paused_goal_attempt_ids.add(self.bound_goal_attempt_id)
                if g_id:
                    self.paused_goal_attempt_ids.add(g_id)
                self.user_paused = True
                self.pause_confirmed = False
                self.state = TrackingState.PAUSED
                self.final_xy_reached = False
                if m_id and not self.bound_mission_id:
                    self.bound_mission_id = m_id
                invalid_reason = "USER_PAUSED_MISSING_CONFIRMATION" if not has_pc else "USER_PAUSED_INVALID_CONFIRMATION"
                self.reason_code = invalid_reason
                return True, invalid_reason

            confirmed = (raw_pc is True)
            if confirmed and self.bound_goal_attempt_id and not g_id:
                return False, "MISSING_GOAL_ATTEMPT_ID"

            # Ignore late/replayed unconfirmed pause event for an attempt already confirmed paused
            if (
                not confirmed
                and self.state == TrackingState.PAUSED
                and self.pause_confirmed is True
                and g_id
                and g_id in self.paused_goal_attempt_ids
            ):
                return False, "IGNORED_STALE_UNCONFIRMED_PAUSE"

            if self.bound_goal_attempt_id:
                self.paused_goal_attempt_ids.add(self.bound_goal_attempt_id)
            if g_id:
                self.paused_goal_attempt_ids.add(g_id)
            self.user_paused = True
            self.pause_confirmed = confirmed
            self.state = TrackingState.PAUSED
            self.final_xy_reached = False
            if m_id and not self.bound_mission_id:
                self.bound_mission_id = m_id
            if confirmed:
                self.bound_goal_attempt_id = None
                self.bound_nav2_uuid = None
                self.reason_code = "USER_PAUSED"
                return True, "USER_PAUSED"
            self.reason_code = "USER_PAUSED_PENDING_STOP"
            return True, "USER_PAUSED_PENDING_STOP"

        if not is_terminal and bool(status_payload.get("final_xy_reached", False)):
            m_id = status_payload.get("mission_id")
            g_id = status_payload.get("goal_attempt_id")
            if (
                self.state == TrackingState.NAVIGATING
                and self.locked
                and self.is_control_observation_fresh(current_time_sec)
                and (not self.bound_mission_id or m_id == self.bound_mission_id)
                and (not self.bound_goal_attempt_id or g_id == self.bound_goal_attempt_id)
            ):
                self.final_xy_reached = True
                self.reason_code = "FINAL_YAW_ALIGN_EXEMPT"
                return True, "FINAL_XY_REACHED_EXEMPT"
            return False, "FINAL_XY_EXEMPT_REJECTED_INVALID_SESSION"
        return True, f"STATUS_UPDATE_{nav_event or status}"

    def _compute_auto_stop_status(self, current_time_sec: float) -> Tuple[bool, str]:
        """Determine whether any automatic safety stop condition is currently active."""
        if not self.locked:
            return False, ""
        if not self.camera_ready:
            return True, self.camera_readiness_reason or "CAMERA_NOT_READY"
        if self.last_observation_mono_time > 0.0 and (current_time_sec - self.last_observation_mono_time) >= self.visibility_stop_sec:
            return True, "OBSERVATION_STALE"
        if self.last_locked_passenger_seen_mono_time <= 0.0 or (current_time_sec - self.last_locked_passenger_seen_mono_time) >= self.visibility_stop_sec:
            return True, "PASSENGER_UNSEEN"
        if not self.locked_position_valid:
            return True, "LOCKED_POSITION_INVALID"
        if not self.locked_depth_proven or self.locked_distance_m is None:
            return True, "LOCKED_DEPTH_INVALID"
        if self.state == TrackingState.WAITING_FOR_PASSENGER:
            return True, self.reason_code or "WAITING_FOR_PASSENGER"
        return False, ""

    def _make_snapshot(
        self,
        stamp_sec: int,
        stamp_nanosec: int,
        current_time_sec: Optional[float] = None,
    ) -> SessionStateSnapshot:
        if current_time_sec is None:
            current_time_sec = time.monotonic()

        fresh = self.is_observation_fresh(current_time_sec)
        auto_stop_active, auto_stop_reason = self._compute_auto_stop_status(current_time_sec)
        reason = self.reason_code

        if not fresh and self.locked:
            if reason in ("LOCKED_TRACKING_ACTIVE", "HAND_RAISE_HELD_SINGLE", "HAND_RAISE_HELD_NEAREST"):
                reason = "PASSENGER_TEMPORARILY_UNSEEN"

        return SessionStateSnapshot(
            schema_version="1.0",
            stamp_sec=stamp_sec,
            stamp_nanosec=stamp_nanosec,
            last_observation_stamp=dict(self.last_observation_stamp),
            obs_fresh=fresh,
            sequence_num=self.sequence_num,
            session_id=self.session_id,
            state=self.state.value,
            locked=self.locked,
            person_track_id=self.locked_track_id,
            person_distance_m=self.locked_distance_m,
            depth_proven=self.locked_depth_proven,
            confidence=self.locked_confidence,
            reason_code=reason,
            source_session_id=self.locked_source_session_id or "",
            mission_id=self.bound_mission_id,
            goal_attempt_id=self.bound_goal_attempt_id,
            nav2_uuid=self.bound_nav2_uuid,
            final_xy_reached=self.final_xy_reached,
            position_valid=(self.locked_position_valid if self.locked else False),
            user_paused=(self.user_paused if self.locked else False),
            pause_confirmed=(self.pause_confirmed if (self.locked and self.state == TrackingState.PAUSED) else False),
            auto_stop_active=auto_stop_active,
            auto_stop_reason=auto_stop_reason,
            near_edge=(self.last_locked_passenger_near_edge if self.locked else False),
            camera_ready=self.camera_ready,
        )

    def to_json_dict(self, snapshot: SessionStateSnapshot) -> dict:
        """Serialize snapshot to dictionary matching INTERFACES.md Section 2.1 schema."""
        return {
            "schema_version": snapshot.schema_version,
            "stamp": {"sec": snapshot.stamp_sec, "nanosec": snapshot.stamp_nanosec},
            "last_observation_stamp": snapshot.last_observation_stamp,
            "obs_fresh": snapshot.obs_fresh,
            "sequence_num": snapshot.sequence_num,
            "session_id": snapshot.session_id,
            "state": snapshot.state,
            "locked": snapshot.locked,
            "person_track_id": snapshot.person_track_id,
            "person_distance_m": snapshot.person_distance_m,
            "depth_proven": snapshot.depth_proven,
            "confidence": snapshot.confidence,
            "reason_code": snapshot.reason_code,
            "source_session_id": snapshot.source_session_id,
            "mission_id": snapshot.mission_id,
            "goal_attempt_id": snapshot.goal_attempt_id,
            "nav2_uuid": snapshot.nav2_uuid,
            "final_xy_reached": snapshot.final_xy_reached,
            "position_valid": snapshot.position_valid,
            "user_paused": snapshot.user_paused,
            "pause_confirmed": snapshot.pause_confirmed,
            "auto_stop_active": snapshot.auto_stop_active,
            "auto_stop_reason": snapshot.auto_stop_reason,
            "near_edge": snapshot.near_edge,
            "camera_ready": snapshot.camera_ready,
        }
