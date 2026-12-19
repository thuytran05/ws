"""Regression tests reproducing audit findings on commit 1cb6b4c (Items 1-6).

Each test is designed to fail on 1cb6b4c before the corresponding fix and pass after.
"""

import json
import math
import threading
import time
from typing import List, Optional

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from person_tracking.multi_person_tracker import MultiPersonTracker
from person_tracking.nav2_localization_gate_node import Nav2LocalizationGateNode
from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState
from person_tracking.source_adapters import DataQuality, ObservationFrame, SourceMode
from person_tracking.velocity_guard import GuardLimits, VelocityGuard


def _kps(hand_raised: bool = True):
    k = [[320.0, 220.0, 0.95] for _ in range(17)]
    k[5] = [270.0, 150.0, 0.95]
    k[6] = [370.0, 150.0, 0.95]
    k[11] = [275.0, 290.0, 0.95]
    k[12] = [365.0, 290.0, 0.95]
    k[9] = [260.0, 90.0 if hand_raised else 250.0, 0.95]
    k[10] = [380.0, 250.0, 0.95]
    return k


def _cand(
    track_id: int = 1,
    hand_raised: bool = True,
    depth_m: Optional[float] = 1.6,
    depth_valid: bool = True,
    offset_x: Optional[float] = 0.0,
    position_valid: Optional[bool] = True,
):
    c = {
        "track_id": track_id,
        "is_confirmed": True,
        "is_ambiguous": False,
        "confidence": 0.95,
        "bbox_xyxy": [220.0, 80.0, 420.0, 420.0],
        "torso_depth_m": depth_m,
        "depth_valid": depth_valid,
        "near_edge": False,
        "keypoints": _kps(hand_raised=hand_raised),
    }
    if offset_x is not None:
        c["center_offset_x_norm"] = offset_x
    if position_valid is not None:
        c["position_valid"] = position_valid
    return c


def _lock_single(mgr: PassengerLockManager, track_id: int = 1, source_id: str = "src-1"):
    c = _cand(track_id=track_id, hand_raised=True)
    for i in range(17):
        t = round(i * 0.1, 3)
        sec = int(t)
        nsec = int(round((t - sec) * 1e9))
        mgr.process_observation(
            {"source_session_id": source_id, "candidates": [c], "stamp": {"sec": sec, "nanosec": nsec}},
            current_time_sec=t,
        )
    assert mgr.locked is True
    return mgr.session_id


def _wait_until(pred, timeout: float = 4.0, step: float = 0.02) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(step)
    return bool(pred())


# ==============================================================================
# ITEM 1: STRICT _has_valid_position() & _has_valid_distance()
# ==============================================================================

def test_reg1_has_valid_position_and_distance_strict_contract():
    # Missing both position_valid and center_offset_x_norm -> MUST be False
    assert PassengerLockManager._has_valid_position({"track_id": 1}) is False
    # Missing position_valid even when center_offset_x_norm is present -> MUST be False
    assert PassengerLockManager._has_valid_position({"center_offset_x_norm": 0.0}) is False
    # position_valid=True but missing center_offset_x_norm -> MUST be False
    assert PassengerLockManager._has_valid_position({"position_valid": True}) is False
    # Out-of-range offset outside [-1, 1] -> MUST be False
    assert PassengerLockManager._has_valid_position({"position_valid": True, "center_offset_x_norm": 1.05}) is False
    assert PassengerLockManager._has_valid_position({"position_valid": True, "center_offset_x_norm": -1.2}) is False
    assert PassengerLockManager._has_valid_position({"position_valid": True, "center_offset_x_norm": float("nan")}) is False
    assert PassengerLockManager._has_valid_position({"position_valid": 1, "center_offset_x_norm": 0.0}) is False
    # Exact boundaries [-1.0, 1.0] with position_valid is True -> True
    assert PassengerLockManager._has_valid_position({"position_valid": True, "center_offset_x_norm": -1.0}) is True
    assert PassengerLockManager._has_valid_position({"position_valid": True, "center_offset_x_norm": 1.0}) is True
    assert PassengerLockManager._has_valid_position({"position_valid": True, "center_offset_x_norm": 0.25}) is True

    # Strict distance checks
    assert PassengerLockManager._has_valid_distance({"depth_valid": 1, "torso_depth_m": 1.5}) is False
    assert PassengerLockManager._has_valid_distance({"depth_valid": True, "torso_depth_m": 0.0}) is False
    assert PassengerLockManager._has_valid_distance({"depth_valid": True, "torso_depth_m": -1.0}) is False
    assert PassengerLockManager._has_valid_distance({"depth_valid": True, "torso_depth_m": float("inf")}) is False
    assert PassengerLockManager._has_valid_distance({"depth_valid": True, "torso_depth_m": 1.6}) is True

    # Candidate missing position_valid MUST NOT lock
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    c_missing_pos = _cand(track_id=9, hand_raised=True, offset_x=None, position_valid=None)
    for i in range(18):
        t = round(i * 0.1, 3)
        mgr.process_observation(
            {"source_session_id": "s1", "candidates": [c_missing_pos], "stamp": {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9))}},
            current_time_sec=t,
        )
    assert mgr.locked is False
    assert mgr.reason_code == "LOCK_WAIT_VALID_POSITION"


# ==============================================================================
# ITEM 2: DESTINATION ACCEPTANCE GATING (PASSENGER_LOCK_MANAGER + NAV_COMMAND_NODE)
# ==============================================================================

def test_reg2a_on_destination_accepted_rejects_invalid_position_or_depth():
    # Case A: Locked cleanly, then position becomes invalid before destination accepted
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    sid = _lock_single(mgr, track_id=1)
    c_bad_pos = _cand(track_id=1, hand_raised=False, offset_x=None, position_valid=False)
    mgr.process_observation(
        {"source_session_id": "src-1", "candidates": [c_bad_pos], "stamp": {"sec": 1, "nanosec": 700_000_000}},
        current_time_sec=1.7,
    )
    ok, reason = mgr.on_destination_accepted(sid, mission_id="m1", goal_attempt_id="a1", current_time_sec=1.72)
    assert ok is False, f"Should reject departure when position_valid=False, got {(ok, reason)}"
    assert mgr.state == TrackingState.LOCKED_WAIT_DESTINATION

    # Case B: Locked cleanly, then depth becomes invalid before destination accepted
    mgr2 = PassengerLockManager(gesture_hold_time_sec=1.5)
    sid2 = _lock_single(mgr2, track_id=2)
    c_bad_depth = _cand(track_id=2, hand_raised=False, depth_m=None, depth_valid=False)
    mgr2.process_observation(
        {"source_session_id": "src-1", "candidates": [c_bad_depth], "stamp": {"sec": 1, "nanosec": 700_000_000}},
        current_time_sec=1.7,
    )
    ok2, reason2 = mgr2.on_destination_accepted(sid2, mission_id="m2", goal_attempt_id="a2", current_time_sec=1.72)
    assert ok2 is False, f"Should reject departure when depth_proven=False, got {(ok2, reason2)}"
    assert mgr2.state == TrackingState.LOCKED_WAIT_DESTINATION


def test_reg2b_nav_command_node_gating_and_acceptance_reject_invalid_position_or_depth():
    from airport_robot_voice.nav_command_node import NavCommandNode

    rclpy.init()
    node = NavCommandNode()
    node.enable_escort = True
    try:
        now_msg = node.get_clock().now().to_msg()
        base_session = {
            "schema_version": "1.0",
            "stamp": {"sec": now_msg.sec, "nanosec": now_msg.nanosec},
            "last_observation_stamp": {"sec": now_msg.sec, "nanosec": now_msg.nanosec},
            "obs_fresh": True,
            "sequence_num": 1,
            "session_id": "sess-reg2",
            "state": "LOCKED_WAIT_DESTINATION",
            "locked": True,
            "person_track_id": 1,
            "person_distance_m": 1.6,
            "depth_proven": True,
            "position_valid": True,
            "confidence": 0.95,
            "reason_code": "LOCKED_TRACKING_ACTIVE",
            "source_session_id": "src-1",
        }

        # Valid session -> passes both gating and acceptance check
        node.on_session_state(String(data=json.dumps(base_session)))
        ok, reason, _ = node.check_escort_gating()
        assert ok is True, f"Valid session should pass gating, got {reason}"
        assert node._check_session_validity_for_acceptance("sess-reg2") is True

        # position_valid=False -> MUST fail BOTH check_escort_gating and _check_session_validity_for_acceptance
        bad_pos = dict(base_session, sequence_num=2, position_valid=False)
        node.on_session_state(String(data=json.dumps(bad_pos)))
        ok_p, reason_p, _ = node.check_escort_gating()
        assert ok_p is False, "check_escort_gating MUST reject position_valid=False"
        assert node._check_session_validity_for_acceptance("sess-reg2") is False, \
            "_check_session_validity_for_acceptance MUST reject position_valid=False"

        # depth_proven=False -> MUST fail BOTH check_escort_gating and _check_session_validity_for_acceptance
        bad_depth = dict(base_session, sequence_num=3, depth_proven=False, person_distance_m=None)
        node.on_session_state(String(data=json.dumps(bad_depth)))
        ok_d, reason_d, _ = node.check_escort_gating()
        assert ok_d is False, "check_escort_gating MUST reject depth_proven=False"
        assert node._check_session_validity_for_acceptance("sess-reg2") is False, \
            "_check_session_validity_for_acceptance MUST reject depth_proven=False"
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ==============================================================================
# ITEM 3: FSM WHEN TRACK ID PERSISTS BUT CONTROL DATA IS INVALID
# ==============================================================================

def test_reg3_fsm_invalid_control_data_waits_blocks_bad_resume_and_aborts():
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    sid = _lock_single(mgr, track_id=3)
    ok, _ = mgr.on_destination_accepted(sid, mission_id="m3", goal_attempt_id="a3", current_time_sec=1.6)
    assert ok is True and mgr.state == TrackingState.NAVIGATING

    # Continuously feed matching track_id=3 with invalid position_valid=False every 0.1s
    c_bad = _cand(track_id=3, hand_raised=False, offset_x=None, position_valid=False)

    # At t=2.05 (0.45s of invalid control data >= 0.40s stop threshold) -> MUST enter WAITING_FOR_PASSENGER
    for step in range(1, 6):
        t = round(1.6 + step * 0.1, 3)  # 1.7 .. 2.1
        mgr.process_observation(
            {"source_session_id": "src-1", "candidates": [c_bad], "stamp": {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9))}},
            current_time_sec=t,
        )
    assert mgr.state == TrackingState.WAITING_FOR_PASSENGER, \
        f"NAVIGATING must transition to WAITING_FOR_PASSENGER when control data invalid >= 0.40s, got {mgr.state}"

    # Another frame at t=2.2 with SAME track_id=3 but STILL invalid depth -> MUST NOT resume NAVIGATING!
    c_bad_d = _cand(track_id=3, hand_raised=False, depth_m=None, depth_valid=False, offset_x=0.0, position_valid=True)
    mgr.process_observation(
        {"source_session_id": "src-1", "candidates": [c_bad_d], "stamp": {"sec": 2, "nanosec": 200_000_000}},
        current_time_sec=2.2,
    )
    assert mgr.state == TrackingState.WAITING_FOR_PASSENGER, \
        "WAITING_FOR_PASSENGER must NOT resume to NAVIGATING when depth is still invalid!"

    # Continue invalid control data until t=2.9 (1.30s >= 1.20s abort threshold) -> MUST ABORTING!
    for step in range(3, 14):
        t = round(2.0 + step * 0.1, 3)
        mgr.process_observation(
            {"source_session_id": "src-1", "candidates": [c_bad], "stamp": {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9))}},
            current_time_sec=t,
        )
    assert mgr.state == TrackingState.ABORTING, \
        f"Continuous invalid control data >= 1.20s must abort, got {mgr.state}"

    # Verify clean recovery before 1.20s when valid data returns
    mgr2 = PassengerLockManager(gesture_hold_time_sec=1.5)
    sid2 = _lock_single(mgr2, track_id=4)
    mgr2.on_destination_accepted(sid2, mission_id="m4", goal_attempt_id="a4", current_time_sec=1.6)
    c_bad4 = _cand(track_id=4, hand_raised=False, depth_m=None, depth_valid=False)
    for step in range(1, 6):
        t = round(1.6 + step * 0.1, 3)
        mgr2.process_observation(
            {"source_session_id": "src-1", "candidates": [c_bad4], "stamp": {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9))}},
            current_time_sec=t,
        )
    assert mgr2.state == TrackingState.WAITING_FOR_PASSENGER
    c_ok4 = _cand(track_id=4, hand_raised=False, depth_m=1.5, depth_valid=True, offset_x=0.05, position_valid=True)
    mgr2.process_observation(
        {"source_session_id": "src-1", "candidates": [c_ok4], "stamp": {"sec": 2, "nanosec": 300_000_000}},
        current_time_sec=2.3,
    )
    assert mgr2.state == TrackingState.NAVIGATING
    assert mgr2.reason_code == "PASSENGER_RETURNED_RESUMED"

    # Verify final_xy_reached cannot be activated when control data is ALREADY invalid
    mgr3 = PassengerLockManager(gesture_hold_time_sec=1.5)
    sid3 = _lock_single(mgr3, track_id=5)
    mgr3.on_destination_accepted(sid3, mission_id="m5", goal_attempt_id="a5", current_time_sec=1.6)
    c_bad5 = _cand(track_id=5, hand_raised=False, offset_x=None, position_valid=False)
    mgr3.process_observation(
        {"source_session_id": "src-1", "candidates": [c_bad5], "stamp": {"sec": 1, "nanosec": 700_000_000}},
        current_time_sec=1.7,
    )
    mgr3.on_voice_nav_status(
        {"session_id": sid3, "mission_id": "m5", "goal_attempt_id": "a5", "is_terminal": False, "final_xy_reached": True},
        current_time_sec=1.75,
    )
    assert mgr3.final_xy_reached is False, "final_xy_reached must not activate when control observation is already invalid!"


# ==============================================================================
# ITEM 4: VELOCITY GUARD — OUT-OF-ORDER, HEARTBEAT, CAMERA_READY, CLOSED-GATE CMD
# ==============================================================================

def _vg_session(stamp_sec=1, stamp_nsec=0, state="NAVIGATING", depth_proven=True, position_valid=True, obs_fresh=True):
    return {
        "schema_version": "1.0",
        "stamp": {"sec": stamp_sec, "nanosec": stamp_nsec},
        "state": state,
        "locked": state in ("NAVIGATING", "LOCKED_WAIT_DESTINATION", "WAITING_FOR_PASSENGER"),
        "session_id": "s-vg",
        "person_track_id": 1,
        "person_distance_m": 1.5 if depth_proven else None,
        "depth_proven": depth_proven,
        "position_valid": position_valid,
        "obs_fresh": obs_fresh,
        "source_session_id": "src-vg",
        "goal_attempt_id": "a-vg",
        "mission_id": "m-vg",
    }


def _vg_obs(sec, nsec, depth_valid=True, depth_m=1.5, pos_valid=True, offset=0.0, camera_ready=True, candidates=None):
    if candidates is None:
        candidates = [{
            "track_id": 1,
            "is_confirmed": True,
            "is_ambiguous": False,
            "torso_depth_m": depth_m,
            "depth_valid": depth_valid,
            "center_offset_x_norm": offset,
            "position_valid": pos_valid,
            "near_edge": False,
        }]
    return {
        "schema_version": "1.0",
        "stamp": {"sec": sec, "nanosec": nsec},
        "source_session_id": "src-vg",
        "camera_ready": camera_ready,
        "camera_readiness_reason": "" if camera_ready else "CAMERA_WARMING_UP",
        "candidates": candidates,
    }


def test_reg4a_out_of_order_old_valid_frame_after_newer_invalid_frame_rejected():
    guard = VelocityGuard()
    t = 100.0
    guard.update_session_state(_vg_session(1, 0), now_mono=t)
    guard.update_observation(_vg_obs(1, 0), now_mono=t)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.01)
    assert guard.process_velocity(now_mono=t + 0.02)[0] == pytest.approx(0.30, abs=1e-3)

    # Newer frame (1.10s) is INVALID (position_valid=False) -> closes gate
    guard.update_observation(_vg_obs(1, 100_000_000, pos_valid=False, offset=None), now_mono=t + 0.10)
    assert guard.process_velocity(now_mono=t + 0.11)[0] == 0.0

    # Delayed OUT-OF-ORDER frame (1.05s < 1.10s) arrives with valid data -> MUST BE REJECTED!
    guard.update_observation(_vg_obs(1, 50_000_000, pos_valid=True, offset=0.0), now_mono=t + 0.12)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.13)
    vx, _, _, reason = guard.process_velocity(now_mono=t + 0.14)
    assert vx == 0.0, f"Out-of-order frame 1.05s cleared error from 1.10s and resumed motion! reason={reason}"
    assert reason == "INVALID_LATERAL_POSITION"


def test_reg4b_session_heartbeat_cannot_reopen_gate_without_fresh_valid_obs():
    guard = VelocityGuard()
    t = 100.0
    guard.update_session_state(_vg_session(1, 0), now_mono=t)
    guard.update_observation(_vg_obs(1, 0), now_mono=t)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.01)
    assert guard.process_velocity(now_mono=t + 0.02)[0] == pytest.approx(0.30, abs=1e-3)

    # Invalid observation at 1.10s closes gate
    guard.update_observation(_vg_obs(1, 100_000_000, pos_valid=False, offset=None), now_mono=t + 0.10)
    assert guard.is_gate_open is False

    # Stale-looking or optimistic heartbeat arrives from session_state before a new valid obs arrives
    guard.update_session_state(_vg_session(1, 120_000_000), now_mono=t + 0.12)
    assert guard.is_gate_open is False, "Session heartbeat MUST NOT reopen gate while observation error is active!"
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.13)
    vx, _, _, reason = guard.process_velocity(now_mono=t + 0.14)
    assert vx == 0.0


def test_reg4c_camera_not_ready_stays_blocked_until_ready_and_valid_obs():
    guard = VelocityGuard()
    t = 100.0
    guard.update_session_state(_vg_session(1, 0), now_mono=t)
    guard.update_observation(_vg_obs(1, 0), now_mono=t)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.01)
    assert guard.process_velocity(now_mono=t + 0.02)[0] == pytest.approx(0.30, abs=1e-3)

    # Frame 1.10s reports camera_ready=False -> MUST latch block
    guard.update_observation(_vg_obs(1, 100_000_000, camera_ready=False), now_mono=t + 0.10)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.11)
    vx1, _, _, r1 = guard.process_velocity(now_mono=t + 0.12)
    assert vx1 == 0.0 and "CAMERA" in r1, f"Must stay blocked after camera_ready=False, got vx={vx1}, r={r1}"

    # Heartbeat arrives while camera still not ready -> MUST stay blocked
    guard.update_session_state(_vg_session(1, 130_000_000), now_mono=t + 0.13)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.14)
    vx2, _, _, r2 = guard.process_velocity(now_mono=t + 0.15)
    assert vx2 == 0.0 and "CAMERA" in r2

    # Frame 1.20s reports camera_ready=True but EMPTY candidates (no valid obs yet) -> MUST stay blocked
    guard.update_observation(_vg_obs(1, 200_000_000, camera_ready=True, candidates=[]), now_mono=t + 0.20)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.21)
    vx3, _, _, _ = guard.process_velocity(now_mono=t + 0.22)
    assert vx3 == 0.0

    # Frame 1.30s reports camera_ready=True AND valid candidate -> gate reopens, fresh cmd AFTER 1.30s moves
    guard.update_observation(_vg_obs(1, 300_000_000, camera_ready=True), now_mono=t + 0.30)
    guard.update_cmd_vel(0.25, 0.0, 0.0, now_mono=t + 0.32)
    vx4, _, _, r4 = guard.process_velocity(now_mono=t + 0.33)
    assert vx4 == pytest.approx(0.25, abs=1e-3) and r4 == "ESCORT_VELOCITY_PASS"


def test_reg4d_closed_gate_cmd_vel_is_discarded_and_strictly_post_recovery_required():
    guard = VelocityGuard()
    t = 100.0
    guard.update_session_state(_vg_session(1, 0), now_mono=t)
    guard.update_observation(_vg_obs(1, 0), now_mono=t)
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.01)
    assert guard.process_velocity(now_mono=t + 0.02)[0] == pytest.approx(0.30, abs=1e-3)

    # Close gate via invalid depth
    guard.update_observation(_vg_obs(1, 100_000_000, depth_valid=False, depth_m=None), now_mono=t + 0.10)
    assert guard.is_gate_open is False

    # Send cmd_vel WHILE gate is closed -> MUST be discarded!
    guard.update_cmd_vel(0.35, 0.0, 0.0, now_mono=t + 0.12)
    assert guard.latest_cmd_vel is None, "Commands received while motion gate is closed MUST be discarded!"

    # Recover valid depth at t+0.15 -> without a new cmd_vel after t+0.15, output MUST remain 0
    guard.update_observation(_vg_obs(1, 150_000_000, depth_valid=True, depth_m=1.5), now_mono=t + 0.15)
    vx_pre, _, _, r_pre = guard.process_velocity(now_mono=t + 0.16)
    assert vx_pre == 0.0 and r_pre in ("NO_CMD_VEL", "CMD_RECEIVED_BEFORE_GATE_OPENED")

    # Fresh cmd_vel at t+0.17 (strictly after recovery) -> moves cleanly
    guard.update_cmd_vel(0.28, 0.0, 0.0, now_mono=t + 0.17)
    vx_post, _, _, r_post = guard.process_velocity(now_mono=t + 0.18)
    assert vx_post == pytest.approx(0.28, abs=1e-3) and r_post == "ESCORT_VELOCITY_PASS"


# ==============================================================================
# ITEM 5: TORSO POLYGON STRICT GEOMETRY (NON-SELF-INTERSECTING, CONVEX, NON-DEGENERATE)
# ==============================================================================

def test_reg5_torso_polygon_rejects_concave_crossed_and_degenerate_quads():
    tracker = MultiPersonTracker.__new__(MultiPersonTracker)
    tracker.keypoint_conf_threshold = 0.35
    tracker.torso_shrink_ratio = 0.20
    tracker.min_torso_area_px2 = 100.0

    # 1. Concave dart/chevron quad (left hip pulled inside triangle of shoulders & right hip)
    kps_concave = _kps(hand_raised=False)
    kps_concave[5] = [200.0, 150.0, 0.95]
    kps_concave[6] = [400.0, 150.0, 0.95]
    kps_concave[11] = [330.0, 175.0, 0.95]  # Folded inward (concave!)
    kps_concave[12] = [390.0, 310.0, 0.95]
    poly_c, err_c = tracker._build_torso_polygon(kps_concave, 480, 640)
    assert poly_c is None, f"Concave torso polygon must be rejected, got {poly_c}"
    assert err_c != ""

    # 2. Collapsed hip width (hips nearly identical -> degenerate triangle / sliver)
    kps_sliver = _kps(hand_raised=False)
    kps_sliver[5] = [250.0, 150.0, 0.95]
    kps_sliver[6] = [350.0, 150.0, 0.95]
    kps_sliver[11] = [300.0, 290.0, 0.95]
    kps_sliver[12] = [301.0, 290.0, 0.95]  # 1 px hip width!
    poly_s, err_s = tracker._build_torso_polygon(kps_sliver, 480, 640)
    assert poly_s is None, f"Degenerate zero-width-hip polygon must be rejected, got {poly_s}"


# ==============================================================================
# ITEM 6: NAV2 LOCALIZATION GATE — TF CONTINUITY/FRESHNESS, TIMEOUT, PARTIAL STACK
# ==============================================================================

def test_reg6_nav2_localization_gate_freshness_continuity_timeout_and_partial_activation():
    rclpy.init()
    srv_name = "/test_reg6_lm/manage_nodes"
    is_active_srv = "/test_reg6_lm/is_active"
    startup_calls = []
    mode = {"startup_behavior": "hang_once", "is_active": False}

    srv_node = rclpy.create_node("reg6_mock_lm")

    def _on_startup(req, res):
        startup_calls.append(req.command)
        if mode["startup_behavior"] == "hang_once" and len(startup_calls) == 1:
            # Simulate hung service longer than gate timeout
            time.sleep(1.2)
            res.success = True
            return res
        res.success = True
        return res

    def _on_is_active(req, res):
        res.success = bool(mode["is_active"])
        res.message = "active" if res.success else "partial_inactive"
        return res

    srv_node.create_service(ManageLifecycleNodes, srv_name, _on_startup)
    srv_node.create_service(Trigger, is_active_srv, _on_is_active)

    gate = Nav2LocalizationGateNode(
        parameter_overrides=[
            Parameter("lifecycle_manager_service", value=srv_name),
            Parameter("is_active_service", value=is_active_srv),
            Parameter("poll_period_sec", value=0.1),
            Parameter("retry_interval_sec", value=0.15),
            Parameter("service_timeout_sec", value=0.4),
            Parameter("tf_max_age_sec", value=0.5),
            Parameter("required_consecutive_tf_checks", value=3),
        ]
    )

    tf_node = rclpy.create_node("reg6_tf_pub")
    dyn_tf = TransformBroadcaster(tf_node)

    ex = SingleThreadedExecutor()
    for n in (srv_node, gate, tf_node):
        ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    try:
        # 1. Stale dynamic TF (stamp 10s in the past) -> MUST NOT call STARTUP
        stale_tf = TransformStamped()
        now_t = tf_node.get_clock().now().to_msg()
        stale_tf.header.stamp.sec = max(1, now_t.sec - 10)
        stale_tf.header.stamp.nanosec = now_t.nanosec
        stale_tf.header.frame_id = "map"
        stale_tf.child_frame_id = "base_link"
        stale_tf.transform.rotation.w = 1.0
        dyn_tf.sendTransform(stale_tf)
        time.sleep(0.5)
        assert len(startup_calls) == 0, f"Stale TF must NOT trigger STARTUP, got {startup_calls}"

        # 2. Publish fresh continuous dynamic TF -> triggers STARTUP #1 (hangs -> times out after 0.4s)
        #    Then retries STARTUP #2 -> returns True, but is_active=False (partial stack!) -> MUST NOT activate yet
        stop_tf = threading.Event()

        def _tf_loop():
            while not stop_tf.is_set():
                tmsg = TransformStamped()
                tmsg.header.stamp = tf_node.get_clock().now().to_msg()
                tmsg.header.frame_id = "map"
                tmsg.child_frame_id = "base_link"
                tmsg.transform.rotation.w = 1.0
                dyn_tf.sendTransform(tmsg)
                time.sleep(0.08)

        tf_th = threading.Thread(target=_tf_loop, daemon=True)
        tf_th.start()

        try:
            # Wait for retry after hung call #1 -> call #2 executes, still is_active=False -> gate NOT activated
            assert _wait_until(lambda: len(startup_calls) >= 2, timeout=4.0), f"Expected retry after timeout, calls={startup_calls}"
            time.sleep(0.25)
            assert gate.activated is False, "Gate MUST NOT mark activated when is_active reports partial/inactive stack!"

            # Now stack becomes fully active -> gate confirms and activates!
            mode["is_active"] = True
            assert _wait_until(lambda: gate.activated is True, timeout=4.0)
        finally:
            stop_tf.set()
            tf_th.join(timeout=1.0)
    finally:
        ex.shutdown()
        gate.destroy_node()
        srv_node.destroy_node()
        tf_node.destroy_node()
        rclpy.shutdown()
