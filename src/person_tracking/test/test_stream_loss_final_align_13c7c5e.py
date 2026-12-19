"""Regression tests for observation stream loss during final_xy_reached (commit 13c7c5e).

Distinguishes three cases during final yaw alignment (final_xy_reached=True):
1. Camera live (fresh advancing observations) but passenger out of FOV -> in-place yaw allowed, translation=0.
2. Camera reports camera_ready=False -> all motion blocked.
3. Observation stream stalled / stopped (even while session_state heartbeat & cmd_vel continue, or with
   duplicate/old/wrong-source frames) -> FSM transitions to WAITING/ABORTING and VelocityGuard blocks all motion.
"""

import pytest

from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState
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


def _cand(track_id: int = 1, hand_raised: bool = True):
    return {
        "track_id": track_id,
        "is_confirmed": True,
        "is_ambiguous": False,
        "confidence": 0.95,
        "bbox_xyxy": [220.0, 80.0, 420.0, 420.0],
        "torso_depth_m": 1.55,
        "depth_valid": True,
        "center_offset_x_norm": 0.0,
        "position_valid": True,
        "near_edge": False,
        "keypoints": _kps(hand_raised=hand_raised),
    }


def _lock_and_start_final_align(mgr: PassengerLockManager, source_id: str = "src-13c"):
    c = _cand(track_id=1, hand_raised=True)
    for i in range(17):
        t = round(i * 0.1, 3)
        mgr.process_observation(
            {
                "source_session_id": source_id,
                "camera_ready": True,
                "candidates": [c],
                "stamp": {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9))},
            },
            current_time_sec=t,
        )
    assert mgr.locked is True
    sid = mgr.session_id
    ok, _ = mgr.on_destination_accepted(sid, mission_id="m-fa", goal_attempt_id="a-fa", current_time_sec=1.62)
    assert ok is True and mgr.state == TrackingState.NAVIGATING

    ok_fa, _ = mgr.on_voice_nav_status(
        {
            "session_id": sid,
            "mission_id": "m-fa",
            "goal_attempt_id": "a-fa",
            "is_terminal": False,
            "final_xy_reached": True,
        },
        current_time_sec=1.65,
    )
    assert ok_fa is True and mgr.final_xy_reached is True
    return sid


def test_reg_13c7c5e_fsm_final_xy_live_empty_frames_exempt_but_stream_loss_aborts():
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    _lock_and_start_final_align(mgr, source_id="src-13c")

    # 1. Camera stays LIVE (advancing empty frames, passenger out of FOV) for 1.5s (> 1.2s abort threshold)
    #    -> MUST remain NAVIGATING with FINAL_YAW_ALIGN_EXEMPT!
    for step in range(1, 16):
        t = round(1.6 + step * 0.1, 3)  # 1.7 .. 3.1
        snap = mgr.process_observation(
            {
                "source_session_id": "src-13c",
                "camera_ready": True,
                "candidates": [],
                "stamp": {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9))},
            },
            current_time_sec=t,
        )
        assert mgr.state == TrackingState.NAVIGATING
        assert snap.reason_code == "FINAL_YAW_ALIGN_EXEMPT"

    # 2. Camera/detector STOPS emitting new frames after t=3.1 (only heartbeat watchdog ticks or duplicate frames)
    #    Duplicate frame at t=3.55 (same stamp 3.1) MUST NOT refresh stream!
    mgr.process_observation(
        {
            "source_session_id": "src-13c",
            "camera_ready": True,
            "candidates": [],
            "stamp": {"sec": 3, "nanosec": 100_000_000},
        },
        current_time_sec=3.55,
    )
    assert mgr.state == TrackingState.WAITING_FOR_PASSENGER, \
        f"Stream stall >= 0.40s during final_xy_reached MUST enter WAITING_FOR_PASSENGER, got {mgr.state}"
    assert mgr.reason_code == "OBSERVATION_STALE_WAIT"

    # 3. Continued stall past 1.20s (t=4.35 -> stream_age=1.25s) -> MUST ABORTING!
    mgr._update_watchdog(current_time_sec=4.35)
    assert mgr.state == TrackingState.ABORTING, \
        f"Stream stall >= 1.20s during final_xy_reached MUST ABORTING, got {mgr.state}"
    assert mgr.reason_code == "OBSERVATION_STALE_ABORT"


def _vg_session(stamp_sec=1, stamp_nsec=0, final_xy=True, obs_fresh=False, depth_proven=False, pos_valid=False):
    return {
        "schema_version": "1.0",
        "stamp": {"sec": stamp_sec, "nanosec": stamp_nsec},
        "state": "NAVIGATING",
        "locked": True,
        "session_id": "sess-13c",
        "person_track_id": 1,
        "person_distance_m": 1.5 if depth_proven else None,
        "depth_proven": depth_proven,
        "position_valid": pos_valid,
        "obs_fresh": obs_fresh,
        "final_xy_reached": final_xy,
        "source_session_id": "src-13c",
        "goal_attempt_id": "att-13c",
        "mission_id": "mis-13c",
    }


def test_reg_13c7c5e_guard_final_xy_camera_live_vs_stopped_stream():
    guard = VelocityGuard(GuardLimits(allow_lateral_y=True, max_linear_x=0.40, max_linear_y=0.20, max_angular_z=0.40))
    t = 100.0
    guard.update_scan_sectors(2.0, 2.0, now_mono=t)

    # Initial valid escort observation & transition to final_xy_reached
    guard.update_session_state(_vg_session(1, 0, final_xy=True, obs_fresh=True, depth_proven=True, pos_valid=True), now_mono=t)
    guard.update_observation(
        {
            "schema_version": "1.0",
            "stamp": {"sec": 1, "nanosec": 0},
            "source_session_id": "src-13c",
            "camera_ready": True,
            "candidates": [_cand(track_id=1, hand_raised=False)],
        },
        now_mono=t,
    )

    # 1. Camera stays LIVE (advancing empty frames, passenger out of FOV for 0.8s > 0.40s!)
    for step in range(1, 5):
        ti = round(t + step * 0.2, 3)  # 100.2, 100.4, 100.6, 100.8
        guard.update_session_state(_vg_session(1, step * 200_000_000, final_xy=True, obs_fresh=False, depth_proven=False, pos_valid=False), now_mono=ti)
        guard.update_observation(
            {
                "schema_version": "1.0",
                "stamp": {"sec": 1, "nanosec": step * 200_000_000},
                "source_session_id": "src-13c",
                "camera_ready": True,
                "candidates": [],
            },
            now_mono=ti,
        )
    guard.update_cmd_vel(0.15, 0.08, -0.25, now_mono=t + 0.82)
    vx, vy, wz, reason = guard.process_velocity(now_mono=t + 0.85)
    assert vx == 0.0 and vy == 0.0, f"Must disallow translation without valid passenger, got {(vx, vy, wz)}"
    assert wz == pytest.approx(-0.25, abs=1e-3), "Live camera with passenger out of FOV must allow bounded in-place yaw"
    assert reason == "ESCORT_FINAL_YAW_ALIGN_PASS"

    # 2. Camera STOPS emitting /tracking/observation after t+0.8s, while session_state heartbeat & cmd_vel continue > 3s!
    for sec_offset in (1.3, 2.0, 3.5, 4.2):
        ti = t + sec_offset
        hb_sec = 1 + int(sec_offset)
        hb_nsec = int(round((sec_offset - int(sec_offset)) * 1e9))
        guard.update_session_state(_vg_session(hb_sec, hb_nsec, final_xy=True, obs_fresh=False, depth_proven=False, pos_valid=False), now_mono=ti)
        guard.update_cmd_vel(0.0, 0.0, -0.25, now_mono=ti + 0.01)
        vx_s, vy_s, wz_s, r_s = guard.process_velocity(now_mono=ti + 0.02)
        assert (vx_s, vy_s, wz_s) == (0.0, 0.0, 0.0), \
            f"Stopped observation stream at +{sec_offset}s MUST block yaw too, got {(vx_s, vy_s, wz_s, r_s)}"
        assert "STREAM_STALE" in r_s or "OBSERVATION" in r_s

    # 3. Duplicate stamp, older stamp, or wrong source_session_id MUST NOT refresh camera stream!
    for bad_obs in (
        {"schema_version": "1.0", "stamp": {"sec": 1, "nanosec": 800_000_000}, "source_session_id": "src-13c", "camera_ready": True, "candidates": []},  # duplicate
        {"schema_version": "1.0", "stamp": {"sec": 1, "nanosec": 600_000_000}, "source_session_id": "src-13c", "camera_ready": True, "candidates": []},  # older
        {"schema_version": "1.0", "stamp": {"sec": 6, "nanosec": 0}, "source_session_id": "src-WRONG", "camera_ready": True, "candidates": []},  # wrong source
    ):
        guard.update_observation(bad_obs, now_mono=t + 4.30)
        guard.update_cmd_vel(0.0, 0.0, -0.25, now_mono=t + 4.31)
        vx_b, vy_b, wz_b, _ = guard.process_velocity(now_mono=t + 4.32)
        assert (vx_b, vy_b, wz_b) == (0.0, 0.0, 0.0)

    # 4. camera_ready=False on fresh advancing stamp MUST still block all motion
    guard.update_observation(
        {"schema_version": "1.0", "stamp": {"sec": 6, "nanosec": 100_000_000}, "source_session_id": "src-13c", "camera_ready": False, "camera_readiness_reason": "CAMERA_STOPPED", "candidates": []},
        now_mono=t + 4.40,
    )
    guard.update_cmd_vel(0.0, 0.0, -0.25, now_mono=t + 4.41)
    vx_c, vy_c, wz_c, r_c = guard.process_velocity(now_mono=t + 4.42)
    assert (vx_c, vy_c, wz_c) == (0.0, 0.0, 0.0) and "CAMERA" in r_c
