"""Regression tests for the two edge cases identified on commit 0a71a7d:

1. PassengerLockManager: camera_ready=False after lock must immediately invalidate
   position_valid, depth_proven, and obs_fresh, blocking on_destination_accepted() and
   movement resumption until a new valid observation arrives with camera_ready!=False.
2. VelocityGuard: final_xy_reached exception must NOT bypass camera_ready=False, must
   disallow translation (vx=0, vy=0) when valid passenger data is absent, and must
   preserve in-place yaw alignment (and bounded final adjustment when passenger data is valid).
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


def _cand(track_id: int = 1, hand_raised: bool = True, depth_m=1.6, depth_valid=True, offset=0.0, pos_valid=True):
    return {
        "track_id": track_id,
        "is_confirmed": True,
        "is_ambiguous": False,
        "confidence": 0.95,
        "bbox_xyxy": [220.0, 80.0, 420.0, 420.0],
        "torso_depth_m": depth_m,
        "depth_valid": depth_valid,
        "center_offset_x_norm": offset,
        "position_valid": pos_valid,
        "near_edge": False,
        "keypoints": _kps(hand_raised=hand_raised),
    }


def _lock_passenger(mgr: PassengerLockManager, track_id: int = 1, source_id: str = "src-cam"):
    c = _cand(track_id=track_id, hand_raised=True)
    for i in range(17):
        t = round(i * 0.1, 3)
        sec = int(t)
        nsec = int(round((t - sec) * 1e9))
        mgr.process_observation(
            {
                "source_session_id": source_id,
                "camera_ready": True,
                "candidates": [c],
                "stamp": {"sec": sec, "nanosec": nsec},
            },
            current_time_sec=t,
        )
    assert mgr.locked is True
    assert mgr.state == TrackingState.LOCKED_WAIT_DESTINATION
    return mgr.session_id


def test_edge1_locked_camera_not_ready_blocks_departure_and_resume_until_valid_obs():
    # --- Part A: LOCKED_WAIT_DESTINATION + camera_ready=False blocks on_destination_accepted() ---
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    sid = _lock_passenger(mgr, track_id=1)

    # Immediately after locking (t=1.65, within 0.40s of last valid obs!), camera reports not ready
    snap_cam_err = mgr.process_observation(
        {
            "source_session_id": "src-cam",
            "camera_ready": False,
            "camera_readiness_reason": "ASTRA_STREAM_DISCONNECTED",
            "candidates": [_cand(track_id=1, hand_raised=False)],
            "stamp": {"sec": 1, "nanosec": 650_000_000},
        },
        current_time_sec=1.65,
    )
    assert snap_cam_err.position_valid is False, "position_valid must become False on camera_ready=False"
    assert snap_cam_err.depth_proven is False, "depth_proven must become False on camera_ready=False"
    assert snap_cam_err.obs_fresh is False, "obs_fresh must become False on camera_ready=False"
    assert snap_cam_err.person_distance_m is None

    ok_dep, reason_dep = mgr.on_destination_accepted(sid, mission_id="m1", goal_attempt_id="a1", current_time_sec=1.66)
    assert ok_dep is False, f"on_destination_accepted MUST fail when camera_ready=False, got {(ok_dep, reason_dep)}"
    assert mgr.state == TrackingState.LOCKED_WAIT_DESTINATION

    # Frame with camera_ready=True but EMPTY candidates (no valid observation yet) -> MUST STILL reject departure
    snap_empty = mgr.process_observation(
        {
            "source_session_id": "src-cam",
            "camera_ready": True,
            "candidates": [],
            "stamp": {"sec": 1, "nanosec": 750_000_000},
        },
        current_time_sec=1.75,
    )
    assert snap_empty.obs_fresh is False
    ok_dep2, _ = mgr.on_destination_accepted(sid, mission_id="m1", goal_attempt_id="a1", current_time_sec=1.76)
    assert ok_dep2 is False, "camera_ready=True without a valid passenger observation MUST NOT reopen departure"

    # Fresh valid observation with camera_ready=True -> restores validity and allows departure
    snap_rec = mgr.process_observation(
        {
            "source_session_id": "src-cam",
            "camera_ready": True,
            "candidates": [_cand(track_id=1, hand_raised=False, depth_m=1.55, offset=0.05)],
            "stamp": {"sec": 1, "nanosec": 850_000_000},
        },
        current_time_sec=1.85,
    )
    assert snap_rec.obs_fresh is True and snap_rec.position_valid is True and snap_rec.depth_proven is True
    ok_dep3, reason_dep3 = mgr.on_destination_accepted(sid, mission_id="m1", goal_attempt_id="a1", current_time_sec=1.86)
    assert ok_dep3 is True and reason_dep3 == "OK"
    assert mgr.state == TrackingState.NAVIGATING

    # --- Part B: During NAVIGATING, camera_ready=False prevents resume until a new valid obs arrives ---
    for i in range(1, 6):
        t = round(1.85 + i * 0.1, 3)  # 1.95 .. 2.35 (0.50s >= 0.40s)
        mgr.process_observation(
            {
                "source_session_id": "src-cam",
                "camera_ready": False,
                "camera_readiness_reason": "CAMERA_WARMING_UP",
                "candidates": [_cand(track_id=1, hand_raised=False)],
                "stamp": {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9))},
            },
            current_time_sec=t,
        )
    assert mgr.state == TrackingState.WAITING_FOR_PASSENGER

    # Frame with camera_ready=True but invalid depth -> MUST NOT resume NAVIGATING
    mgr.process_observation(
        {
            "source_session_id": "src-cam",
            "camera_ready": True,
            "candidates": [_cand(track_id=1, hand_raised=False, depth_m=None, depth_valid=False)],
            "stamp": {"sec": 2, "nanosec": 450_000_000},
        },
        current_time_sec=2.45,
    )
    assert mgr.state == TrackingState.WAITING_FOR_PASSENGER

    # Fresh valid obs with camera_ready=True before 1.20s abort -> resumes NAVIGATING
    mgr.process_observation(
        {
            "source_session_id": "src-cam",
            "camera_ready": True,
            "candidates": [_cand(track_id=1, hand_raised=False, depth_m=1.50, depth_valid=True, offset=0.0, pos_valid=True)],
            "stamp": {"sec": 2, "nanosec": 550_000_000},
        },
        current_time_sec=2.55,
    )
    assert mgr.state == TrackingState.NAVIGATING
    assert mgr.reason_code == "PASSENGER_RETURNED_RESUMED"


def _make_vg_session(stamp_sec=1, stamp_nsec=0, final_xy=False, obs_fresh=True, depth_proven=True, position_valid=True):
    return {
        "schema_version": "1.0",
        "stamp": {"sec": stamp_sec, "nanosec": stamp_nsec},
        "state": "NAVIGATING",
        "locked": True,
        "session_id": "sess-fa",
        "person_track_id": 1,
        "person_distance_m": 1.5 if depth_proven else None,
        "depth_proven": depth_proven,
        "position_valid": position_valid,
        "obs_fresh": obs_fresh,
        "final_xy_reached": final_xy,
        "source_session_id": "src-fa",
        "goal_attempt_id": "att-fa",
        "mission_id": "mis-fa",
    }


def _make_vg_obs(sec, nsec, camera_ready=True, depth_valid=True, pos_valid=True, offset=0.0):
    return {
        "schema_version": "1.0",
        "stamp": {"sec": sec, "nanosec": nsec},
        "source_session_id": "src-fa",
        "camera_ready": camera_ready,
        "camera_readiness_reason": "" if camera_ready else "ASTRA_CAMERA_FAULT",
        "candidates": [
            {
                "track_id": 1,
                "is_confirmed": True,
                "is_ambiguous": False,
                "torso_depth_m": 1.5 if depth_valid else None,
                "depth_valid": depth_valid,
                "center_offset_x_norm": offset if pos_valid else None,
                "position_valid": pos_valid,
                "near_edge": False,
            }
        ],
    }


def test_edge2_final_xy_reached_blocks_camera_fault_and_translation_without_valid_passenger():
    limits = GuardLimits(allow_lateral_y=True, max_linear_x=0.40, max_linear_y=0.20, max_angular_z=0.40)

    # --- Part A: camera_ready=False MUST block ALL motion even when final_xy_reached=True ---
    guard_cam = VelocityGuard(limits=limits)
    t = 100.0
    guard_cam.update_scan_sectors(2.0, 2.0, now_mono=t)
    guard_cam.update_session_state(_make_vg_session(1, 0, final_xy=True), now_mono=t)
    guard_cam.update_observation(_make_vg_obs(1, 0, camera_ready=True), now_mono=t)
    guard_cam.update_cmd_vel(0.10, 0.05, 0.25, now_mono=t + 0.01)
    vx0, vy0, wz0, r0 = guard_cam.process_velocity(now_mono=t + 0.02)
    assert r0 == "ESCORT_FINAL_YAW_ALIGN_PASS" and vx0 == pytest.approx(0.10, abs=1e-3) and wz0 == pytest.approx(0.25, abs=1e-3)

    # Camera fails -> final_xy_reached MUST NOT override camera_ready=False!
    guard_cam.update_observation(_make_vg_obs(1, 50_000_000, camera_ready=False), now_mono=t + 0.05)
    guard_cam.update_session_state(_make_vg_session(1, 60_000_000, final_xy=True, obs_fresh=False), now_mono=t + 0.06)
    guard_cam.update_cmd_vel(0.10, 0.05, 0.25, now_mono=t + 0.07)
    vx_f, vy_f, wz_f, r_f = guard_cam.process_velocity(now_mono=t + 0.08)
    assert (vx_f, vy_f, wz_f) == (0.0, 0.0, 0.0), f"final_xy_reached must not bypass camera_ready=False, got {(vx_f, vy_f, wz_f, r_f)}"
    assert "CAMERA" in r_f

    # --- Part B: camera_ready=True, final_xy_reached=True, passenger OUT OF FOV (obs_fresh=False) ---
    # Must disallow translation (vx=0, vy=0), while preserving bounded in-place yaw alignment!
    guard_yaw = VelocityGuard(limits=limits)
    guard_yaw.update_scan_sectors(2.0, 2.0, now_mono=t)
    guard_yaw.update_session_state(_make_vg_session(1, 0, final_xy=True, obs_fresh=False, depth_proven=False, position_valid=False), now_mono=t)
    # Camera is LIVE streaming fresh empty frames (passenger out of FOV)
    guard_yaw.update_observation(
        {"schema_version": "1.0", "stamp": {"sec": 1, "nanosec": 0}, "source_session_id": "src-fa", "camera_ready": True, "candidates": []},
        now_mono=t,
    )
    guard_yaw.update_session_state(_make_vg_session(1, 10_000_000, final_xy=True, obs_fresh=False, depth_proven=False, position_valid=False), now_mono=t + 0.005)
    guard_yaw.update_cmd_vel(0.20, 0.12, -0.30, now_mono=t + 0.01)
    vx_y, vy_y, wz_y, r_y = guard_yaw.process_velocity(now_mono=t + 0.02)
    assert vx_y == 0.0 and vy_y == 0.0, f"Must zero translation when passenger data invalid during final_xy_reached, got {(vx_y, vy_y, wz_y)}"
    assert wz_y == pytest.approx(-0.30, abs=1e-3)
    assert r_y == "ESCORT_FINAL_YAW_ALIGN_PASS"

    # Pure translation command with no yaw when passenger data absent -> full stop (0, 0, 0)
    guard_yaw.update_cmd_vel(0.20, 0.12, 0.0, now_mono=t + 0.04)
    vx_t, vy_t, wz_t, r_t = guard_yaw.process_velocity(now_mono=t + 0.05)
    assert (vx_t, vy_t, wz_t) == (0.0, 0.0, 0.0)
    assert r_t == "FINAL_ALIGN_TRANSLATION_BLOCKED_NO_PASSENGER"

    # --- Part C: camera_ready=True, final_xy_reached=True, valid fresh passenger obs present ---
    # Preserves full bounded translation + yaw adjustment at goal!
    guard_ok = VelocityGuard(limits=limits)
    guard_ok.update_scan_sectors(2.0, 2.0, now_mono=t)
    guard_ok.update_session_state(_make_vg_session(1, 0, final_xy=True, obs_fresh=True, depth_proven=True, position_valid=True), now_mono=t)
    guard_ok.update_observation(_make_vg_obs(1, 0, camera_ready=True, depth_valid=True, pos_valid=True), now_mono=t)
    guard_ok.update_cmd_vel(0.08, 0.05, 0.22, now_mono=t + 0.01)
    vx_ok, vy_ok, wz_ok, r_ok = guard_ok.process_velocity(now_mono=t + 0.02)
    assert r_ok == "ESCORT_FINAL_YAW_ALIGN_PASS"
    assert vx_ok == pytest.approx(0.08, abs=1e-3)
    assert vy_ok == pytest.approx(0.05, abs=1e-3)
    assert wz_ok == pytest.approx(0.22, abs=1e-3)
