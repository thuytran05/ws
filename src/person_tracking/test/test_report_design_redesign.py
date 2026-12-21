"""Comprehensive redesign and regression tests for Airport Escort Robot (Đồ án II).

Covers all 33 test cases required by the report design:
- Cases 01–05: Passenger selection without bounding-box area fallback.
- Cases 06–15: Shoulder-based lateral offset & 4-keypoint shrunk torso polygon depth.
- Cases 16–27: Motion regulation (VelocityGuard hysteresis, predictive FOV, loss/recovery, VelocityWatchdog).
- Cases 28–32: Voice interaction (22_10_c7 real catalog), Nav2 goal/feedback, replace, cancel, Voice+Tracking integration.
- Extra checks: Nav2LocalizationGateNode (real-robot AMCL startup gate) & DebugOverlay rendering.
"""

import json
import math
import threading
import time
from pathlib import Path
from typing import List, Optional

import numpy as np
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster

from person_tracking.debug_visualization import DebugOverlayContext, DebugVisualizer
from person_tracking.multi_person_tracker import MultiPersonObservation, MultiPersonTracker, PersonDetection
from person_tracking.nav2_localization_gate_node import Nav2LocalizationGateNode
from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState
from person_tracking.source_adapters import DataQuality, LiveAstraAdapter, ObservationFrame, SourceMode
from person_tracking.tracking_manager_node import TrackingManagerNode
from person_tracking.velocity_guard import GuardLimits, VelocityGuard
from person_tracking.velocity_guard_node import VelocityGuardNode
from person_tracking.velocity_watchdog import VelocityWatchdog, WatchdogLimits


PLACES_REAL_PATH = "/home/ws/src/airport_robot_voice/config/places.json"
INTENTS_PATH = "/home/ws/src/airport_robot_voice/config/intents.json"


# ==============================================================================
# HELPERS
# ==============================================================================

def _make_keypoints(
    ls=(270.0, 150.0, 0.95),
    rs=(370.0, 150.0, 0.95),
    lh=(275.0, 290.0, 0.95),
    rh=(365.0, 290.0, 0.95),
    hand_raised: bool = False,
) -> List[List[float]]:
    cx = 0.5 * (ls[0] + rs[0])
    cy = 0.5 * (ls[1] + lh[1])
    kps = [[cx, cy, 0.90] for _ in range(17)]
    kps[0] = [cx, max(10.0, ls[1] - 40.0), 0.95]
    kps[5] = [float(ls[0]), float(ls[1]), float(ls[2])]
    kps[6] = [float(rs[0]), float(rs[1]), float(rs[2])]
    kps[11] = [float(lh[0]), float(lh[1]), float(lh[2])]
    kps[12] = [float(rh[0]), float(rh[1]), float(rh[2])]
    if hand_raised:
        kps[9] = [ls[0] - 10.0, max(5.0, ls[1] - 60.0), 0.95]
        kps[10] = [rs[0] + 10.0, ls[1] + 90.0, 0.90]
    else:
        kps[9] = [ls[0] - 10.0, ls[1] + 90.0, 0.90]
        kps[10] = [rs[0] + 10.0, ls[1] + 90.0, 0.90]
    return kps


def _make_lock_candidate(
    track_id: int,
    hand_raised: bool = True,
    depth_m: Optional[float] = 1.60,
    depth_valid: bool = True,
    offset_x_norm: Optional[float] = 0.0,
    position_valid: bool = True,
    bbox_xyxy: Optional[List[float]] = None,
    is_ambiguous: bool = False,
) -> dict:
    return {
        "track_id": track_id,
        "is_confirmed": True,
        "is_ambiguous": is_ambiguous,
        "confidence": 0.94,
        "bbox_xyxy": bbox_xyxy or [220.0, 80.0, 420.0, 420.0],
        "torso_depth_m": depth_m,
        "depth_valid": depth_valid,
        "center_offset_x_norm": offset_x_norm,
        "position_valid": position_valid,
        "near_edge": False,
        "keypoints": _make_keypoints(hand_raised=hand_raised),
    }


def _make_camera_info(w: int = 640, h: int = 480, fx: float = 525.0) -> CameraInfo:
    info = CameraInfo()
    info.width = w
    info.height = h
    info.k = [fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0]
    return info


def _make_obs_frame(
    depth: Optional[np.ndarray],
    data_quality: str = DataQuality.VALID_RGBD.value,
    w: int = 640,
    h: int = 480,
) -> ObservationFrame:
    return ObservationFrame(
        rgb=np.zeros((h, w, 3), dtype=np.uint8),
        depth=depth,
        depth_raw=None,
        camera_info=_make_camera_info(w=w, h=h),
        stamp_sec=10,
        stamp_nanosec=0,
        receive_monotonic=100.0,
        frame_id="camera_color_optical_frame",
        source_mode=SourceMode.LIVE_ASTRA.value,
        data_quality=data_quality,
    )


def _new_mock_tracker(**kwargs) -> MultiPersonTracker:
    tracker = MultiPersonTracker.__new__(MultiPersonTracker)
    tracker.edge_margin_ratio = kwargs.get("edge_margin_ratio", 0.08)
    tracker.min_depth_m = kwargs.get("min_depth_m", 0.6)
    tracker.max_depth_m = kwargs.get("max_depth_m", 5.0)
    tracker.keypoint_conf_threshold = kwargs.get("keypoint_conf_threshold", 0.35)
    tracker.torso_shrink_ratio = kwargs.get("torso_shrink_ratio", 0.20)
    tracker.min_shoulder_span_px = kwargs.get("min_shoulder_span_px", 8.0)
    tracker.min_torso_area_px2 = kwargs.get("min_torso_area_px2", 100.0)
    tracker.device = "cpu"
    tracker.previous_track_ids = set()
    tracker.total_processed_frames = 0
    tracker.mount_tf = None
    tracker.geometry = None
    tracker.mock_backend_candidates = []
    return tracker


def _feed_frames(manager: PassengerLockManager, candidates: List[dict], count: int = 17, step: float = 0.1, source_id: str = "src-1"):
    snap = None
    for i in range(count):
        t = round(i * step, 3)
        sec = int(t)
        nsec = int(round((t - sec) * 1e9))
        payload = {
            "source_session_id": source_id,
            "candidates": candidates,
            "stamp": {"sec": sec, "nanosec": nsec},
        }
        snap = manager.process_observation(payload, current_time_sec=t)
    return snap


def _make_guard_session(
    dist_m: Optional[float] = 1.5,
    depth_proven: bool = True,
    position_valid: bool = True,
    obs_fresh: bool = True,
    state: str = "NAVIGATING",
    track_id: int = 1,
    session_id: str = "sess-1",
    source_session_id: str = "src-1",
) -> dict:
    return {
        "schema_version": "1.0",
        "stamp": {"sec": 1, "nanosec": 0},
        "state": state,
        "locked": state in ("NAVIGATING", "LOCKED_WAIT_DESTINATION", "WAITING_FOR_PASSENGER"),
        "session_id": session_id,
        "person_track_id": track_id,
        "person_distance_m": dist_m,
        "depth_proven": depth_proven,
        "position_valid": position_valid,
        "obs_fresh": obs_fresh,
        "source_session_id": source_session_id,
        "goal_attempt_id": "attempt-1",
        "mission_id": "mission-1",
    }


def _make_guard_obs(
    track_id: int = 1,
    depth_m: Optional[float] = 1.5,
    depth_valid: bool = True,
    offset_x_norm: Optional[float] = 0.0,
    position_valid: bool = True,
    near_edge: bool = False,
    stamp_sec: int = 1,
    stamp_nanosec: int = 0,
    source_session_id: str = "src-1",
) -> dict:
    return {
        "schema_version": "1.0",
        "stamp": {"sec": stamp_sec, "nanosec": stamp_nanosec},
        "source_session_id": source_session_id,
        "candidates": [
            {
                "track_id": track_id,
                "is_confirmed": True,
                "is_ambiguous": False,
                "torso_depth_m": depth_m,
                "depth_valid": depth_valid,
                "center_offset_x_norm": offset_x_norm,
                "position_valid": position_valid,
                "near_edge": near_edge,
            }
        ],
    }


def _wait_until(pred, timeout: float = 4.0, step: float = 0.02) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(step)
    return bool(pred())


# ==============================================================================
# PART 1: PASSENGER SELECTION (CASES 1 - 5)
# ==============================================================================

def test_case01_single_person_hand_raise_valid_depth_locks():
    """Case 1: Single hand-raising candidate with valid depth & position locks cleanly."""
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    c1 = _make_lock_candidate(track_id=11, hand_raised=True, depth_m=1.65, depth_valid=True, offset_x_norm=0.05)
    snap = _feed_frames(mgr, [c1], count=17)

    assert mgr.locked is True
    assert mgr.state == TrackingState.LOCKED_WAIT_DESTINATION
    assert mgr.locked_track_id == 11
    assert snap.person_distance_m == pytest.approx(1.65, abs=1e-3)
    assert snap.depth_proven is True
    assert snap.position_valid is True


def test_case02_single_person_hand_raise_missing_depth_waits_idle():
    """Case 2: Single hand-raising candidate without valid depth MUST NOT lock."""
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    c_no_depth = _make_lock_candidate(track_id=12, hand_raised=True, depth_m=None, depth_valid=False)
    snap = _feed_frames(mgr, [c_no_depth], count=18)

    assert mgr.locked is False
    assert mgr.state == TrackingState.IDLE
    assert snap.reason_code == "LOCK_WAIT_VALID_DEPTH"

    # Also verify missing lateral position blocks single-candidate lock
    mgr2 = PassengerLockManager(gesture_hold_time_sec=1.5)
    c_no_pos = _make_lock_candidate(track_id=13, hand_raised=True, depth_m=1.5, depth_valid=True, offset_x_norm=None, position_valid=False)
    snap2 = _feed_frames(mgr2, [c_no_pos], count=18)
    assert mgr2.locked is False
    assert mgr2.state == TrackingState.IDLE
    assert snap2.reason_code == "LOCK_WAIT_VALID_POSITION"


def test_case03_two_people_hand_raise_valid_depth_selects_nearest():
    """Case 3: Two simultaneous hand-raising candidates with valid depth -> nearest wins."""
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    c_far = _make_lock_candidate(track_id=21, hand_raised=True, depth_m=2.30, depth_valid=True, bbox_xyxy=[20.0, 40.0, 320.0, 460.0])
    c_near = _make_lock_candidate(track_id=22, hand_raised=True, depth_m=1.35, depth_valid=True, bbox_xyxy=[400.0, 120.0, 520.0, 380.0])
    snap = _feed_frames(mgr, [c_far, c_near], count=17)

    assert mgr.locked is True
    assert mgr.locked_track_id == 22  # Selected by depth (1.35m < 2.30m), NOT larger bbox!
    assert snap.person_distance_m == pytest.approx(1.35, abs=1e-3)


def test_case04_multiple_hand_raise_insufficient_depth_no_bbox_fallback():
    """Case 4: Multiple hand-raising candidates without sufficient depth -> stays IDLE even with >30% bbox area difference."""
    # Subcase A: Neither has valid depth, track 31 has 4x larger bbox area than track 32
    mgr_a = PassengerLockManager(gesture_hold_time_sec=1.5)
    c_huge_box = _make_lock_candidate(track_id=31, hand_raised=True, depth_m=None, depth_valid=False, bbox_xyxy=[20.0, 20.0, 320.0, 460.0])
    c_small_box = _make_lock_candidate(track_id=32, hand_raised=True, depth_m=None, depth_valid=False, bbox_xyxy=[450.0, 180.0, 550.0, 360.0])
    snap_a = _feed_frames(mgr_a, [c_huge_box, c_small_box], count=18)

    assert mgr_a.locked is False, "BBox area fallback must be completely removed!"
    assert mgr_a.state == TrackingState.IDLE
    assert snap_a.reason_code == "AMBIGUOUS_GESTURE"

    # Subcase B: One has valid depth, second lacks depth -> cannot prove nearest -> stays IDLE
    mgr_b = PassengerLockManager(gesture_hold_time_sec=1.5)
    c_with_depth = _make_lock_candidate(track_id=33, hand_raised=True, depth_m=1.80, depth_valid=True, bbox_xyxy=[50.0, 80.0, 200.0, 400.0])
    c_without_depth = _make_lock_candidate(track_id=34, hand_raised=True, depth_m=None, depth_valid=False, bbox_xyxy=[350.0, 80.0, 500.0, 400.0])
    snap_b = _feed_frames(mgr_b, [c_with_depth, c_without_depth], count=18)

    assert mgr_b.locked is False
    assert mgr_b.state == TrackingState.IDLE
    assert snap_b.reason_code == "AMBIGUOUS_GESTURE"


def test_case05_ambiguous_or_occluded_candidate_rejected():
    """Case 5: Occluded/ambiguous candidate is rejected even with valid depth and held gesture."""
    mgr = PassengerLockManager(gesture_hold_time_sec=1.5)
    c_ambig = _make_lock_candidate(track_id=41, hand_raised=True, depth_m=1.40, depth_valid=True, is_ambiguous=True)
    snap = _feed_frames(mgr, [c_ambig], count=18)

    assert mgr.locked is False
    assert mgr.state == TrackingState.IDLE
    assert snap.reason_code == "AMBIGUOUS_CANDIDATE"


# ==============================================================================
# PART 2: POSITION & DEPTH ESTIMATION (CASES 6 - 15)
# ==============================================================================

def test_case06_07_08_shoulder_lateral_offset_center_left_right():
    """Cases 6, 7, 8: Center (e=0), Left (e<0), Right (e>0) from COCO shoulders (5, 6)."""
    tracker = _new_mock_tracker()
    w, h = 640, 480

    # Case 6: Center (u_c = 320 -> e = 0.0)
    kps_c = _make_keypoints(ls=(270, 150, 0.95), rs=(370, 150, 0.95))
    e_c, mid_c, ok_c, err_c = tracker._compute_shoulder_lateral_offset(kps_c, [240, 80, 400, 420], h, w)
    assert ok_c is True and err_c == ""
    assert mid_c == pytest.approx([320.0, 150.0], abs=1e-4)
    assert e_c == pytest.approx(0.0, abs=1e-4)

    # Case 7: Left (u_c = 160 -> e = -0.5)
    kps_l = _make_keypoints(ls=(110, 150, 0.95), rs=(210, 150, 0.95))
    e_l, mid_l, ok_l, _ = tracker._compute_shoulder_lateral_offset(kps_l, [80, 80, 240, 420], h, w)
    assert ok_l is True
    assert mid_l[0] == pytest.approx(160.0, abs=1e-4)
    assert e_l == pytest.approx(-0.5, abs=1e-4)

    # Case 8: Right (u_c = 480 -> e = +0.5)
    kps_r = _make_keypoints(ls=(430, 150, 0.95), rs=(530, 150, 0.95))
    e_r, mid_r, ok_r, _ = tracker._compute_shoulder_lateral_offset(kps_r, [400, 80, 560, 420], h, w)
    assert ok_r is True
    assert mid_r[0] == pytest.approx(480.0, abs=1e-4)
    assert e_r == pytest.approx(0.5, abs=1e-4)


def test_case09_hand_raise_asymmetric_bbox_leaves_shoulder_offset_stable():
    """Case 9: Raising arm widens bbox asymmetrically, but shoulder midpoint u_c and e remain stable."""
    tracker = _new_mock_tracker()
    depth = np.full((480, 640), 1.70, dtype=np.float32)
    frame = _make_obs_frame(depth)

    kps_neutral = _make_keypoints(ls=(270, 150, 0.95), rs=(370, 150, 0.95), hand_raised=False)
    kps_raised = _make_keypoints(ls=(270, 150, 0.95), rs=(370, 150, 0.95), hand_raised=True)
    # Arm stretched far right -> bbox x2 expands by +120px (would shift bbox center by +60px -> +0.1875)
    kps_raised[10] = [505.0, 95.0, 0.95]

    det_neutral = tracker._build_person_detection(
        obs_frame=frame, box=[240.0, 80.0, 400.0, 420.0], conf=0.95,
        kp_list=kps_neutral, track_id=1, is_confirmed=True, is_ambiguous=False, h=480, w=640,
    )
    det_raised = tracker._build_person_detection(
        obs_frame=frame, box=[240.0, 50.0, 520.0, 420.0], conf=0.95,
        kp_list=kps_raised, track_id=1, is_confirmed=True, is_ambiguous=False, h=480, w=640,
    )

    assert det_neutral.position_valid is True and det_raised.position_valid is True
    assert det_neutral.center_offset_x_norm == pytest.approx(0.0, abs=1e-4)
    assert det_raised.center_offset_x_norm == pytest.approx(0.0, abs=1e-4)
    assert abs(det_raised.center_offset_x_norm - det_neutral.center_offset_x_norm) < 1e-6


def test_case10_low_shoulder_confidence_no_bbox_fallback_no_zero_substitution():
    """Case 10: Low shoulder confidence returns position_valid=False and center_offset_x_norm=None (never 0.0)."""
    tracker = _new_mock_tracker()
    depth = np.full((480, 640), 1.70, dtype=np.float32)
    frame = _make_obs_frame(depth)

    kps_low_ls = _make_keypoints(ls=(120, 150, 0.10), rs=(220, 150, 0.95))
    det = tracker._build_person_detection(
        obs_frame=frame, box=[90.0, 80.0, 250.0, 420.0], conf=0.92,
        kp_list=kps_low_ls, track_id=2, is_confirmed=True, is_ambiguous=False, h=480, w=640,
    )
    assert det.position_valid is False
    assert det.center_offset_x_norm is None
    assert det.shoulder_midpoint_px is None
    assert "LEFT_SHOULDER_LOW_CONFIDENCE" in det.position_error


def test_case11_missing_hip_invalidates_torso_depth():
    """Case 11: Missing/low-confidence hip keypoint prevents torso polygon construction -> depth_valid=False."""
    tracker = _new_mock_tracker()
    depth = np.full((480, 640), 1.70, dtype=np.float32)
    frame = _make_obs_frame(depth)

    kps_no_hip = _make_keypoints(ls=(270, 150, 0.95), rs=(370, 150, 0.95), lh=(275, 290, 0.05), rh=(365, 290, 0.95))
    det = tracker._build_person_detection(
        obs_frame=frame, box=[240.0, 80.0, 400.0, 420.0], conf=0.92,
        kp_list=kps_no_hip, track_id=3, is_confirmed=True, is_ambiguous=False, h=480, w=640,
    )
    # Shoulders are still valid, but torso depth MUST be invalid
    assert det.position_valid is True
    assert det.depth_valid is False
    assert det.torso_depth_m is None
    assert det.torso_polygon_px is None
    assert "TORSO_LEFT_HIP_LOW_CONFIDENCE" in det.depth_error


def test_case12_outlier_depth_pixels_in_torso_polygon_and_shrink_exclusion():
    """Case 12: Median resists small outlier fraction; MAD > 0.25m rejects noisy split; shrink excludes border background."""
    tracker = _new_mock_tracker(torso_shrink_ratio=0.20)
    kps = _make_keypoints(ls=(250, 145, 0.95), rs=(350, 145, 0.95), lh=(250, 295, 0.95), rh=(350, 295, 0.95))
    # Raw torso x in [250..350], y in [145..295]; 20%-shrunk polygon is x in [260..340], y in [160..280]

    # (a) Border background at 4.5m outside shrunk polygon + 10% outlier inside -> median remains 1.60m, valid=True
    d_clean_with_border = np.full((480, 640), 4.50, dtype=np.float32)
    d_clean_with_border[159:282, 259:342] = 1.60
    d_clean_with_border[160:172, 260:340] = 4.20  # ~10% outlier strip inside shrunk polygon
    med_a, ok_a, _, err_a, ratio_a, mad_a = tracker._measure_torso_depth_detailed(
        _make_obs_frame(d_clean_with_border), [200, 100, 400, 400], kps, 480, 640
    )
    assert ok_a is True and err_a == ""
    assert med_a == pytest.approx(1.60, abs=1e-3)
    assert mad_a <= 0.25

    # (b) High-dispersion outlier contamination (40% 1.20m, 20% 2.00m, 40% 2.80m -> MAD = 0.80m > 0.25m) -> rejected
    d_bimodal = np.full((480, 640), 2.00, dtype=np.float32)
    d_bimodal[155:208, 250:355] = 1.20
    d_bimodal[233:290, 250:355] = 2.80
    med_b, ok_b, _, err_b, _, mad_b = tracker._measure_torso_depth_detailed(
        _make_obs_frame(d_bimodal), [200, 100, 400, 400], kps, 480, 640
    )
    assert ok_b is False
    assert med_b is None
    assert err_b == "HIGH_DEPTH_MAD"
    assert mad_b > 0.25


def test_case13_invalid_depth_image_rejected():
    """Case 13: All-zero, all-NaN, all-Inf, out-of-range, or None depth images are rejected."""
    tracker = _new_mock_tracker(min_depth_m=0.6, max_depth_m=5.0)
    kps = _make_keypoints()
    box = [220.0, 80.0, 420.0, 420.0]

    for bad_depth in (
        None,
        np.zeros((480, 640), dtype=np.float32),
        np.full((480, 640), np.nan, dtype=np.float32),
        np.full((480, 640), np.inf, dtype=np.float32),
        np.full((480, 640), 0.35, dtype=np.float32),
        np.full((480, 640), 6.20, dtype=np.float32),
    ):
        med, ok = tracker._measure_torso_depth(_make_obs_frame(bad_depth), box, kps, 480, 640)
        assert ok is False
        assert med is None


def test_case14_torso_region_exceeding_image_bounds_rejected():
    """Case 14: Shoulder or hip keypoint outside image frame is rejected with OUT_OF_FRAME."""
    tracker = _new_mock_tracker()
    depth = np.full((480, 640), 1.60, dtype=np.float32)
    frame = _make_obs_frame(depth)

    # Hip beyond bottom border (y=495 >= 480)
    kps_oob_hip = _make_keypoints(ls=(270, 320, 0.95), rs=(370, 320, 0.95), lh=(275, 495, 0.95), rh=(365, 495, 0.95))
    med, ok, poly, err, _, _ = tracker._measure_torso_depth_detailed(frame, [240, 260, 400, 480], kps_oob_hip, 480, 640)
    assert ok is False
    assert med is None
    assert poly is None
    assert "OUT_OF_FRAME" in err

    # Shoulder beyond left border (x=-8 < 0)
    kps_oob_sh = _make_keypoints(ls=(-8, 150, 0.95), rs=(80, 150, 0.95), lh=(5, 290, 0.95), rh=(75, 290, 0.95))
    e, mid, pos_ok, pos_err = tracker._compute_shoulder_lateral_offset(kps_oob_sh, [0, 80, 110, 420], 480, 640)
    assert pos_ok is False
    assert e is None
    assert mid is None
    assert "OUT_OF_FRAME" in pos_err


def test_case15_unsynced_or_unverified_rgbd_alignment_handling():
    """Case 15: Unsynced RGB-D & strict UNVERIFIED_ALIGNMENT fail depth_valid; operator_accepted passes when clean."""
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    depth_u16 = np.full((480, 640), 1600, dtype=np.uint16)
    info = _make_camera_info()
    tracker = _new_mock_tracker()
    kps = _make_keypoints()

    # (a) Unsynced RGB and depth (200ms > 60ms slop) -> RGB_ONLY (depth dropped) -> depth_valid=False
    ad_op = LiveAstraAdapter(sync_slop_sec=0.06, require_hardware_alignment_proof=True, alignment_policy="operator_accepted")
    f_unsync = ad_op.process_messages(
        rgb_img=rgb, rgb_header_stamp=(100, 0), rgb_frame_id="cam",
        depth_img=depth_u16, depth_header_stamp=(100, 200_000_000), depth_frame_id="cam",
        depth_encoding="16UC1", camera_info=info, current_time_sec=100.0,
    )
    assert f_unsync.data_quality == DataQuality.RGB_ONLY.value
    assert f_unsync.has_depth is False
    med_u, ok_u = tracker._measure_torso_depth(f_unsync, [220, 80, 420, 420], kps, 480, 640)
    assert ok_u is False and med_u is None

    # (b) Synced but strict policy -> UNVERIFIED_ALIGNMENT -> depth_valid=False
    ad_strict = LiveAstraAdapter(sync_slop_sec=0.06, require_hardware_alignment_proof=True, alignment_policy="strict")
    f_strict = ad_strict.process_messages(
        rgb_img=rgb, rgb_header_stamp=(101, 0), rgb_frame_id="cam",
        depth_img=depth_u16, depth_header_stamp=(101, 10_000_000), depth_frame_id="cam",
        depth_encoding="16UC1", camera_info=info, current_time_sec=101.0,
    )
    assert f_strict.data_quality == DataQuality.UNVERIFIED_ALIGNMENT.value
    med_s, ok_s = tracker._measure_torso_depth(f_strict, [220, 80, 420, 420], kps, 480, 640)
    assert ok_s is False
    assert med_s == pytest.approx(1.60, abs=1e-2)

    # (c) Synced + operator_accepted -> OPERATOR_ACCEPTED_ALIGNMENT -> depth_valid=True
    f_op = ad_op.process_messages(
        rgb_img=rgb, rgb_header_stamp=(102, 0), rgb_frame_id="cam",
        depth_img=depth_u16, depth_header_stamp=(102, 10_000_000), depth_frame_id="cam",
        depth_encoding="16UC1", camera_info=info, current_time_sec=102.0,
    )
    assert f_op.data_quality == DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value
    med_op, ok_op = tracker._measure_torso_depth(f_op, [220, 80, 420, 420], kps, 480, 640)
    assert ok_op is True
    assert med_op == pytest.approx(1.60, abs=1e-2)


# ==============================================================================
# PART 3: MOTION CONTROL & WATCHDOG (CASES 16 - 27)
# ==============================================================================

def test_case16_17_18_19_20_distance_modulation_and_hysteresis():
    """Cases 16-20: <2.0m pass, 2.25m half-speed, 2.5m stop+latch, 2.3m stay latched, 2.2m resume."""
    guard = VelocityGuard()
    t = 100.0

    # Case 16: d = 1.60m (< 2.0m) -> full Nav2 linear velocity
    guard.update_session_state(_make_guard_session(dist_m=1.60), now_mono=t)
    guard.update_observation(_make_guard_obs(depth_m=1.60, stamp_sec=1, stamp_nanosec=0), now_mono=t)
    guard.update_cmd_vel(0.40, 0.0, 0.05, now_mono=t + 0.01)
    vx16, _, wz16, r16 = guard.process_velocity(now_mono=t + 0.02)
    assert r16 == "ESCORT_VELOCITY_PASS"
    assert vx16 == pytest.approx(0.40, abs=1e-3)
    assert wz16 == pytest.approx(0.05, abs=1e-3)

    # Case 17: d = 2.25m -> 50% linear speed (0.20 m/s)
    guard.update_session_state(_make_guard_session(dist_m=2.25), now_mono=t + 0.05)
    guard.update_observation(_make_guard_obs(depth_m=2.25, stamp_sec=1, stamp_nanosec=50_000_000), now_mono=t + 0.05)
    guard.update_cmd_vel(0.40, 0.0, 0.05, now_mono=t + 0.06)
    vx17, _, _, r17 = guard.process_velocity(now_mono=t + 0.07)
    assert r17 == "ESCORT_VELOCITY_PASS"
    assert vx17 == pytest.approx(0.20, abs=1e-3)

    # Case 18: d = 2.50m -> complete stop & hysteresis latch
    guard.update_session_state(_make_guard_session(dist_m=2.50), now_mono=t + 0.10)
    guard.update_observation(_make_guard_obs(depth_m=2.50, stamp_sec=1, stamp_nanosec=100_000_000), now_mono=t + 0.10)
    guard.update_cmd_vel(0.40, 0.0, 0.15, now_mono=t + 0.11)
    vx18, vy18, wz18, r18 = guard.process_velocity(now_mono=t + 0.12)
    assert (vx18, vy18, wz18) == (0.0, 0.0, 0.0)
    assert r18 == "DISTANCE_EXCEEDED_STOP"
    assert guard.distance_stop_latched is True

    # Case 19: d = 2.30m after latch -> MUST remain stopped
    guard.update_session_state(_make_guard_session(dist_m=2.30), now_mono=t + 0.15)
    guard.update_observation(_make_guard_obs(depth_m=2.30, stamp_sec=1, stamp_nanosec=150_000_000), now_mono=t + 0.15)
    guard.update_cmd_vel(0.40, 0.0, 0.15, now_mono=t + 0.16)
    vx19, vy19, wz19, r19 = guard.process_velocity(now_mono=t + 0.17)
    assert (vx19, vy19, wz19) == (0.0, 0.0, 0.0)
    assert r19 == "DISTANCE_STOP_LATCHED"
    assert guard.distance_stop_latched is True

    # Case 20: d = 2.20m -> unlatches and resumes motion
    guard.update_session_state(_make_guard_session(dist_m=2.20), now_mono=t + 0.20)
    guard.update_observation(_make_guard_obs(depth_m=2.20, stamp_sec=1, stamp_nanosec=200_000_000), now_mono=t + 0.20)
    guard.update_cmd_vel(0.40, 0.0, 0.05, now_mono=t + 0.21)
    vx20, _, _, r20 = guard.process_velocity(now_mono=t + 0.22)
    assert guard.distance_stop_latched is False
    assert r20 == "ESCORT_VELOCITY_PASS"
    assert vx20 == pytest.approx(0.40 * (1.0 - (2.20 - 2.0) / 0.5), abs=1e-3)


def test_case21_22_23_edge_turning_and_predictive_fov_wait():
    """Cases 21, 22, 23: Near-edge reduction, turning predictive selection, and infeasible predictive WAIT."""
    # Case 21: Passenger near image edge (non-predictive & predictive behavior)
    guard_edge = VelocityGuard(GuardLimits(predictive_fov_enabled=False))
    t = 100.0
    guard_edge.update_session_state(_make_guard_session(dist_m=1.5), now_mono=t)
    guard_edge.update_observation(_make_guard_obs(depth_m=1.5, offset_x_norm=0.78, near_edge=True, stamp_sec=1, stamp_nanosec=0), now_mono=t)
    guard_edge.update_cmd_vel(0.40, 0.0, 0.0, now_mono=t + 0.01)
    vx21, _, wz21, r21 = guard_edge.process_velocity(now_mono=t + 0.02)
    assert r21 == "ESCORT_VELOCITY_PASS"
    assert vx21 == pytest.approx(0.20, abs=1e-3)  # 50% near-edge speed reduction
    assert wz21 < 0.0  # CW trim toward passenger on right side of rear image

    # Case 22: Robot preparing to turn with predictive FOV enabled -> selects feasible twist keeping predicted offset <= limit
    guard_turn = VelocityGuard(GuardLimits(predictive_fov_enabled=True, predictive_fov_limit=0.88))
    guard_turn.update_session_state(_make_guard_session(dist_m=1.5), now_mono=t)
    guard_turn.update_observation(_make_guard_obs(depth_m=1.5, offset_x_norm=0.20, stamp_sec=1, stamp_nanosec=0), now_mono=t)
    guard_turn.update_cmd_vel(0.35, 0.0, 0.30, now_mono=t + 0.01)
    vx22, _, wz22, r22 = guard_turn.process_velocity(now_mono=t + 0.02)
    assert r22 in ("ESCORT_PREDICTIVE_PASS", "ESCORT_PREDICTIVE_SLOW")
    assert vx22 > 0.0
    assert guard_turn.last_predicted_max_offset <= guard_turn.limits.predictive_fov_limit + 1e-6

    # Case 23: No feasible velocity satisfies predictive FOV constraint -> stops with ESCORT_PREDICTIVE_FOV_WAIT
    guard_wait = VelocityGuard(GuardLimits(predictive_fov_enabled=True, predictive_fov_limit=0.88))
    guard_wait.update_session_state(_make_guard_session(dist_m=1.4), now_mono=t)
    # Passenger at right edge (0.92) while Nav2 demands pure in-place CCW turn (+0.35 rad/s) away from passenger
    guard_wait.update_observation(_make_guard_obs(depth_m=1.4, offset_x_norm=0.92, near_edge=True, stamp_sec=1, stamp_nanosec=0), now_mono=t)
    guard_wait.update_cmd_vel(0.0, 0.0, 0.35, now_mono=t + 0.01)
    vx23, vy23, wz23, r23 = guard_wait.process_velocity(now_mono=t + 0.02)
    assert (vx23, vy23, wz23) == (0.0, 0.0, 0.0)
    assert r23 == "ESCORT_PREDICTIVE_FOV_WAIT"


def test_case24_25_passenger_loss_invalid_skeleton_no_stale_reuse_and_recovery():
    """Cases 24 & 25: Observation loss / invalid shoulder or torso stops immediately without reusing stale d/e; valid return resumes."""
    guard = VelocityGuard()
    t = 100.0

    # Active valid escort
    guard.update_session_state(_make_guard_session(dist_m=1.5), now_mono=t)
    guard.update_observation(_make_guard_obs(depth_m=1.5, offset_x_norm=0.10, stamp_sec=1, stamp_nanosec=0), now_mono=t)
    guard.update_cmd_vel(0.35, 0.0, 0.0, now_mono=t + 0.01)
    vx0, _, _, r0 = guard.process_velocity(now_mono=t + 0.02)
    assert r0 == "ESCORT_VELOCITY_PASS" and vx0 == pytest.approx(0.35, abs=1e-3)

    # Case 24a: Same track ID persists, but shoulders become invalid (position_valid=False, offset=None)
    # MUST stop immediately and close gate (no stale offset reuse!)
    guard.update_observation(
        _make_guard_obs(depth_m=1.5, depth_valid=True, offset_x_norm=None, position_valid=False, stamp_sec=1, stamp_nanosec=50_000_000),
        now_mono=t + 0.05,
    )
    vx_bad_pos, vy_bad_pos, wz_bad_pos, r_bad_pos = guard.process_velocity(now_mono=t + 0.06)
    assert (vx_bad_pos, vy_bad_pos, wz_bad_pos) == (0.0, 0.0, 0.0)
    assert r_bad_pos == "INVALID_LATERAL_POSITION"
    assert guard.is_gate_open is False

    # Case 24b: Recovery requires BOTH valid observation AND fresh cmd_vel after gate reopens
    guard.update_observation(
        _make_guard_obs(depth_m=1.5, depth_valid=True, offset_x_norm=0.05, position_valid=True, stamp_sec=1, stamp_nanosec=100_000_000),
        now_mono=t + 0.10,
    )
    # Without fresh cmd_vel, buffered old command must NOT replay
    vx_buf, _, _, r_buf = guard.process_velocity(now_mono=t + 0.11)
    assert vx_buf == 0.0 and r_buf == "NO_CMD_VEL"

    # Fresh cmd_vel arrives -> resumes cleanly
    guard.update_cmd_vel(0.30, 0.0, 0.0, now_mono=t + 0.12)
    vx_rec, _, _, r_rec = guard.process_velocity(now_mono=t + 0.13)
    assert r_rec == "ESCORT_VELOCITY_PASS" and vx_rec == pytest.approx(0.30, abs=1e-3)

    # Case 24c: Same track ID persists, but torso depth becomes invalid (depth_valid=False)
    guard.update_observation(
        _make_guard_obs(depth_m=None, depth_valid=False, offset_x_norm=0.05, position_valid=True, stamp_sec=1, stamp_nanosec=150_000_000),
        now_mono=t + 0.15,
    )
    vx_bad_d, _, _, r_bad_d = guard.process_velocity(now_mono=t + 0.16)
    assert vx_bad_d == 0.0 and r_bad_d == "DEGRADED_UNVERIFIED_DEPTH"

    # Case 25: Full FSM loss (>0.40s -> WAITING_FOR_PASSENGER) then passenger returns (<1.20s -> NAVIGATING)
    mgr = PassengerLockManager(gesture_hold_time_sec=1.0)
    c_up = _make_lock_candidate(track_id=7, hand_raised=True, depth_m=1.55, depth_valid=True)
    _feed_frames(mgr, [c_up], count=12, step=0.1, source_id="src-rec")
    assert mgr.locked is True
    ok_nav, _ = mgr.on_destination_accepted(mgr.session_id, "m-rec", "a-rec", current_time_sec=1.2)
    assert ok_nav is True and mgr.state == TrackingState.NAVIGATING

    # Lost for 0.50s -> WAITING_FOR_PASSENGER
    mgr.process_observation({"source_session_id": "src-rec", "candidates": [], "stamp": {"sec": 1, "nanosec": 700_000_000}}, current_time_sec=1.7)
    assert mgr.state == TrackingState.WAITING_FOR_PASSENGER

    # Same track 7 returns at 2.0s (loss 0.8s < 1.2s) with valid depth & position -> resumes NAVIGATING
    c_ret = _make_lock_candidate(track_id=7, hand_raised=False, depth_m=1.50, depth_valid=True, offset_x_norm=0.02)
    mgr.process_observation({"source_session_id": "src-rec", "candidates": [c_ret], "stamp": {"sec": 2, "nanosec": 0}}, current_time_sec=2.0)
    assert mgr.state == TrackingState.NAVIGATING
    assert mgr.reason_code == "PASSENGER_RETURNED_RESUMED"


def test_case26_27_velocity_watchdog_loss_recovery_and_nan():
    """Cases 26 & 27: Loss of Velocity Guard stream zeros within 0.15s; recovery does not replay stale cmd; NaN/Inf rejected."""
    wd = VelocityWatchdog(WatchdogLimits(timeout_sec=0.15, max_linear_x=0.50, max_angular_z=0.40))

    ok, _ = wd.update_cmd_vel(0.35, 0.0, 0.12, now_mono=10.0)
    assert ok is True
    vx, vy, wz, r = wd.process_velocity(now_mono=10.05)
    assert (vx, vy, wz) == (0.35, 0.0, 0.12) and r == "FORWARD_VALID"

    # Case 26: Stream lost (> 0.15s) -> active zero & cache purged
    vx_to, vy_to, wz_to, r_to = wd.process_velocity(now_mono=10.16)
    assert (vx_to, vy_to, wz_to) == (0.0, 0.0, 0.0)
    assert "TIMEOUT_EXCEEDED_ACTIVE_ZERO" in r_to
    assert wd.has_valid_command is False

    # Case 27: Remains zero until fresh command arrives (no replay), then forwards new command
    vx_still, _, _, _ = wd.process_velocity(now_mono=10.25)
    assert vx_still == 0.0
    ok_new, _ = wd.update_cmd_vel(0.18, 0.0, -0.05, now_mono=10.30)
    assert ok_new is True
    vx_rec, vy_rec, wz_rec, r_rec = wd.process_velocity(now_mono=10.32)
    assert (vx_rec, vy_rec, wz_rec) == (0.18, 0.0, -0.05) and r_rec == "FORWARD_VALID"

    # NaN / Inf safety rejection
    ok_nan, r_nan = wd.update_cmd_vel(float("nan"), 0.0, 0.0, now_mono=10.35)
    assert ok_nan is False and r_nan == "INVALID_NUMERIC_NAN_OR_INF"
    assert wd.process_velocity(now_mono=10.36)[:3] == (0.0, 0.0, 0.0)


# ==============================================================================
# PART 4: REGRESSION — VOICE, NAV2 ACTIONS, TRACKING INTEGRATION (CASES 28 - 32)
# ==============================================================================

def test_case28_vietnamese_voice_nlu_real_catalog_22_10_c7():
    """Case 28: Voice NLU correctly handles Vietnamese commands on real-map places.json (22_10_c7)."""
    from airport_robot_voice.nlu import NluEngine

    nlu = NluEngine(intents_file=INTENTS_PATH, places_file=PLACES_REAL_PATH)

    r_nav = nlu.process("Dẫn tôi đến cổng B1")
    assert r_nav["action"] == "navigate" and r_nav["target"] == "gate_b1" and r_nav["is_valid_target"] is True

    r_tone_only = nlu.process("đưa tôi đên quây thông tin")
    assert r_tone_only["action"] == "navigate" and r_tone_only["target"] == "info_desk" and r_tone_only["is_valid_target"] is True

    # Sau khi bỏ bộ từ vựng ASCII riêng, câu không dấu hoàn toàn không có từ khóa khớp đủ ngưỡng -> unknown
    r_nodiac = nlu.process("dua toi den quay thong tin")
    assert r_nodiac["intent"] == "unknown" and r_nodiac["action"] is None and r_nodiac["is_valid_target"] is False

    r_rep = nlu.process("Đổi điểm đến sang cổng B2")
    assert r_rep["action"] in ("replace", "navigate") and r_rep["target"] == "gate_b2"

    r_cancel = nlu.process("Hủy chuyến đi")
    assert r_cancel["action"] == "cancel"

    r_pause = nlu.process("Dừng lại một chút")
    assert r_pause["action"] == "pause"

    r_resume = nlu.process("Tiếp tục đi")
    assert r_resume["action"] == "resume"

    r_neg = nlu.process("Không đi đến cổng B1 nữa")
    assert r_neg["action"] != "navigate"


class _MockNav2Server(Node):
    """Minimal controllable NavigateToPose ActionServer for cases 29-32."""

    def __init__(self, action_name: str):
        super().__init__(f"mock_nav2_{action_name.strip('/').replace('/', '_')}")
        self.cbg = ReentrantCallbackGroup()
        self.received_goals = []
        self.received_cancels = []
        self.auto_succeed_sec: Optional[float] = 0.25
        self._server = ActionServer(
            self,
            NavigateToPose,
            action_name,
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cbg,
        )

    def _goal_cb(self, goal_req):
        self.received_goals.append(goal_req)
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        self.received_cancels.append(goal_handle)
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        t0 = time.monotonic()
        fb = NavigateToPose.Feedback()
        fb.distance_remaining = 3.5
        goal_handle.publish_feedback(fb)
        while goal_handle.is_active and (time.monotonic() - t0 < 6.0):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return NavigateToPose.Result()
            if self.auto_succeed_sec is not None and (time.monotonic() - t0) >= self.auto_succeed_sec:
                goal_handle.succeed()
                return NavigateToPose.Result()
            time.sleep(0.02)
        if goal_handle.is_active:
            goal_handle.canceled()
        return NavigateToPose.Result()


def test_case29_30_31_nav_goal_feedback_replace_and_cancel():
    """Cases 29, 30, 31: Send goal + Nav2 feedback/SUCCEEDED, destination replace, and trip cancel on real catalog."""
    from airport_robot_voice.nav_command_node import MissionState, NavCommandNode

    rclpy.init()
    action_name = "/test_redesign_nav2_29_31"
    server = _MockNav2Server(action_name)
    nav = NavCommandNode()
    nav.enable_escort = False
    nav.nav_action_name = action_name
    nav.nav_client = ActionClient(nav, NavigateToPose, action_name, callback_group=server.cbg)

    feedbacks = []
    orig_fb = nav.publish_feedback
    def _cap_fb(event, status, message=""):
        orig_fb(event, status, message)
        feedbacks.append({"event": event, "status": status, "message": message})
    nav.publish_feedback = _cap_fb

    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(server)
    ex.add_node(nav)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    try:
        # Case 29: Navigate to gate_b1 -> accepted -> SUCCEEDED
        server.auto_succeed_sec = 0.25
        nav.on_intent(String(data=json.dumps({"action": "navigate", "target_id": "gate_b1", "request_id": "r29"})))
        assert _wait_until(lambda: nav._pending_speech_id is not None)
        nav.on_tts_ack(String(data=json.dumps({"speech_id": nav._pending_speech_id, "status": "COMPLETED"})))
        assert _wait_until(lambda: len(server.received_goals) == 1)
        assert _wait_until(lambda: nav.state == MissionState.IDLE and any(a.terminal_status == GoalStatus.STATUS_SUCCEEDED for a in nav._attempts.values()))
        assert any(f["status"] == "SUCCEEDED" or "succeeded" in str(f["event"]).lower() or "arrived" in str(f["event"]).lower() for f in feedbacks)

        # Case 30: Replace destination gate_b1 -> info_desk while navigating
        server.auto_succeed_sec = None  # Hold goal 1 active so replace cancels it
        nav.on_intent(String(data=json.dumps({"action": "navigate", "target_id": "gate_b1", "request_id": "r30a"})))
        assert _wait_until(lambda: nav._pending_speech_id is not None)
        nav.on_tts_ack(String(data=json.dumps({"speech_id": nav._pending_speech_id, "status": "COMPLETED"})))
        assert _wait_until(lambda: nav.state == MissionState.NAVIGATING and len(server.received_goals) == 2)

        server.auto_succeed_sec = 0.25
        nav.on_intent(String(data=json.dumps({"action": "replace", "target_id": "info_desk", "request_id": "r30b"})))
        assert _wait_until(lambda: len(server.received_cancels) >= 1)
        assert _wait_until(lambda: nav._pending_speech_id is not None or len(server.received_goals) == 3)
        if nav._pending_speech_id is not None:
            nav.on_tts_ack(String(data=json.dumps({"speech_id": nav._pending_speech_id, "status": "COMPLETED"})))
        assert _wait_until(lambda: len(server.received_goals) == 3)
        assert _wait_until(lambda: nav.state == MissionState.IDLE)

        # Case 31: Cancel active trip to gate_b2 -> CANCELED -> IDLE
        server.auto_succeed_sec = None
        nav.on_intent(String(data=json.dumps({"action": "navigate", "target_id": "gate_b2", "request_id": "r31a"})))
        assert _wait_until(lambda: nav._pending_speech_id is not None)
        nav.on_tts_ack(String(data=json.dumps({"speech_id": nav._pending_speech_id, "status": "COMPLETED"})))
        assert _wait_until(lambda: nav.state == MissionState.NAVIGATING and len(server.received_goals) == 4)

        nav.on_intent(String(data=json.dumps({"action": "cancel", "request_id": "r31b"})))
        assert _wait_until(lambda: len(server.received_cancels) >= 2)
        assert _wait_until(lambda: nav.state == MissionState.IDLE)
    finally:
        ex.shutdown()
        nav.destroy_node()
        server.destroy_node()
        rclpy.shutdown()


def test_case32_voice_and_tracking_full_escort_integration():
    """Case 32: Real TrackingManagerNode + VelocityGuardNode + NavCommandNode(enable_escort=True) end-to-end."""
    from airport_robot_voice.nav_command_node import MissionState, NavCommandNode

    rclpy.init()
    action_name = "/test_redesign_escort_32"
    server = _MockNav2Server(action_name)
    server.auto_succeed_sec = None  # Keep active until abort
    tm = TrackingManagerNode()
    tm.manager.gesture_hold_time_sec = 0.08
    vg = VelocityGuardNode()
    nav = NavCommandNode()
    nav.enable_escort = True
    nav.nav_action_name = action_name
    nav.nav_client = ActionClient(nav, NavigateToPose, action_name, callback_group=server.cbg)

    probe = rclpy.create_node("escort_case32_probe")
    pub_obs = probe.create_publisher(String, "/tracking/observation", 10)
    pub_cmd_in = probe.create_publisher(Twist, "/tracking/cmd_vel_smoothed", 10)
    tl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

    sessions = []
    guarded_cmds = []
    probe.create_subscription(String, "/tracking/session_state", lambda m: sessions.append(json.loads(m.data)), tl_qos)
    probe.create_subscription(Twist, "/tracking/cmd_vel_guarded", lambda m: guarded_cmds.append(m.linear.x), 20)

    ex = MultiThreadedExecutor(num_threads=4)
    for n in (server, tm, vg, nav, probe):
        ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    seq = {"n": 0}

    def send_obs(candidates):
        seq["n"] += 1
        ns = (seq["n"] * 50_000_000) % 1_000_000_000
        sec = 200 + (seq["n"] * 50_000_000) // 1_000_000_000
        pub_obs.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "stamp": {"sec": sec, "nanosec": ns},
            "source_session_id": "src-case32",
            "candidates": candidates,
        })))

    try:
        time.sleep(0.25)

        # 1. Unlocked -> Voice rejects departure
        nav.on_intent(String(data=json.dumps({"action": "navigate", "target_id": "gate_b1", "request_id": "e32-1"})))
        time.sleep(0.15)
        assert len(server.received_goals) == 0

        # 2. Hand raised WITHOUT valid depth -> Tracking stays IDLE, Voice still rejects
        c_no_depth = _make_lock_candidate(track_id=5, hand_raised=True, depth_m=None, depth_valid=False)
        for _ in range(5):
            send_obs([c_no_depth])
            time.sleep(0.05)
        assert tm.manager.locked is False
        nav.on_intent(String(data=json.dumps({"action": "navigate", "target_id": "gate_b1", "request_id": "e32-2"})))
        time.sleep(0.15)
        assert len(server.received_goals) == 0

        # 3. Hand raised WITH valid depth & shoulder position -> locks -> Voice dispatches goal -> Guard passes cmd
        c_valid = _make_lock_candidate(track_id=5, hand_raised=True, depth_m=1.55, depth_valid=True, offset_x_norm=0.0)
        for _ in range(6):
            send_obs([c_valid])
            time.sleep(0.05)
        assert _wait_until(lambda: tm.manager.locked is True and nav._latest_session_state is not None and nav._latest_session_state.get("locked") is True)

        nav.on_intent(String(data=json.dumps({"action": "navigate", "target_id": "gate_b1", "request_id": "e32-3"})))
        assert _wait_until(lambda: nav._pending_speech_id is not None)
        nav.on_tts_ack(String(data=json.dumps({"speech_id": nav._pending_speech_id, "status": "COMPLETED"})))
        assert _wait_until(lambda: len(server.received_goals) == 1 and tm.manager.state == TrackingState.NAVIGATING)

        # Stream fresh obs + cmd_vel -> Guard passes positive velocity
        c_follow = _make_lock_candidate(track_id=5, hand_raised=False, depth_m=1.55, depth_valid=True, offset_x_norm=0.0)
        guarded_cmds.clear()
        for _ in range(6):
            send_obs([c_follow])
            tw = Twist()
            tw.linear.x = 0.30
            pub_cmd_in.publish(tw)
            time.sleep(0.05)
        assert _wait_until(lambda: any(vx >= 0.25 for vx in guarded_cmds))

        # 4. Passenger lost -> Tracking aborts -> Voice cancels Nav2 goal -> both return cleanly to IDLE
        assert _wait_until(lambda: len(server.received_cancels) >= 1, timeout=3.5)
        assert _wait_until(lambda: nav.state == MissionState.IDLE and tm.manager.state == TrackingState.IDLE, timeout=3.5)
    finally:
        ex.shutdown()
        for n in (probe, nav, vg, tm, server):
            n.destroy_node()
        rclpy.shutdown()


# ==============================================================================
# PART 5: NAV2 LOCALIZATION GATE & DEBUG VISUALIZATION
# ==============================================================================

def test_nav2_localization_gate_waits_for_tf_then_starts_with_retry():
    """Verify Nav2LocalizationGateNode holds STARTUP until map->base_link TF exists, then retries until success."""
    rclpy.init()
    srv_name = "/test_lifecycle_mgr_gate/manage_nodes"
    calls = []

    srv_node = rclpy.create_node("mock_lifecycle_manager_srv")
    def _cb(req, res):
        calls.append(req.command)
        # First attempt returns False (transient failure), second returns True
        res.success = len(calls) >= 2
        return res
    is_active_name = "/test_lifecycle_mgr_gate/is_active"
    def _is_active_cb(req, res):
        res.success = len(calls) >= 2
        res.message = "active" if res.success else "inactive"
        return res
    srv_node.create_service(ManageLifecycleNodes, srv_name, _cb)
    srv_node.create_service(Trigger, is_active_name, _is_active_cb)

    gate_node = Nav2LocalizationGateNode(
        parameter_overrides=[
            Parameter("lifecycle_manager_service", value=srv_name),
            Parameter("is_active_service", value=is_active_name),
            Parameter("poll_period_sec", value=0.1),
            Parameter("retry_interval_sec", value=0.15),
            Parameter("required_consecutive_tf_checks", value=2),
        ]
    )

    tf_node = rclpy.create_node("mock_amcl_tf_pub")
    broadcaster = StaticTransformBroadcaster(tf_node)

    ex = SingleThreadedExecutor()
    ex.add_node(srv_node)
    ex.add_node(gate_node)
    ex.add_node(tf_node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    try:
        # 1. Without TF map -> base_link, gate MUST NOT call STARTUP
        time.sleep(0.8)
        assert len(calls) == 0
        assert gate_node.activated is False

        # 2. Publish TF map -> base_link (simulating RViz 2D Pose Estimate)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = tf_node.get_clock().now().to_msg()
        tf_msg.header.frame_id = "map"
        tf_msg.child_frame_id = "base_link"
        tf_msg.transform.rotation.w = 1.0
        broadcaster.sendTransform(tf_msg)

        # Gate detects TF, calls STARTUP, retries once after transient failure, and activates
        assert _wait_until(lambda: gate_node.activated is True, timeout=4.0)
        assert len(calls) == 2
        assert all(c == ManageLifecycleNodes.Request.STARTUP for c in calls)
    finally:
        ex.shutdown()
        gate_node.destroy_node()
        srv_node.destroy_node()
        tf_node.destroy_node()
        rclpy.shutdown()


def test_debug_visualization_renders_shoulders_torso_polygon_and_reasons():
    """Verify debug overlay renders shoulders, midpoint, torso polygon, validity, guard/FSM reasons without crashing."""
    tracker = _new_mock_tracker()
    depth = np.full((480, 640), 1.65, dtype=np.float32)
    frame = _make_obs_frame(depth, data_quality=DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value)

    # Candidate 1: Locked valid person
    kps1 = _make_keypoints(ls=(100, 150, 0.95), rs=(180, 150, 0.95), lh=(105, 290, 0.95), rh=(175, 290, 0.95), hand_raised=False)
    det1 = tracker._build_person_detection(frame, [70, 80, 210, 420], 0.95, kps1, 1, True, False, 480, 640)

    # Candidate 2: Registering person (hand raised)
    kps2 = _make_keypoints(ls=(270, 150, 0.95), rs=(350, 150, 0.95), lh=(275, 290, 0.95), rh=(345, 290, 0.95), hand_raised=True)
    det2 = tracker._build_person_detection(frame, [240, 80, 380, 420], 0.92, kps2, 2, True, False, 480, 640)

    # Candidate 3: Invalid shoulders & invalid torso
    kps3 = _make_keypoints(ls=(460, 150, 0.10), rs=(540, 150, 0.10), lh=(465, 290, 0.10), rh=(535, 290, 0.10), hand_raised=False)
    det3 = tracker._build_person_detection(frame, [430, 80, 570, 420], 0.85, kps3, 3, True, False, 480, 640)

    obs = MultiPersonObservation(
        stamp_sec=10, stamp_nanosec=0, frame_id="camera_color_optical_frame",
        receive_monotonic_time=100.0, source_mode="live_astra",
        data_quality=DataQuality.OPERATOR_ACCEPTED_ALIGNMENT.value,
        candidates=[det1, det2, det3], active_track_ids=[1, 2, 3], lost_track_ids=[],
        processing_time_ms=7.0, device="cuda:0",
    )
    ctx = DebugOverlayContext(
        fsm_state="NAVIGATING",
        fsm_available=True,
        locked=True,
        locked_track_id=1,
        reason_code="LOCKED_TRACKING_ACTIVE",
        guard_reason_code="ESCORT_VELOCITY_PASS",
        obs_fresh=True,
        gesture_progress={("", 2): 0.97},
    )
    img_out = DebugVisualizer().render(np.zeros((480, 640, 3), dtype=np.uint8), obs, ctx)
    assert img_out.shape == (480, 640, 3)
    assert int(img_out.sum()) > 0
