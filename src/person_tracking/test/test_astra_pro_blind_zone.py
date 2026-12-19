"""Regression tests for Astra Pro 0.6m blind-zone handling and depth-loss control decisions."""

import json
import threading
import time

from geometry_msgs.msg import Twist
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from person_tracking.multi_person_tracker import MultiPersonTracker
from person_tracking.source_adapters import DataQuality, ObservationFrame
from person_tracking.tracking_manager_node import TrackingManagerNode
from person_tracking.velocity_guard_node import VelocityGuardNode


def _make_torso_keypoints(ls=(252.0, 147.0), rs=(348.0, 147.0), lh=(252.0, 293.0), rh=(348.0, 293.0)):
    kps = [[300.0, 220.0, 0.95] for _ in range(17)]
    kps[5] = [ls[0], ls[1], 0.95]
    kps[6] = [rs[0], rs[1], 0.95]
    kps[11] = [lh[0], lh[1], 0.95]
    kps[12] = [rh[0], rh[1], 0.95]
    return kps


def _make_obs_frame(depth_roi_fn, w=640, h=480):
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    depth = np.full((h, w), 2.0, dtype=np.float32)
    depth_roi_fn(depth)
    return ObservationFrame(
        rgb=rgb,
        depth=depth,
        depth_raw=None,
        camera_info=None,
        stamp_sec=10,
        stamp_nanosec=0,
        receive_monotonic=100.0,
        frame_id="camera_link",
        source_mode="LIVE_ASTRA",
        data_quality=DataQuality.VALID_RGBD.value,
        error_reason="",
    )


@pytest.mark.parametrize(
    "depth_val,expected_ok",
    [
        (0.59, False),
        (0.60, True),
        (0.61, True),
    ],
)
def test_astra_pro_min_depth_boundary(depth_val, expected_ok):
    tracker = MultiPersonTracker.__new__(MultiPersonTracker)
    tracker.min_depth_m = 0.6
    tracker.max_depth_m = 5.0

    # Shrunk torso polygon from COCO shoulders/hips lies inside x in [260..340], y in [160..280]
    box = [200.0, 100.0, 400.0, 400.0]
    kps = _make_torso_keypoints()
    frame = _make_obs_frame(lambda d: d.__setitem__((slice(160, 280), slice(260, 340)), depth_val))
    med, valid = tracker._measure_torso_depth(frame, box, kps, 480, 640)
    if expected_ok:
        assert valid is True
        assert med == pytest.approx(depth_val, abs=1e-3)
    else:
        assert valid is False
        assert med is None


def test_astra_pro_mixed_roi_valid_and_invalid():
    tracker = MultiPersonTracker.__new__(MultiPersonTracker)
    tracker.min_depth_m = 0.6
    tracker.max_depth_m = 5.0
    box = [200.0, 100.0, 400.0, 400.0]

    # Case A: 50% invalid (0.0, NaN, 0.55m < 0.6m) + 50% valid (1.40m) -> returns 1.40m
    def fill_mixed_ok(d):
        roi = d[160:280, 260:340]
        roi[:, :] = 1.40
        roi[:20, :] = 0.0
        roi[20:40, :] = np.nan
        roi[40:60, :] = 0.55

    kps = _make_torso_keypoints()
    med_a, valid_a = tracker._measure_torso_depth(_make_obs_frame(fill_mixed_ok), box, kps, 480, 640)
    assert valid_a is True
    assert med_a == pytest.approx(1.40, abs=1e-3)

    # Case B: 80% invalid (0.0, NaN, 0.50m) + 20% valid (1.40m) -> < 30% valid ratio -> (None, False)
    def fill_mixed_insufficient(d):
        roi = d[160:280, 260:340]
        roi[:, :] = 0.0
        roi[:30, :] = np.nan
        roi[30:96, :] = 0.50
        roi[96:120, :] = 1.40  # 24/120 = 20%

    med_b, valid_b = tracker._measure_torso_depth(_make_obs_frame(fill_mixed_insufficient), box, kps, 480, 640)
    assert valid_b is False
    assert med_b is None


def _wait_until(pred, timeout=4.0, step=0.02):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(step)
    return pred()


def test_node_pipeline_far_to_depth_loss_to_recovery_and_rgb_loss():
    """Full ROS2 node control decision test (TrackingManagerNode + VelocityGuardNode):
    far person (slowed) -> short & prolonged depth loss while RGB keeps ID (stops, never speeds up, stays NAVIGATING)
    -> depth recovers (resumes at new distance) -> RGB truly loses target (WAITING -> ABORTING)."""
    rclpy.init()
    tm = TrackingManagerNode()
    vg = VelocityGuardNode()
    probe = rclpy.create_node("astra_pro_test_probe")

    pub_obs = probe.create_publisher(String, "/tracking/observation", 10)
    tl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    pub_nav_state = probe.create_publisher(String, "/voice/nav_state", tl_qos)
    pub_cmd_in = probe.create_publisher(Twist, "/tracking/cmd_vel_smoothed", 10)

    sessions = []
    guarded_cmds = []
    guard_reasons = []
    probe.create_subscription(String, "/tracking/session_state", lambda m: sessions.append(json.loads(m.data)), tl_qos)
    probe.create_subscription(Twist, "/tracking/cmd_vel_guarded", lambda m: guarded_cmds.append((m.linear.x, m.angular.z)), 20)
    probe.create_subscription(String, "/tracking/guard_status", lambda m: guard_reasons.append(json.loads(m.data).get("reason_code")), 20)

    ex = SingleThreadedExecutor()
    ex.add_node(tm)
    ex.add_node(vg)
    ex.add_node(probe)
    spin_t = threading.Thread(target=ex.spin, daemon=True)
    spin_t.start()

    seq = {"s": 1}

    def send_obs(candidates, lost_ids=None):
        seq["s"] += 1
        payload = {
            "schema_version": "1.0",
            "stamp": {"sec": 100 + (seq["s"] * 60_000_000) // 1_000_000_000, "nanosec": (seq["s"] * 60_000_000) % 1_000_000_000},
            "frame_id": "camera_link",
            "receive_monotonic_time": time.monotonic(),
            "source_mode": "LIVE_ASTRA",
            "source_session_id": "test-astra-pro",
            "camera_ready": True,
            "candidates": candidates,
            "lost_track_ids": lost_ids or [],
        }
        pub_obs.publish(String(data=json.dumps(payload)))

    def send_cmd(vx=0.30, wz=0.0):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        pub_cmd_in.publish(t)

    try:
        tm.manager.gesture_hold_time_sec = 0.05
        time.sleep(0.25)
        kp = [[320.0, 250.0, 0.95] for _ in range(17)]
        kp[0] = [320.0, 180.0, 0.95]
        kp[5] = [300.0, 220.0, 0.95]
        kp[9] = [290.0, 120.0, 0.95]
        cand_far = {
            "keypoints": kp,
            "track_id": 1,
            "is_confirmed": True,
            "is_ambiguous": False,
            "confidence": 0.95,
            "torso_depth_m": 2.25,
            "depth_valid": True,
            "center_offset_x_norm": 0.0,
            "position_valid": True,
            "near_edge": False,
        }
        for _ in range(4):
            send_obs([cand_far])
            time.sleep(0.06)
        assert _wait_until(lambda: sessions and sessions[-1].get("locked") is True), f"sessions={sessions}"
        sess_id = sessions[-1]["session_id"]

        pub_nav_state.publish(String(data=json.dumps({
            "mission_state": "NAVIGATING",
            "session_id": sess_id,
            "mission_id": "m-ap-1",
            "goal_attempt_id": "a-ap-1",
            "nav2_uuid": "u-ap-1",
        })))
        assert _wait_until(lambda: sessions and sessions[-1].get("state") == "NAVIGATING")

        # 1) Far person (2.25m in [2.0m, 2.5m]) -> slowed forward speed (~0.15 m/s)
        for _ in range(4):
            send_obs([cand_far])
            send_cmd(0.30, 0.0)
            time.sleep(0.06)
        assert _wait_until(lambda: guard_reasons and guard_reasons[-1] == "ESCORT_VELOCITY_PASS")
        last_vx, _ = guarded_cmds[-1]
        assert 0.05 < last_vx < 0.22, f"Expected slowed speed at 2.25m, got {last_vx}"

        # 2) Short-term & prolonged depth loss (> 0.5s) while RGB keeps track_id=1
        cand_no_depth = dict(cand_far, torso_depth_m=None, depth_valid=False)
        guarded_cmds.clear()
        for _ in range(10):
            send_obs([cand_no_depth])
            send_cmd(0.30, 0.0)
            time.sleep(0.06)

        # Must NEVER speed up to 0.30 m/s, must stop (0.0), and after >0.40s prolonged depth loss
        # transitions cleanly to WAITING_FOR_PASSENGER (does not stay NAVIGATING indefinitely, does not abort before 1.20s)
        assert max(vx for vx, _ in guarded_cmds) < 0.22
        assert guarded_cmds[-1][0] == pytest.approx(0.0, abs=1e-6)
        assert guard_reasons[-1] in ("DEGRADED_UNVERIFIED_DEPTH", "OBSERVATION_AGE_EXCEEDED", "GATE_CLOSED_WAITING_FOR_PASSENGER")
        assert sessions[-1]["state"] == "WAITING_FOR_PASSENGER"
        assert sessions[-1]["depth_proven"] is False
        assert sessions[-1]["person_distance_m"] is None

        # 3) Depth recovers at 1.40m -> robot resumes at normal speed (0.30 m/s)
        cand_near_ok = dict(cand_far, torso_depth_m=1.40, depth_valid=True)
        for _ in range(6):
            send_obs([cand_near_ok])
            send_cmd(0.30, 0.0)
            time.sleep(0.06)
        assert _wait_until(lambda: guard_reasons and guard_reasons[-1] == "ESCORT_VELOCITY_PASS" and guarded_cmds[-1][0] >= 0.28)
        assert sessions[-1]["person_distance_m"] == pytest.approx(1.40, abs=1e-3)
        assert sessions[-1]["depth_proven"] is True

        # 4) RGB actually loses target -> WAITING_FOR_PASSENGER then ABORTING
        for _ in range(12):
            send_obs([], lost_ids=[1])
            time.sleep(0.06)
        assert _wait_until(lambda: any(s.get("state") == "WAITING_FOR_PASSENGER" for s in sessions), timeout=2.0)
        assert _wait_until(lambda: sessions[-1].get("state") == "ABORTING", timeout=3.0)
    finally:
        ex.shutdown()
        tm.destroy_node()
        vg.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()
