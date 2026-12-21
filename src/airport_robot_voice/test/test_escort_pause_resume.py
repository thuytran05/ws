# Copyright (c) 2026 Airport Escort Robot Project
# Escort Active Pause & Resume Test Suite (Phase 3 — 15 mandatory scenarios)

import json
import os
import sys
import time
import threading
import pytest

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose

PKG_VOICE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS_SRC_DIR = os.path.dirname(PKG_VOICE_DIR)
if os.path.join(WS_SRC_DIR, 'person_tracking') not in sys.path:
    sys.path.insert(0, os.path.join(WS_SRC_DIR, 'person_tracking'))

from airport_robot_voice.nav_command_node import NavCommandNode, MissionState
from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState
from person_tracking.tracking_manager_node import TrackingManagerNode
from person_tracking.velocity_guard import VelocityGuard, GuardLimits
from person_tracking.velocity_guard_node import VelocityGuardNode
from person_tracking.velocity_watchdog import VelocityWatchdog, WatchdogLimits
from person_tracking.velocity_watchdog_node import VelocityWatchdogNode

from test_phase9_escort_integration import ControllableNavServer, PLACES_SIM_PATH


def _make_keypoints(hand_up: bool = True):
    kps = [[320.0, 240.0, 0.9] for _ in range(17)]
    kps[5] = [290.0, 200.0, 0.95]   # left shoulder
    kps[6] = [350.0, 200.0, 0.95]   # right shoulder
    kps[9] = [290.0, 110.0 if hand_up else 300.0, 0.95]  # left wrist
    kps[10] = [350.0, 300.0, 0.95]  # right wrist
    return kps


def _make_obs(
    sec: int,
    nsec: int = 0,
    track_id: int = 7,
    dist: float = 1.5,
    offset: float = 0.05,
    depth_valid: bool = True,
    position_valid: bool = True,
    near_edge: bool = False,
    hand_up: bool = False,
    present: bool = True,
    camera_ready: bool = True,
    source_session_id: str = "src-pause-01",
):
    cands = []
    if present:
        cands.append({
            "track_id": track_id,
            "is_confirmed": True,
            "is_ambiguous": False,
            "confidence": 0.94,
            "torso_depth_m": dist if depth_valid else None,
            "depth_valid": depth_valid,
            "center_offset_x_norm": offset if position_valid else None,
            "position_valid": position_valid,
            "near_edge": near_edge,
            "keypoints": _make_keypoints(hand_up=hand_up),
        })
    return {
        "schema_version": "1.0",
        "stamp": {"sec": sec, "nanosec": nsec},
        "source_session_id": source_session_id,
        "camera_ready": camera_ready,
        "candidates": cands,
        "lost_track_ids": [] if present else [track_id],
    }


class EscortPauseHarness:
    """Integrated test harness connecting NavCommandNode, Mock Nav2, LockManager, VelocityGuard & Watchdog."""

    def __init__(self, action_name: str, enable_escort: bool = True):
        self.server = ControllableNavServer(action_name)
        self.nav_node = NavCommandNode(
            parameter_overrides=[
                Parameter('places_file', value=PLACES_SIM_PATH),
                Parameter('enable_escort', value=enable_escort),
            ]
        )
        self.nav_node.nav_action_name = action_name
        self.nav_node.nav_client = ActionClient(
            self.nav_node, NavigateToPose, action_name, callback_group=self.server.cbg
        )
        self.lock_mgr = PassengerLockManager()
        self.guard = VelocityGuard(limits=GuardLimits())
        self.watchdog = VelocityWatchdog(limits=WatchdogLimits())

        self.nav_statuses = []
        self.feedbacks = []
        self.speeches = []
        self._seq = 0
        self._mono_t = 100.0
        self._obs_sec = 100

        orig_pub_fb = self.nav_node.publish_feedback
        def hook_fb(event, status, message=''):
            orig_pub_fb(event, status, message)
            self.feedbacks.append({'event': event, 'status': status, 'message': message})
        self.nav_node.publish_feedback = hook_fb

        orig_pub_fb_req = self.nav_node._publish_feedback_with_req
        def hook_fb_req(event, status, message='', request_id=None, client_request_id=None, **kwargs):
            orig_pub_fb_req(event, status, message, request_id=request_id, client_request_id=client_request_id, **kwargs)
            self.feedbacks.append({
                'event': event, 'status': status, 'message': message,
                'request_id': request_id, 'client_request_id': client_request_id,
            })
        self.nav_node._publish_feedback_with_req = hook_fb_req

        orig_say = self.nav_node.say
        def hook_say(text, speech_id=None, mission_id=None):
            sid = orig_say(text, speech_id, mission_id)
            self.speeches.append({'text': text, 'speech_id': sid, 'mission_id': mission_id})
            return sid
        self.nav_node.say = hook_say

        orig_pub_status = self.nav_node.publish_nav_status
        def hook_pub_status(status, nav_event, is_terminal, session_id=None, mission_id=None,
                            goal_attempt_id=None, nav2_uuid=None, destination_id=None,
                            request_id=None, message=''):
            orig_pub_status(status, nav_event, is_terminal, session_id, mission_id,
                            goal_attempt_id, nav2_uuid, destination_id, request_id, message)
            ev = {
                'status': status,
                'nav_event': nav_event,
                'is_terminal': is_terminal,
                'session_id': session_id,
                'mission_id': mission_id,
                'goal_attempt_id': goal_attempt_id,
                'nav2_uuid': nav2_uuid,
                'destination_id': destination_id,
                'request_id': request_id,
                'message': message,
            }
            self.nav_statuses.append(ev)
            # Forward /voice/nav_status directly into PassengerLockManager just like TrackingManagerNode
            if (nav_event == 'NAVIGATION_STARTED' or status == 'NAVIGATING') and not is_terminal:
                self.lock_mgr.on_destination_accepted(
                    session_id=session_id,
                    mission_id=mission_id,
                    goal_attempt_id=goal_attempt_id,
                    nav2_uuid=nav2_uuid,
                    current_time_sec=self._mono_t,
                )
            else:
                self.lock_mgr.on_voice_nav_status(ev, current_time_sec=self._mono_t)
            self.sync_lock_snapshot_to_nodes()
        self.nav_node.publish_nav_status = hook_pub_status

        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.server)
        self.executor.add_node(self.nav_node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def lock_passenger(self, track_id: int = 7, dist: float = 1.5, offset: float = 0.05):
        """Feed 1.6s of hand-raise observations so PassengerLockManager locks cleanly."""
        for step in range(9):
            self._mono_t += 0.2
            t_sec = int(self._mono_t)
            t_nsec = int((self._mono_t - t_sec) * 1e9)
            obs = _make_obs(t_sec, t_nsec, track_id=track_id, dist=dist, offset=offset, hand_up=True)
            self.lock_mgr.process_observation(obs, current_time_sec=self._mono_t)
            self.guard.update_observation(obs, now_mono=self._mono_t)
        assert self.lock_mgr.locked is True
        assert self.lock_mgr.state == TrackingState.LOCKED_WAIT_DESTINATION
        self.sync_lock_snapshot_to_nodes()
        return self.lock_mgr.session_id

    def feed_observation(self, dt: float = 0.1, **obs_kwargs):
        self._mono_t += dt
        t_sec = int(self._mono_t)
        t_nsec = int((self._mono_t - t_sec) * 1e9)
        obs = _make_obs(t_sec, t_nsec, **obs_kwargs)
        self.lock_mgr.process_observation(obs, current_time_sec=self._mono_t)
        self.sync_lock_snapshot_to_nodes()
        self.guard.update_observation(obs, now_mono=self._mono_t)
        self.publish_guard_status()
        return obs

    def advance_watchdog_no_obs(self, dt: float):
        self._mono_t += dt
        self.lock_mgr._update_watchdog(self._mono_t)
        self.sync_lock_snapshot_to_nodes()

    def sync_lock_snapshot_to_nodes(self):
        now = self.nav_node.get_clock().now().to_msg()
        snap = self.lock_mgr._make_snapshot(now.sec, now.nanosec, current_time_sec=self._mono_t)
        payload = self.lock_mgr.to_json_dict(snap)
        self._seq += 1
        payload['sequence_num'] = self._seq
        self.nav_node.on_session_state(String(data=json.dumps(payload)))
        self.guard.update_session_state(payload, now_mono=self._mono_t)
        return payload

    def send_custom_session_state(self, **overrides):
        now = self.nav_node.get_clock().now().to_msg()
        self._seq += 1
        payload = {
            "schema_version": "1.0",
            "stamp": {"sec": now.sec, "nanosec": now.nanosec},
            "last_observation_stamp": {"sec": now.sec, "nanosec": now.nanosec},
            "obs_fresh": True,
            "sequence_num": self._seq,
            "session_id": self.nav_node._current_session_id or self.lock_mgr.session_id,
            "state": "PAUSED",
            "locked": True,
            "person_track_id": 7,
            "person_distance_m": 1.5,
            "depth_proven": True,
            "position_valid": True,
            "user_paused": True,
            "auto_stop_active": False,
            "auto_stop_reason": "",
            "near_edge": False,
            "camera_ready": True,
            "confidence": 0.95,
            "reason_code": "USER_PAUSED",
            "source_session_id": "src-pause-01",
        }
        payload.update(overrides)
        self.nav_node.on_session_state(String(data=json.dumps(payload)))
        self.guard.update_session_state(payload, now_mono=self._mono_t)
        return payload

    def publish_guard_status(self, **overrides):
        vx, vy, wz, reason = self.guard.process_velocity(now_mono=self._mono_t)
        r_ok, r_reason = self.guard.evaluate_resume_readiness(now_mono=self._mono_t)
        payload = {
            'reason_code': reason,
            'gate_open': bool(self.guard.is_gate_open),
            'resume_ready': bool(r_ok),
            'resume_block_reason': r_reason,
            'vx_out': round(float(vx), 3),
            'wz_out': round(float(wz), 3),
        }
        payload.update(overrides)
        self.nav_node.on_guard_status(String(data=json.dumps(payload)))
        return vx, vy, wz, reason

    def publish_watchdog_status(self, **overrides):
        vx, vy, wz, reason = self.watchdog.process_velocity(now_mono=self._mono_t)
        payload = {
            'reason_code': reason,
            'tripped': bool(reason.startswith(('TIMEOUT_EXCEEDED', 'INVALID_NUMERIC'))),
            'active_zeroing': bool(self.watchdog.is_active_zeroing),
            'has_valid_command': bool(self.watchdog.has_valid_command),
            'vx_out': round(float(vx), 3),
            'wz_out': round(float(wz), 3),
        }
        payload.update(overrides)
        self.nav_node.on_watchdog_status(String(data=json.dumps(payload)))
        return vx, vy, wz, reason

    def send_intent(self, action: str, target_id: str = None, req_id: str = None):
        payload = {"action": action, "request_id": req_id or f"req-{action}-{time.time_ns()}"}
        if target_id is not None:
            payload["target_id"] = target_id
        self.nav_node.on_intent(String(data=json.dumps(payload)))

    def start_navigating(self, target_id: str = 'gate_a3'):
        self.send_intent('navigate', target_id=target_id)
        time.sleep(0.08)
        assert self.nav_node.state == MissionState.ANNOUNCING
        sid = self.nav_node._pending_speech_id
        self.nav_node.on_tts_ack(String(data=json.dumps({"speech_id": sid, "status": "COMPLETED"})))
        deadline = time.time() + 2.0
        while time.time() < deadline and self.nav_node.state != MissionState.NAVIGATING:
            time.sleep(0.02)
        assert self.nav_node.state == MissionState.NAVIGATING

    def pause_now(self):
        self.send_intent('pause')
        deadline = time.time() + 2.0
        while time.time() < deadline and self.nav_node.state != MissionState.PAUSED:
            time.sleep(0.02)
        assert self.nav_node.state == MissionState.PAUSED

    def shutdown(self):
        try:
            self.executor.shutdown()
        except Exception:
            pass
        self.server.destroy_node()
        self.nav_node.destroy_node()


@pytest.fixture(autouse=True)
def ros_init_teardown():
    rclpy.init()
    yield
    rclpy.shutdown()


# ------------------------------------------------------------------------------
# 15 MANDATORY SCENARIOS (Section 3.5)
# ------------------------------------------------------------------------------

def test_01_pause_during_escort_navigating_keeps_session_and_zeroes_velocity():
    """1. Pause khi đang NAVIGATING ở chế độ Escort: hủy goal Nav2, giữ session & đích, Guard xuất 0."""
    h = EscortPauseHarness('test_ep_01', enable_escort=True)
    try:
        sess_id = h.lock_passenger()
        h.start_navigating('gate_a3')
        assert h.lock_mgr.state == TrackingState.NAVIGATING

        # Xác nhận Guard mở gate khi NAVIGATING và nhận cmd_vel mới
        h.feed_observation(dt=0.05)
        h.guard.update_cmd_vel(0.35, 0.0, 0.1, now_mono=h._mono_t + 0.01)
        vx, vy, wz, _ = h.guard.process_velocity(now_mono=h._mono_t + 0.02)
        assert vx > 0.0

        # Ra lệnh PAUSE
        h.pause_now()

        assert h.nav_node.state == MissionState.PAUSED
        assert h.nav_node._current_session_id == sess_id
        assert h.nav_node._current_target_key == 'gate_a3'
        assert h.lock_mgr.state == TrackingState.PAUSED
        assert h.lock_mgr.locked is True
        assert h.lock_mgr.user_paused is True
        assert len(h.server.received_cancels) == 1
        assert any(ev['nav_event'] == 'ESCORT_PAUSED' and ev['is_terminal'] is False for ev in h.nav_statuses)
        assert not any(ev['is_terminal'] is True for ev in h.nav_statuses)

        # Kiểm tra cô lập tầng xuất vận tốc: Guard đóng gate và luôn phát (0, 0, 0) dù có cmd_vel từ Nav2
        h.guard.update_cmd_vel(0.40, 0.0, 0.20, now_mono=h._mono_t + 0.03)
        vx_p, vy_p, wz_p, reason_p = h.guard.process_velocity(now_mono=h._mono_t + 0.04)
        assert (vx_p, vy_p, wz_p) == (0.0, 0.0, 0.0)
        assert reason_p == "GATE_CLOSED_PAUSED"
    finally:
        h.shutdown()


def test_02_passenger_returns_or_moves_closer_during_active_pause_does_not_auto_resume():
    """2. Hành khách đứng gần lại hoặc quay lại FOV khi đang PAUSED chủ động -> KHÔNG tự chạy lại."""
    h = EscortPauseHarness('test_ep_02', enable_escort=True)
    try:
        h.lock_passenger(dist=1.8)
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Khách đi xa rồi bước lại gần 1.2m và quay lại giữa khung hình
        h.feed_observation(dt=0.1, dist=2.8, present=True)
        h.feed_observation(dt=0.1, present=False)
        h.feed_observation(dt=0.1, dist=1.2, offset=0.0, present=True)
        h.feed_observation(dt=0.1, dist=1.1, offset=0.0, present=True)
        time.sleep(0.1)

        assert h.lock_mgr.state == TrackingState.PAUSED
        assert h.lock_mgr.user_paused is True
        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before

        h.guard.update_cmd_vel(0.35, 0.0, 0.0, now_mono=h._mono_t + 0.01)
        vx, vy, wz, reason = h.guard.process_velocity(now_mono=h._mono_t + 0.02)
        assert (vx, vy, wz) == (0.0, 0.0, 0.0)
        assert reason == "GATE_CLOSED_PAUSED"
    finally:
        h.shutdown()


def test_03_resume_when_all_safety_conditions_met_succeeds():
    """3. Resume khi mọi điều kiện an toàn đều đạt -> gửi goal mới, mở gate và chỉ nhận cmd_vel mới."""
    h = EscortPauseHarness('test_ep_03', enable_escort=True)
    try:
        h.lock_passenger(dist=1.5)
        h.start_navigating('gate_a3')
        h.pause_now()

        # Cập nhật quan sát tươi, hợp lệ và watchdog bình thường (20 Hz zero từ guard)
        h.feed_observation(dt=0.05, dist=1.4, offset=0.02)
        h.watchdog.update_cmd_vel(0.0, 0.0, 0.0, now_mono=h._mono_t)
        h.publish_watchdog_status()

        # Ra lệnh RESUME
        h.send_intent('resume')
        deadline = time.time() + 2.0
        while time.time() < deadline and h.nav_node.state != MissionState.NAVIGATING:
            time.sleep(0.02)

        assert h.nav_node.state == MissionState.NAVIGATING
        assert h.lock_mgr.state == TrackingState.NAVIGATING
        assert h.lock_mgr.user_paused is False
        assert len(h.server.received_goals) == 2

        # Sau khi mở gate: phải nhận cmd_vel mới SAU thời điểm mở gate mới cho đi
        h.guard.update_cmd_vel(0.30, 0.0, 0.05, now_mono=h._mono_t + 0.02)
        vx, vy, wz, reason = h.guard.process_velocity(now_mono=h._mono_t + 0.03)
        assert vx > 0.0
        assert reason == "ESCORT_VELOCITY_PASS"
    finally:
        h.shutdown()


def test_04_resume_rejected_when_passenger_lost_or_session_invalid():
    """4. Resume khi mất hành khách hoặc session không còn hợp lệ -> từ chối, giữ PAUSED."""
    h = EscortPauseHarness('test_ep_04', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Case 4a: locked=False
        h.send_custom_session_state(locked=False, state="IDLE")
        h.send_intent('resume')
        time.sleep(0.08)
        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_NOT_LOCKED' in f['status'] for f in h.feedbacks)

        # Case 4b: session_id khác phiên hiện tại
        h.send_custom_session_state(locked=True, session_id="other-sess-999", state="PAUSED")
        h.send_intent('resume')
        time.sleep(0.08)
        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_SESSION_MISMATCH' in f['status'] for f in h.feedbacks)
    finally:
        h.shutdown()


def test_05_resume_rejected_when_obs_fresh_false():
    """5. Resume khi obs_fresh=False (tính thật từ PassengerLockManager watchdog) -> từ chối, giữ PAUSED."""
    h = EscortPauseHarness('test_ep_05', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Để trôi 0.60s không có observation mới -> PassengerLockManager tự đánh dấu obs_fresh=False
        h.advance_watchdog_no_obs(0.60)
        assert h.nav_node._latest_session_state['obs_fresh'] is False

        h.send_intent('resume')
        time.sleep(0.08)

        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_OBSERVATION_STALE' in f['status'] for f in h.feedbacks)
    finally:
        h.shutdown()


def test_06_resume_rejected_when_position_valid_false():
    """6. Resume khi position_valid=False (tính thật từ observation thiếu vai hợp lệ) -> từ chối, giữ PAUSED."""
    h = EscortPauseHarness('test_ep_06', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Bơm observation thật có position_valid=False qua cả PassengerLockManager và VelocityGuard
        h.feed_observation(dt=0.1, dist=1.5, position_valid=False)
        assert h.nav_node._latest_session_state['position_valid'] is False
        assert h.guard.latest_position_invalid is True

        h.send_intent('resume')
        time.sleep(0.08)

        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_' in f['status'] and ('POSITION_INVALID' in f['status'] or 'AUTO_STOP' in f['status']) for f in h.feedbacks)
    finally:
        h.shutdown()


def test_07_resume_rejected_when_depth_proven_false():
    """7. Resume khi depth_proven=False (tính thật từ observation mất depth) -> từ chối, giữ PAUSED."""
    h = EscortPauseHarness('test_ep_07', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Bơm observation thật có depth_valid=False qua cả PassengerLockManager và VelocityGuard
        h.feed_observation(dt=0.1, depth_valid=False, position_valid=True)
        assert h.nav_node._latest_session_state['depth_proven'] is False
        assert h.guard.latest_depth_invalid is True

        h.send_intent('resume')
        time.sleep(0.08)

        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_' in f['status'] and ('DEPTH' in f['status'] or 'AUTO_STOP' in f['status']) for f in h.feedbacks)
    finally:
        h.shutdown()


def test_08_resume_rejected_when_distance_exceeds_limit():
    """8. Resume khi khoảng cách vượt quá giới hạn cho phép (> 2.2m, tính thật từ observation) -> từ chối, giữ PAUSED."""
    h = EscortPauseHarness('test_ep_08', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        h.feed_observation(dt=0.1, dist=2.65, offset=0.0)
        assert h.nav_node._latest_session_state['person_distance_m'] == pytest.approx(2.65)
        r_ok, r_reason = h.guard.evaluate_resume_readiness(now_mono=h._mono_t)
        assert r_ok is False
        assert r_reason == "DISTANCE_EXCEEDS_RESUME_LIMIT"

        h.send_intent('resume')
        time.sleep(0.08)

        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_PASSENGER_TOO_FAR' in f['status'] for f in h.feedbacks)
    finally:
        h.shutdown()


def test_09_resume_rejected_when_passenger_outside_safe_fov():
    """9. Resume khi hành khách sát rìa / ngoài FOV an toàn (tính thật từ observation) -> từ chối, giữ PAUSED."""
    h = EscortPauseHarness('test_ep_09', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        h.feed_observation(dt=0.1, dist=1.5, offset=0.85, near_edge=True)
        assert h.nav_node._latest_session_state['near_edge'] is True
        r_ok, r_reason = h.guard.evaluate_resume_readiness(now_mono=h._mono_t)
        assert r_ok is False
        assert r_reason == "PASSENGER_NEAR_FOV_EDGE"

        h.send_intent('resume')
        time.sleep(0.08)

        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_PASSENGER_OUT_OF_SAFE_FOV' in f['status'] for f in h.feedbacks)
    finally:
        h.shutdown()


def test_10_resume_rejected_when_velocity_guard_blocking():
    """10. Resume khi Velocity Guard thực sự chặn (camera_ready=False đi vào Guard thật, không override giả)."""
    h = EscortPauseHarness('test_ep_10', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Đẩy frame camera_ready=False trực tiếp vào VelocityGuard thật (trong khi session_state chưa kịp mất)
        h._mono_t += 0.1
        t_sec = int(h._mono_t)
        t_nsec = int((h._mono_t - t_sec) * 1e9)
        bad_cam_obs = _make_obs(t_sec, t_nsec, camera_ready=False)
        h.guard.update_observation(bad_cam_obs, now_mono=h._mono_t)
        assert h.guard.camera_ready is False

        # Không truyền override: đọc thẳng kết quả từ VelocityGuard.process_velocity() và evaluate_resume_readiness()
        vx, vy, wz, _ = h.publish_guard_status()
        assert (vx, vy, wz) == (0.0, 0.0, 0.0)
        assert h.nav_node._latest_guard_status['resume_ready'] is False
        assert 'CAMERA' in h.nav_node._latest_guard_status['resume_block_reason']

        h.send_custom_session_state(person_distance_m=1.5)
        h.send_intent('resume')
        time.sleep(0.08)

        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_GUARD_BLOCKED_' in f['status'] for f in h.feedbacks)
    finally:
        h.shutdown()


def test_11_resume_rejected_when_velocity_watchdog_active():
    """11. Resume khi Velocity Watchdog đang kích hoạt active zeroing -> từ chối, giữ PAUSED và Watchdog xuất 0."""
    h = EscortPauseHarness('test_ep_11', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Watchdog hết hạn timeout (Guard mất luồng > 0.15s) -> active zeroing
        h.watchdog.update_cmd_vel(0.25, 0.0, 0.0, now_mono=h._mono_t - 0.50)
        vx, vy, wz, reason = h.publish_watchdog_status()
        assert (vx, vy, wz) == (0.0, 0.0, 0.0)
        assert reason.startswith('TIMEOUT_EXCEEDED_ACTIVE_ZERO')

        h.send_custom_session_state(person_distance_m=1.5)
        h.send_intent('resume')
        time.sleep(0.08)

        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before
        assert any('ESCORT_RESUME_WATCHDOG_ACTIVE' in f['status'] for f in h.feedbacks)
    finally:
        h.shutdown()


def test_12_rejected_resume_is_not_queued_for_auto_start_after_recovery():
    """12. Lệnh resume bị từ chối KHÔNG tự chạy lại sau khi điều kiện hồi phục; chỉ chạy khi có lệnh resume mới."""
    h = EscortPauseHarness('test_ep_12', enable_escort=True)
    try:
        h.lock_passenger()
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # 1) Hành khách đứng quá xa -> resume bị từ chối
        h.feed_observation(dt=0.05, dist=2.8)
        h.send_intent('resume')
        time.sleep(0.08)
        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before

        # 2) Hành khách bước lại gần 1.4m (mọi điều kiện hồi phục) -> KHÔNG được tự chạy!
        h.feed_observation(dt=0.05, dist=1.4, offset=0.0)
        h.feed_observation(dt=0.05, dist=1.4, offset=0.0)
        time.sleep(0.15)
        assert h.nav_node.state == MissionState.PAUSED
        assert h.lock_mgr.state == TrackingState.PAUSED
        assert len(h.server.received_goals) == goals_before

        # 3) Người dùng ra lệnh resume MỚI -> lúc này mới chạy
        h.send_intent('resume')
        deadline = time.time() + 2.0
        while time.time() < deadline and h.nav_node.state != MissionState.NAVIGATING:
            time.sleep(0.02)
        assert h.nav_node.state == MissionState.NAVIGATING
        assert len(h.server.received_goals) == goals_before + 1
    finally:
        h.shutdown()


def test_13_coexisting_active_pause_and_automatic_stop():
    """13. Đồng thời tồn tại dừng tự động và tạm dừng chủ động: gỡ 1 bên KHÔNG được gỡ bên còn lại."""
    h = EscortPauseHarness('test_ep_13', enable_escort=True)
    try:
        h.lock_passenger(dist=1.5)
        h.start_navigating('gate_a3')

        # 1) Phát sinh dừng tự động trước (mất quan sát >= 0.45s -> WAITING_FOR_PASSENGER)
        h.advance_watchdog_no_obs(0.50)
        assert h.lock_mgr.state == TrackingState.WAITING_FOR_PASSENGER

        # 2) Trong khi đang dừng tự động, hành khách ra lệnh PAUSE chủ động -> cả 2 nguyên nhân cùng tồn tại
        h.pause_now()
        assert h.lock_mgr.state == TrackingState.PAUSED
        assert h.lock_mgr.user_paused is True
        snap = h.sync_lock_snapshot_to_nodes()
        assert snap['user_paused'] is True
        assert snap['auto_stop_active'] is True

        # 3) Nếu gửi resume trong khi dừng tự động vẫn còn -> BỊ TỪ CHỐI và giữ PAUSED
        goals_before = len(h.server.received_goals)
        h.send_intent('resume')
        time.sleep(0.08)
        assert h.nav_node.state == MissionState.PAUSED
        assert len(h.server.received_goals) == goals_before

        # 4) Hành khách quay lại (xóa dừng tự động) -> vẫn PHẢI giữ PAUSED chủ động, Guard vẫn xuất 0
        h.feed_observation(dt=0.05, dist=1.4, offset=0.0, present=True)
        snap2 = h.sync_lock_snapshot_to_nodes()
        assert snap2['auto_stop_active'] is False
        assert snap2['user_paused'] is True
        assert h.lock_mgr.state == TrackingState.PAUSED
        assert h.nav_node.state == MissionState.PAUSED
        h.guard.update_cmd_vel(0.35, 0.0, 0.0, now_mono=h._mono_t + 0.01)
        assert h.guard.process_velocity(now_mono=h._mono_t + 0.02)[:3] == (0.0, 0.0, 0.0)

        # 5) Sau khi cả 2 điều kiện đã thỏa, lệnh resume mới được chấp nhận
        h.send_intent('resume')
        deadline = time.time() + 2.0
        while time.time() < deadline and h.nav_node.state != MissionState.NAVIGATING:
            time.sleep(0.02)
        assert h.nav_node.state == MissionState.NAVIGATING
        assert h.lock_mgr.state == TrackingState.NAVIGATING
        assert h.lock_mgr.user_paused is False
    finally:
        h.shutdown()


def test_14_replace_destination_while_paused_stays_paused_then_resumes_to_new_target():
    """14. Đổi điểm đến khi đang PAUSED -> cập nhật đích mới, giữ PAUSED, KHÔNG tự chạy; resume mới đi tới đích mới."""
    h = EscortPauseHarness('test_ep_14', enable_escort=True)
    try:
        h.lock_passenger(dist=1.5)
        h.start_navigating('gate_a3')
        h.pause_now()
        goals_before = len(h.server.received_goals)

        # Đổi đích sang gate_a4 khi đang PAUSED
        h.send_intent('replace', target_id='gate_a4')
        time.sleep(0.1)

        assert h.nav_node.state == MissionState.PAUSED
        assert h.nav_node._current_target_key == 'gate_a4'
        assert h.lock_mgr.state == TrackingState.PAUSED
        assert len(h.server.received_goals) == goals_before  # KHÔNG tự gửi goal

        # Khi resume hợp lệ -> gửi goal đến gate_a4
        h.feed_observation(dt=0.05, dist=1.4, offset=0.0)
        h.send_intent('resume')
        deadline = time.time() + 2.0
        while time.time() < deadline and h.nav_node.state != MissionState.NAVIGATING:
            time.sleep(0.02)
        assert h.nav_node.state == MissionState.NAVIGATING
        assert h.nav_node._current_target_key == 'gate_a4'
        assert len(h.server.received_goals) == goals_before + 1
        assert any(
            ev['nav_event'] == 'NAVIGATION_STARTED' and ev['destination_id'] == 'gate_a4'
            for ev in h.nav_statuses
        )
    finally:
        h.shutdown()


def test_15_cancel_during_pause_clears_state_and_non_escort_mode_remains_intact():
    """15. Cancel khi đang PAUSED xóa sạch trạng thái tạm dừng, chuyến mới sạch sẽ; chế độ non-escort giữ nguyên."""
    # Phần A: Escort cancel while PAUSED -> clean IDLE -> new mission works cleanly
    h = EscortPauseHarness('test_ep_15a', enable_escort=True)
    try:
        h.lock_passenger(dist=1.5)
        h.start_navigating('gate_a3')
        h.pause_now()

        # Hủy khi đang PAUSED
        h.send_intent('cancel')
        time.sleep(0.1)

        assert h.nav_node.state == MissionState.IDLE
        assert h.nav_node._escort_user_paused is False
        assert h.nav_node._current_session_id is None
        assert h.lock_mgr.state == TrackingState.IDLE
        assert h.lock_mgr.locked is False
        assert h.lock_mgr.user_paused is False
        assert any(ev['status'] == 'CANCELED' and ev['is_terminal'] is True for ev in h.nav_statuses)

        # Chuyến mới sau khi khóa lại phải bắt đầu sạch, không vướng trạng thái pause cũ
        h.lock_passenger(track_id=9, dist=1.4)
        h.start_navigating('gate_a4')
        assert h.nav_node.state == MissionState.NAVIGATING
        assert h.nav_node._escort_user_paused is False
        assert h.lock_mgr.state == TrackingState.NAVIGATING
    finally:
        h.shutdown()

    # Phần B: Non-escort mode (enable_escort=False) vẫn pause & resume bình thường không cần session_state
    h_ne = EscortPauseHarness('test_ep_15b', enable_escort=False)
    try:
        h_ne.start_navigating('gate_a3')
        h_ne.pause_now()
        assert h_ne.nav_node.state == MissionState.PAUSED
        h_ne.send_intent('resume')
        deadline = time.time() + 2.0
        while time.time() < deadline and h_ne.nav_node.state != MissionState.NAVIGATING:
            time.sleep(0.02)
        assert h_ne.nav_node.state == MissionState.NAVIGATING
        assert len(h_ne.server.received_goals) == 2
    finally:
        h_ne.shutdown()


def test_16_real_ros2_multinode_pause_resume_pipeline():
    """16. Tích hợp đa-node ROS 2 thật (TrackingManagerNode + VelocityGuardNode + VelocityWatchdogNode + NavCommandNode)
    qua topic ROS 2 thật (không monkey-patch publish_nav_status/guard_status/watchdog_status)."""
    action_name = 'test_ep_16_real_nodes'
    server = ControllableNavServer(action_name)
    tracking_node = TrackingManagerNode()
    guard_node = VelocityGuardNode()
    watchdog_node = VelocityWatchdogNode()
    nav_node = NavCommandNode(
        parameter_overrides=[
            Parameter('places_file', value=PLACES_SIM_PATH),
            Parameter('enable_escort', value=True),
        ]
    )
    nav_node.nav_action_name = action_name
    nav_node.nav_client = ActionClient(nav_node, NavigateToPose, action_name, callback_group=server.cbg)

    probe = Node('test_ep_16_probe')
    rel_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    tl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

    pub_obs = probe.create_publisher(String, '/tracking/observation', rel_qos)
    pub_cmd_smooth = probe.create_publisher(Twist, '/tracking/cmd_vel_smoothed', 10)
    pub_intent = probe.create_publisher(String, '/voice/intent', 10)
    pub_tts_ack = probe.create_publisher(String, '/voice/tts_ack', 10)

    guarded_cmds = []
    watchdog_cmds = []
    session_states = []
    probe.create_subscription(Twist, '/tracking/cmd_vel_guarded', lambda m: guarded_cmds.append((m.linear.x, m.linear.y, m.angular.z)), 10)
    probe.create_subscription(Twist, '/tracking/cmd_vel_watchdog', lambda m: watchdog_cmds.append((m.linear.x, m.linear.y, m.angular.z)), 10)
    probe.create_subscription(String, '/tracking/session_state', lambda m: session_states.append(json.loads(m.data)), tl_qos)

    ex = MultiThreadedExecutor(num_threads=6)
    for n in (server, tracking_node, guard_node, watchdog_node, nav_node, probe):
        ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    obs_t = [1000.0]
    def emit_obs(dist=1.5, offset=0.02, hand_up=False, present=True):
        obs_t[0] += 0.12
        sec = int(obs_t[0])
        nsec = int((obs_t[0] - sec) * 1e9)
        pub_obs.publish(String(data=json.dumps(_make_obs(
            sec, nsec, track_id=11, dist=dist, offset=offset, hand_up=hand_up, present=present, source_session_id='src-ep16'
        ))))

    def emit_cmd(vx=0.30, wz=0.0):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        pub_cmd_smooth.publish(t)

    try:
        time.sleep(0.3)
        # 1. Khóa hành khách thật qua /tracking/observation (giữ tay >= 1.5s theo stamp)
        for _ in range(16):
            emit_obs(dist=1.5, hand_up=True)
            time.sleep(0.03)
        deadline = time.time() + 2.0
        while time.time() < deadline and not (session_states and session_states[-1].get('state') == 'LOCKED_WAIT_DESTINATION'):
            emit_obs(dist=1.5, hand_up=True)
            time.sleep(0.04)
        assert session_states and session_states[-1]['state'] == 'LOCKED_WAIT_DESTINATION'

        # 2. Gửi lệnh điều hướng qua /voice/intent + TTS ACK -> NAVIGATING trên cả Nav và Tracking thật
        pub_intent.publish(String(data=json.dumps({'action': 'navigate', 'target_id': 'gate_a3', 'request_id': 'ep16-nav-1'})))
        deadline = time.time() + 2.0
        while time.time() < deadline and nav_node.state != MissionState.ANNOUNCING:
            emit_obs(dist=1.5)
            time.sleep(0.03)
        assert nav_node.state == MissionState.ANNOUNCING
        pub_tts_ack.publish(String(data=json.dumps({'speech_id': nav_node._pending_speech_id, 'status': 'COMPLETED'})))

        deadline = time.time() + 3.0
        while time.time() < deadline and not (
            nav_node.state == MissionState.NAVIGATING and tracking_node.manager.state == TrackingState.NAVIGATING
        ):
            emit_obs(dist=1.5)
            time.sleep(0.04)
        assert nav_node.state == MissionState.NAVIGATING
        assert tracking_node.manager.state == TrackingState.NAVIGATING

        # Xác nhận vận tốc thực sự đi qua GuardNode -> WatchdogNode -> /tracking/cmd_vel_watchdog
        watchdog_cmds.clear()
        for _ in range(12):
            emit_obs(dist=1.5)
            emit_cmd(vx=0.32)
            time.sleep(0.05)
        assert any(vx > 0.10 for vx, _, _ in watchdog_cmds), f"Expected non-zero watchdog output while NAVIGATING, got {watchdog_cmds[-5:]}"

        # 3. Gửi lệnh PAUSE thật -> TrackingManagerNode chuyển PAUSED, Guard + Watchdog ép về (0, 0, 0) dù Nav2 còn bơm cmd_vel
        pub_intent.publish(String(data=json.dumps({'action': 'pause', 'request_id': 'ep16-pause-1'})))
        deadline = time.time() + 3.0
        while time.time() < deadline and not (
            nav_node.state == MissionState.PAUSED and tracking_node.manager.state == TrackingState.PAUSED
        ):
            emit_obs(dist=1.5)
            time.sleep(0.04)
        assert nav_node.state == MissionState.PAUSED
        assert tracking_node.manager.state == TrackingState.PAUSED
        assert tracking_node.manager.user_paused is True

        time.sleep(0.15)
        guarded_cmds.clear()
        watchdog_cmds.clear()
        # Hành khách đi ra rồi bước lại gần trong khi Nav2 vẫn bơm cmd_vel -> KHÔNG được tự chạy, đầu ra giữ strict 0
        for step in range(10):
            emit_obs(dist=1.3, present=(step >= 3))
            emit_cmd(vx=0.40, wz=0.15)
            time.sleep(0.05)
        assert nav_node.state == MissionState.PAUSED
        assert tracking_node.manager.state == TrackingState.PAUSED
        assert len(guarded_cmds) > 0 and all(c == (0.0, 0.0, 0.0) for c in guarded_cmds)
        assert len(watchdog_cmds) > 0 and all(c == (0.0, 0.0, 0.0) for c in watchdog_cmds)

        # 4. Gửi lệnh RESUME thật khi điều kiện an toàn đầy đủ -> chuyển lại NAVIGATING và /tracking/cmd_vel_watchdog > 0
        for _ in range(4):
            emit_obs(dist=1.4, offset=0.0, present=True)
            time.sleep(0.05)
        pub_intent.publish(String(data=json.dumps({'action': 'resume', 'request_id': 'ep16-resume-1'})))
        deadline = time.time() + 3.0
        while time.time() < deadline and not (
            nav_node.state == MissionState.NAVIGATING and tracking_node.manager.state == TrackingState.NAVIGATING
        ):
            emit_obs(dist=1.4, offset=0.0, present=True)
            time.sleep(0.04)
        assert nav_node.state == MissionState.NAVIGATING
        assert tracking_node.manager.state == TrackingState.NAVIGATING
        assert tracking_node.manager.user_paused is False

        watchdog_cmds.clear()
        for _ in range(12):
            emit_obs(dist=1.4, offset=0.0, present=True)
            emit_cmd(vx=0.30)
            time.sleep(0.05)
        assert any(vx > 0.10 for vx, _, _ in watchdog_cmds), f"Expected non-zero watchdog output after RESUME, got {watchdog_cmds[-5:]}"
    finally:
        try:
            ex.shutdown()
        except Exception:
            pass
        for n in (probe, nav_node, watchdog_node, guard_node, tracking_node, server):
            try:
                n.destroy_node()
            except Exception:
                pass

