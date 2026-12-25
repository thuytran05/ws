#!/usr/bin/env python3
"""Section 8 End-to-End Mission Pipeline Integration Acceptance Test.

Exercises the REAL 5-node ROS 2 mission pipeline over real ROS 2 topics (NO mocks of
internal mission/guard/tracking logic):
  1. IntentNode          (/voice/text -> /voice/intent using real NLU + places.json)
  2. NavCommandNode      (/voice/intent -> NavigateToPose + /voice/nav_status)
  3. TrackingManagerNode (/tracking/observation + /voice/nav_status -> /tracking/session_state + /tracking/safety_action_request)
  4. VelocityGuardNode   (REAL production node with reactive continuous deadband + corner pacing)
  5. VelocityWatchdogNode(REAL independent active zeroing watchdog -> /tracking/cmd_vel_watchdog)

Uses synthetic passenger observations (clearly distinct from real Astra S + YOLO Pose camera)
and a controllable Nav2 NavigateToPose action server so every mission event is deterministic
and verified without sending any command to physical robot hardware.

Covers all 9 required flows:
  1. Passenger hand-raise registration (IDLE -> LOCKED_WAIT_DESTINATION)
  2. Destination reception via real Vietnamese Voice NLU ("Dẫn tôi đến cổng B1")
  3. Navigation start & reactive + corner-pacing velocity output on /tracking/cmd_vel_watchdog
  4. Distance stop when passenger lags >= 2.50 m (DISTANCE_EXCEEDED_STOP & DISTANCE_STOP_LATCHED)
  5. Auto-resume when passenger catches up <= 2.20 m
  6. User PAUSE ("Tạm dừng lại") and RESUME ("Tiếp tục đi") with pause_confirmed=True
  7. Observation loss (brief loss -> WAITING_FOR_PASSENGER -> recovery; prolonged loss -> ABORTING)
  8. User mission cancel ("Hủy chuyến đi")
  9. Mission completion (NavigateToPose SUCCEEDED -> ARRIVED / IDLE, strict zero output)
"""

import json
import os
import sys
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String

from airport_robot_voice.intent_node import IntentNode
from airport_robot_voice.nav_command_node import MissionState, NavCommandNode
from person_tracking.passenger_lock_manager import TrackingState
from person_tracking.tracking_manager_node import TrackingManagerNode
from person_tracking.velocity_guard_node import VelocityGuardNode
from person_tracking.velocity_watchdog_node import VelocityWatchdogNode

SRC_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PLACES_REAL_PATH = os.path.join(SRC_DIR, "airport_robot_voice", "config", "places.json")


def _make_obs(sec, nsec, track_id=11, dist=1.5, offset=0.02, hand_up=False, present=True, source_session_id="src-acc"):
    candidates = []
    if present:
        kps = [[0.0, 0.0, 0.0]] * 17
        kps[5] = [300.0, 180.0, 0.95]
        kps[6] = [340.0, 180.0, 0.95]
        if hand_up:
            kps[7] = [290.0, 130.0, 0.95]
            kps[9] = [285.0, 90.0, 0.95]
            kps[8] = [350.0, 130.0, 0.95]
            kps[10] = [355.0, 90.0, 0.95]
        else:
            kps[7] = [290.0, 230.0, 0.95]
            kps[9] = [285.0, 280.0, 0.95]
            kps[8] = [350.0, 230.0, 0.95]
            kps[10] = [355.0, 280.0, 0.95]
        candidates.append({
            "track_id": track_id,
            "bbox": [260, 100, 380, 400],
            "confidence": 0.95,
            "is_confirmed": True,
            "is_ambiguous": False,
            "torso_depth_m": float(dist),
            "depth_valid": True,
            "depth_proven": True,
            "center_offset_x_norm": float(offset),
            "position_valid": True,
            "near_edge": bool(abs(float(offset)) > 0.70),
            "keypoints": kps,
        })
    return {
        "schema_version": "1.0",
        "stamp": {"sec": int(sec), "nanosec": int(nsec)},
        "frame_id": "camera_color_optical_frame",
        "source_session_id": source_session_id,
        "camera_ready": True,
        "data_quality": "VALID_RGBD",
        "is_metric_valid": True,
        "candidates": candidates,
    }


class ControllableNavServer(Node):
    def __init__(self, action_name: str):
        super().__init__(f"srv_{action_name}")
        self.cbg = ReentrantCallbackGroup()
        self.received_goals = []
        self.cancel_count = 0
        self.complete_next_event = threading.Event()
        self.server = ActionServer(
            self,
            NavigateToPose,
            action_name,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self.cbg,
        )

    def _on_goal(self, goal_request):
        self.received_goals.append(goal_request)
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        self.cancel_count += 1
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        while not goal_handle.is_cancel_requested and not self.complete_next_event.is_set():
            time.sleep(0.02)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return NavigateToPose.Result()
        self.complete_next_event.clear()
        goal_handle.succeed()
        return NavigateToPose.Result()


class RealPipelineFixture:
    def __init__(self, action_name: str):
        self.server = ControllableNavServer(action_name)
        self.intent_node = IntentNode(
            parameter_overrides=[Parameter("places_file", value=PLACES_REAL_PATH)]
        )
        self.tracking_node = TrackingManagerNode()
        self.guard_node = VelocityGuardNode()
        self.watchdog_node = VelocityWatchdogNode()
        self.nav_node = NavCommandNode(
            parameter_overrides=[
                Parameter("places_file", value=PLACES_REAL_PATH),
                Parameter("enable_escort", value=True),
            ]
        )
        self.nav_node.nav_action_name = action_name
        self.nav_node.nav_client = ActionClient(
            self.nav_node, NavigateToPose, action_name, callback_group=self.server.cbg
        )

        self.probe = Node(f"probe_{action_name}")
        rel_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        tl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_text = self.probe.create_publisher(String, "/voice/text", 10)
        self.pub_tts_ack = self.probe.create_publisher(String, "/voice/tts_ack", 10)
        self.pub_obs = self.probe.create_publisher(String, "/tracking/observation", rel_qos)
        self.pub_cmd_smooth = self.probe.create_publisher(Twist, "/tracking/cmd_vel_smoothed", 10)

        self.guarded_cmds = []
        self.watchdog_cmds = []
        self.guard_statuses = []
        self.session_states = []
        self.probe.create_subscription(
            Twist, "/tracking/cmd_vel_guarded",
            lambda m: self.guarded_cmds.append((m.linear.x, m.linear.y, m.angular.z)), 10,
        )
        self.probe.create_subscription(
            Twist, "/tracking/cmd_vel_watchdog",
            lambda m: self.watchdog_cmds.append((m.linear.x, m.linear.y, m.angular.z)), 10,
        )
        self.probe.create_subscription(
            String, "/tracking/guard_status",
            lambda m: self.guard_statuses.append(json.loads(m.data)), 10,
        )
        self.probe.create_subscription(
            String, "/tracking/session_state",
            lambda m: self.session_states.append(json.loads(m.data)), tl_qos,
        )

        self.ex = MultiThreadedExecutor(num_threads=8)
        for n in (
            self.server,
            self.intent_node,
            self.tracking_node,
            self.guard_node,
            self.watchdog_node,
            self.nav_node,
            self.probe,
        ):
            self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()
        self.obs_t = 2000.0
        time.sleep(0.35)

    def emit_obs(self, dist=1.5, offset=0.02, hand_up=False, present=True):
        self.obs_t += 0.12
        sec = int(self.obs_t)
        nsec = int((self.obs_t - sec) * 1e9)
        self.pub_obs.publish(
            String(data=json.dumps(_make_obs(sec, nsec, dist=dist, offset=offset, hand_up=hand_up, present=present)))
        )

    def emit_cmd(self, vx=0.30, wz=0.0):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub_cmd_smooth.publish(msg)

    def say_text(self, text: str):
        self.pub_text.publish(String(data=text))

    def wait_for(self, cond, timeout=4.0, keep_obs=True, dist=1.5, offset=0.02, hand_up=False, present=True):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if cond():
                return True
            if keep_obs:
                self.emit_obs(dist=dist, offset=offset, hand_up=hand_up, present=present)
            time.sleep(0.04)
        return cond()

    def lock_passenger(self):
        ok = self.wait_for(
            lambda: self.tracking_node.manager.state == TrackingState.LOCKED_WAIT_DESTINATION,
            timeout=4.0,
            dist=1.5,
            hand_up=True,
        )
        assert ok, f"Failed to lock passenger; state={self.tracking_node.manager.state}"

    def command_destination_and_start(self, utterance="Dẫn tôi đến cổng B1"):
        self.say_text(utterance)
        assert self.wait_for(lambda: self.nav_node.state == MissionState.ANNOUNCING, timeout=3.0)
        self.pub_tts_ack.publish(
            String(data=json.dumps({"speech_id": self.nav_node._pending_speech_id, "status": "COMPLETED"}))
        )
        assert self.wait_for(
            lambda: (
                self.nav_node.state == MissionState.NAVIGATING
                and self.tracking_node.manager.state == TrackingState.NAVIGATING
            ),
            timeout=4.0,
        )

    def shutdown(self):
        self.server.complete_next_event.set()
        self.ex.shutdown()
        self.th.join(timeout=2.0)
        for n in (
            self.probe,
            self.watchdog_node,
            self.guard_node,
            self.tracking_node,
            self.nav_node,
            self.intent_node,
            self.server,
        ):
            try:
                n.destroy_node()
            except Exception:
                pass


@pytest.fixture(scope="module", autouse=True)
def _rclpy_lifecycle():
    was_init = rclpy.ok()
    if not was_init:
        rclpy.init()
    yield
    if not was_init and rclpy.ok():
        rclpy.shutdown()


def test_mission_flows_1_to_6_and_9_complete_escort_lifecycle():
    """Flows 1, 2, 3, 4, 5, 6, and 9 through REAL 5-node ROS 2 pipeline."""
    f = RealPipelineFixture("acc_pipeline_main")
    try:
        # Flow 1: Passenger registration via sustained hand-raise
        f.lock_passenger()
        assert f.session_states[-1]["locked"] is True
        assert f.guard_node.guard.limits.predictive_fov_enabled is False
        assert f.guard_node.guard.limits.deadband_offset == pytest.approx(0.40)
        assert f.guard_node.guard.limits.corner_pacing_enabled is True

        # Flow 2: Real Vietnamese Voice NLU destination command -> NAVIGATING
        f.command_destination_and_start("Dẫn tôi đến cổng B1")
        assert len(f.server.received_goals) == 1

        # Flow 3: Active navigation through production Guard (continuous deadband + corner pacing) -> Watchdog
        f.watchdog_cmds.clear()
        f.guard_statuses.clear()
        for _ in range(12):
            f.emit_obs(dist=1.80, offset=0.25)  # inside 0.40 deadband, corner pacing active at w=0.15
            f.emit_cmd(vx=0.30, wz=0.15)
            time.sleep(0.05)
        assert any(vx > 0.05 for vx, _, _ in f.watchdog_cmds), f"No motion on watchdog: {f.watchdog_cmds[-5:]}"
        # Verify deadband (delta_omega == 0) & corner pacing active on live guard_status
        active_gs = [g for g in f.guard_statuses if g.get("reason_code") == "ESCORT_VELOCITY_PASS"]
        assert active_gs, f"Expected ESCORT_VELOCITY_PASS, got {f.guard_statuses[-5:]}"
        assert active_gs[-1]["delta_omega"] == pytest.approx(0.0, abs=1e-4)
        assert active_gs[-1]["pace_scale"] < 1.0

        # Flow 4: Passenger lags >= 2.50 m -> DISTANCE_EXCEEDED_STOP -> DISTANCE_STOP_LATCHED (zero at Guard & Watchdog)
        for _ in range(8):
            f.emit_obs(dist=2.60, offset=0.0)
            f.emit_cmd(vx=0.30, wz=0.10)
            time.sleep(0.05)
        f.watchdog_cmds.clear()
        f.guard_statuses.clear()
        for _ in range(8):
            f.emit_obs(dist=2.30, offset=0.0)  # between 2.20 and 2.50 -> stays latched
            f.emit_cmd(vx=0.30, wz=0.10)
            time.sleep(0.05)
        assert any(g.get("reason_code") == "DISTANCE_STOP_LATCHED" for g in f.guard_statuses)
        assert f.watchdog_cmds and all(c == (0.0, 0.0, 0.0) for c in f.watchdog_cmds[-4:])

        # Flow 5: Passenger catches up <= 2.20 m -> automatic unlatch & resume motion
        f.watchdog_cmds.clear()
        for _ in range(12):
            f.emit_obs(dist=2.05, offset=0.0)
            f.emit_cmd(vx=0.30, wz=0.0)
            time.sleep(0.05)
        assert any(vx > 0.10 for vx, _, _ in f.watchdog_cmds), f"Expected auto-resume after catch-up: {f.watchdog_cmds[-5:]}"

        # Flow 6: Real Vietnamese Voice PAUSE -> PAUSED(pause_confirmed=True) + strict zero -> RESUME -> NAVIGATING
        f.say_text("Tạm dừng lại")
        assert f.wait_for(
            lambda: (
                f.nav_node.state == MissionState.PAUSED
                and f.nav_node._pause_confirmed is True
                and f.tracking_node.manager.state == TrackingState.PAUSED
            ),
            timeout=4.0,
        )
        time.sleep(0.15)
        f.watchdog_cmds.clear()
        for _ in range(8):
            f.emit_obs(dist=1.4, offset=0.0)
            f.emit_cmd(vx=0.30, wz=0.15)
            time.sleep(0.05)
        assert f.watchdog_cmds and all(c == (0.0, 0.0, 0.0) for c in f.watchdog_cmds)

        f.say_text("Tiếp tục đi")
        assert f.wait_for(
            lambda: (
                f.nav_node.state == MissionState.NAVIGATING
                and f.tracking_node.manager.state == TrackingState.NAVIGATING
            ),
            timeout=4.0,
            dist=1.4,
            offset=0.0,
        )
        f.watchdog_cmds.clear()
        for _ in range(12):
            f.emit_obs(dist=1.4, offset=0.0)
            f.emit_cmd(vx=0.30, wz=0.0)
            time.sleep(0.05)
        assert any(vx > 0.10 for vx, _, _ in f.watchdog_cmds)

        # Flow 9: Mission completion (NavigateToPose SUCCEEDED) -> IDLE / ARRIVED and strict zero
        f.server.complete_next_event.set()
        assert f.wait_for(
            lambda: f.nav_node.state == MissionState.IDLE,
            timeout=4.0,
            dist=1.4,
        )
        time.sleep(0.15)
        f.watchdog_cmds.clear()
        for _ in range(6):
            f.emit_cmd(vx=0.30, wz=0.10)
            time.sleep(0.05)
        assert f.watchdog_cmds and all(c == (0.0, 0.0, 0.0) for c in f.watchdog_cmds)
    finally:
        f.shutdown()


def test_mission_flow_7_observation_loss_wait_recovery_and_abort():
    """Flow 7: Brief loss -> WAITING_FOR_PASSENGER -> recovery; prolonged loss -> ABORTING -> cancel."""
    f = RealPipelineFixture("acc_pipeline_loss")
    try:
        f.lock_passenger()
        f.command_destination_and_start("Dẫn tôi đến cổng B1")

        # 7a. Brief loss (> 0.40s, < 1.20s): enters WAITING_FOR_PASSENGER, zero velocity, then recovers
        t0 = time.time()
        while time.time() - t0 < 0.70:
            f.emit_obs(present=False)
            f.emit_cmd(vx=0.30, wz=0.0)
            time.sleep(0.05)
        assert f.tracking_node.manager.state == TrackingState.WAITING_FOR_PASSENGER
        assert f.watchdog_cmds and f.watchdog_cmds[-1] == (0.0, 0.0, 0.0)

        # Passenger returns before abort timeout -> recovers to NAVIGATING
        assert f.wait_for(
            lambda: f.tracking_node.manager.state == TrackingState.NAVIGATING,
            timeout=3.0,
            dist=1.5,
            present=True,
        )

        # 7b. Prolonged loss (> 1.20s): transitions to ABORTING -> Nav2 goal canceled -> strict zero
        ok_abort = f.wait_for(
            lambda: f.tracking_node.manager.state == TrackingState.ABORTING or f.server.cancel_count >= 1,
            timeout=4.0,
            present=False,
        )
        assert ok_abort
        assert f.wait_for(lambda: f.server.cancel_count >= 1, timeout=3.0, present=False)
        assert f.wait_for(lambda: f.nav_node.state == MissionState.IDLE, timeout=3.0, present=False)
        time.sleep(0.15)
        f.watchdog_cmds.clear()
        for _ in range(6):
            f.emit_cmd(vx=0.30, wz=0.10)
            time.sleep(0.05)
        assert f.watchdog_cmds and all(c == (0.0, 0.0, 0.0) for c in f.watchdog_cmds)
    finally:
        f.shutdown()


def test_mission_flow_8_user_cancel_via_voice():
    """Flow 8: User cancels active escort via Vietnamese Voice ("Hủy chuyến đi")."""
    f = RealPipelineFixture("acc_pipeline_cancel")
    try:
        f.lock_passenger()
        f.command_destination_and_start("Dẫn tôi đến cổng B1")

        f.say_text("Hủy chuyến đi")
        assert f.wait_for(lambda: f.server.cancel_count >= 1, timeout=4.0, dist=1.5)
        assert f.wait_for(lambda: f.nav_node.state == MissionState.IDLE, timeout=4.0, dist=1.5)
        time.sleep(0.15)
        f.watchdog_cmds.clear()
        for _ in range(6):
            f.emit_obs(dist=1.5)
            f.emit_cmd(vx=0.30, wz=0.10)
            time.sleep(0.05)
        assert f.watchdog_cmds and all(c == (0.0, 0.0, 0.0) for c in f.watchdog_cmds)
    finally:
        f.shutdown()
