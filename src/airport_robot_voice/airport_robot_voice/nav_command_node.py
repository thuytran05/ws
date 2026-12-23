"""
Cổng điều phối nhiệm vụ Nav2 và quản lý trạng thái di chuyển (NavCommandNode).
Hoàn thiện kiến trúc máy trạng thái, đồng bộ vòng đời Action Nav2, chọn đích
bằng ComputePathToPose (Giai đoạn 1 & 2), và liên kết TTS (Giai đoạn 3).

Đặc tính chính:
- Tách biệt rõ ràng 3 pha hủy/dừng: Gửi yêu cầu -> Server chấp nhận -> Terminal result.
- Xử lý máy trạng thái an toàn khi server từ chối hủy (revert state, cảnh báo, chặn resume/replace).
- Phân lập phiên chọn đường planner (resolution_id, candidate_attempt_id) chống callback muộn.
- Hỗ trợ đổi đích (replace) sang category nhóm điểm với logic planner tương đương.
- Hỗ trợ pause/resume trong lúc đang RESOLVING với dữ liệu category được bảo toàn.
- Xác thực toạ độ hữu hạn (x, y, yaw) và đúng frame_id ('map').
- Tích hợp timeout cho acceptance, cancel response, planner candidates, tts_ack.
- Độc lập với voice: công bố trạng thái qua /voice/nav_state (QoS Transient Local).
"""

import collections
import copy
import json
import math
import re
import os
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from action_msgs.msg import GoalStatus
from unique_identifier_msgs.msg import UUID as MsgUUID
from ament_index_python.packages import get_package_share_directory


SUPPORTED_CATEGORY_POLICIES = frozenset({'shortest_path'})


class MissionState:
    IDLE = 'IDLE'
    RESOLVING = 'RESOLVING'
    ANNOUNCING = 'ANNOUNCING'
    STARTING = 'STARTING'
    NAVIGATING = 'NAVIGATING'
    PAUSED = 'PAUSED'
    CANCELING = 'CANCELING'


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def compute_path_length(path_msg) -> float:
    """Tính tổng khoảng cách euclidean dọc theo toàn bộ các pose trong Path."""
    if not path_msg or not hasattr(path_msg, 'poses') or len(path_msg.poses) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(path_msg.poses)):
        p1 = path_msg.poses[i - 1].pose.position
        p2 = path_msg.poses[i].pose.position
        dx = p2.x - p1.x
        dy = p2.y - p1.y
        total += math.sqrt(dx * dx + dy * dy)
    return total


class GoalAttemptRecord:
    """Bản ghi theo dõi vòng đời từng attempt gửi goal tới Nav2."""
    def __init__(self, attempt_id: str, mission_id: str, target_id: str = None, target_name: str = None, session_id: str = None):
        self.attempt_id = attempt_id
        self.mission_id = mission_id
        self.target_id = target_id
        self.target_name = target_name
        self.session_id = session_id
        self.created_at = time.time()
        self.goal_handle = None
        self.nav2_uuid = None
        self.state = 'SENDING'  # SENDING, ACCEPTED, REJECTED, CANCEL_REQUESTED, CANCEL_ACCEPTED, CANCEL_REJECTED, TERMINAL_CONFIRMED, UNCONFIRMED_TERMINAL
        self.is_terminal_confirmed = False
        self.terminal_status = None
        self.cancel_on_accept = False


class NavCommandNode(Node):
    def __init__(self, **kwargs):
        super().__init__('nav_command_node', **kwargs)

        share = os.path.join(os.path.dirname(__file__), '..', 'config')
        try:
            share = os.path.join(get_package_share_directory('airport_robot_voice'), 'config')
        except Exception:
            pass

        self.declare_parameter('places_file', os.path.join(share, 'places.json'))
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('nav_action_name', 'navigate_to_pose')
        self.declare_parameter('planner_action_name', 'compute_path_to_pose')
        self.declare_parameter('nav_timeout_sec', 5.0)
        self.declare_parameter('planner_timeout_sec', 3.0)
        self.declare_parameter('tts_ack_timeout_sec', 4.0)
        self.declare_parameter('feedback_freshness_sec', 5.0)
        self.declare_parameter('cancel_timeout_sec', 3.0)
        self.declare_parameter('goal_acceptance_timeout_sec', 4.0)
        self.declare_parameter('cancel_terminal_timeout_sec', 4.0)
        self.declare_parameter('tts_policy', 'flexible')  # 'strict' | 'flexible'
        self.declare_parameter('enable_escort', False)
        self.declare_parameter('session_state_topic', '/tracking/session_state')
        self.declare_parameter('safety_request_topic', '/tracking/safety_request')
        self.declare_parameter('nav_status_topic', '/voice/nav_status')
        self.declare_parameter('guard_status_topic', '/tracking/guard_status')
        self.declare_parameter('watchdog_status_topic', '/tracking/watchdog_status')
        self.declare_parameter('escort_heartbeat_timeout_sec', 1.0)
        self.declare_parameter('publish_rviz_markers', True)
        self.declare_parameter('map_id', 'turtlebot3_world')
        self.declare_parameter('admin_write_enabled', True)
        self.declare_parameter('manual_drive_hold_timeout_sec', 0.35)
        self.declare_parameter('manual_max_linear_x', 0.30)
        self.declare_parameter('manual_max_reverse_linear_x', 0.15)
        self.declare_parameter('manual_reverse_enabled', True)
        self.declare_parameter('manual_max_angular_z', 0.20)
        self.declare_parameter('manual_teleop_cmd_topic', '/tracking/manual_teleop_cmd')
        self.declare_parameter('final_yaw_align_xy_tolerance_m', 0.25)
        self.declare_parameter('final_yaw_align_max_drift_m', 0.60)
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)

        places_path = self.get_parameter('places_file').value
        self._places_path = os.path.realpath(str(places_path))
        self._places_file_name = os.path.basename(str(places_path))
        self.map_id = str(self.get_parameter('map_id').value)
        is_sim_catalog = (self._places_file_name == 'places_sim.json')
        self.admin_write_enabled = bool(self.get_parameter('admin_write_enabled').value) and is_sim_catalog
        self.manual_drive_hold_timeout_sec = float(self.get_parameter('manual_drive_hold_timeout_sec').value)
        self.manual_max_linear_x = float(self.get_parameter('manual_max_linear_x').value)
        self.manual_max_reverse_linear_x = float(self.get_parameter('manual_max_reverse_linear_x').value)
        self.manual_reverse_enabled = bool(self.get_parameter('manual_reverse_enabled').value)
        self.manual_max_angular_z = float(self.get_parameter('manual_max_angular_z').value)
        self.manual_teleop_cmd_topic = str(self.get_parameter('manual_teleop_cmd_topic').value)
        self.final_yaw_align_xy_tolerance_m = float(self.get_parameter('final_yaw_align_xy_tolerance_m').value)
        self.final_yaw_align_max_drift_m = float(self.get_parameter('final_yaw_align_max_drift_m').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.nav_action_name = self.get_parameter('nav_action_name').value
        self.planner_action_name = self.get_parameter('planner_action_name').value
        self.nav_timeout = float(self.get_parameter('nav_timeout_sec').value)
        self.planner_timeout = float(self.get_parameter('planner_timeout_sec').value)
        self.tts_ack_timeout = float(self.get_parameter('tts_ack_timeout_sec').value)
        self.feedback_freshness_sec = float(self.get_parameter('feedback_freshness_sec').value)
        self.cancel_timeout_sec = float(self.get_parameter('cancel_timeout_sec').value)
        self.goal_acceptance_timeout_sec = float(self.get_parameter('goal_acceptance_timeout_sec').value)
        self.cancel_terminal_timeout_sec = float(self.get_parameter('cancel_terminal_timeout_sec').value)
        self.tts_policy = str(self.get_parameter('tts_policy').value)
        self.enable_escort = bool(self.get_parameter('enable_escort').value)
        self.session_state_topic = str(self.get_parameter('session_state_topic').value)
        self.safety_request_topic = str(self.get_parameter('safety_request_topic').value)
        self.nav_status_topic = str(self.get_parameter('nav_status_topic').value)
        self.guard_status_topic = str(self.get_parameter('guard_status_topic').value)
        self.watchdog_status_topic = str(self.get_parameter('watchdog_status_topic').value)
        self.escort_heartbeat_timeout = float(self.get_parameter('escort_heartbeat_timeout_sec').value)
        self.publish_rviz_markers = bool(self.get_parameter('publish_rviz_markers').value)

        with open(self._places_path, 'r', encoding='utf-8') as f:
            db = json.load(f)
            self._places_db = db
            self._catalog_revision = int(db.get('revision', 1))
            self.places = db.get('places', {})
            self.categories = db.get('categories', {})

        # Máy trạng thái & Danh tính duy nhất theo phiên
        self.state = MissionState.IDLE
        self._session_start_ms = int(time.time() * 1000)
        self._mission_counter = 0
        self._goal_attempt_counter = 0
        self._speech_counter = 0

        self._current_mission_id = None
        self._current_request_id = None
        self._current_client_request_id = None
        self._active_request_id = None
        self._current_goal_attempt_id = None
        self._current_target_key = None
        self._current_target_name = None
        self._current_target_pose = None
        self._last_terminal_mission = None
        self._ui_request_cache = collections.OrderedDict()
        self._admin_request_cache = collections.OrderedDict()
        self._latest_map_grid = None
        self._manual_session = None
        self._rejected_press_ids = collections.OrderedDict()
        self._completed_press_ids = collections.OrderedDict()
        self._latest_odom_vx = 0.0
        self._latest_odom_vy = 0.0
        self._latest_odom_wz = 0.0
        self._latest_odom_mono = 0.0
        self._last_manual_sig = None

        # Quản lý Escort Tracking Session (Phase 9 & Escort Pause/Resume)
        self._current_session_id = None
        self._latest_session_state = None
        self._last_session_state_mono = None
        self._latest_guard_status = None
        self._last_guard_status_mono = None
        self._latest_watchdog_status = None
        self._last_watchdog_status_mono = None
        self._escort_user_paused = False
        self._pause_confirmed = False
        self._resuming_from_pause = False
        self._pending_pause_req_id = None
        self._pending_pause_client_req_id = None
        self._pending_resume_req_id = None
        self._pending_resume_client_req_id = None
        self._seen_abort_requests = set()
        self._last_abort_info = {}
        self._current_abort_request_id = None

        self._active_goal_handle = None
        self._final_xy_reached = False
        self._final_xy_attempt_id = None
        self._final_xy_max_drift_m = 0.0
        self._pending_goal_future = None
        self._cancelled_attempts = set()
        self._revoked_attempts = set()
        self._unresolved_attempts = set()
        self._unconfirmed_terminal = False
        self._attempts = {}  # Dict[str, GoalAttemptRecord]

        # Quản lý Resolving (Planner)
        self._resolving_active = False
        self._resolution_counter = 0
        self._current_resolution_id = None
        self._current_cand_attempt_id = None
        self._planner_eval = None
        self._planner_candidate_timer = None
        self._paused_resolution = None  # Lưu category khi pause trong lúc RESOLVING
        self._confirmed_path = None     # Đường đi đã chốt để đồng bộ hiển thị RViz trước khi chạy

        # Quản lý Announcing (TTS)
        self._pending_speech_id = None
        self._tts_timeout_timer = None

        # Quản lý Replace
        self._pending_replace_target = None
        self._pending_replace_category = None
        self._pending_replace_req_id = None

        # Quản lý Timers gắn định danh attempt / operation
        self._acceptance_timeout_timer = None
        self._acceptance_timer_attempt = None
        self._cancel_response_timer = None
        self._cancel_response_timer_attempt = None
        self._cancel_terminal_timer = None
        self._cancel_terminal_timer_attempt = None
        self._tts_timeout_timer = None
        self._tts_timer_speech_id = None

        # Feedback
        self._distance_remaining = None
        self._eta_seconds = None
        self._last_feedback_time = None

        # Cache chống trùng lặp request_id (LRU 200 items)
        self._processed_requests = collections.OrderedDict()

        # Action clients
        self.nav_client = ActionClient(self, NavigateToPose, self.nav_action_name)
        self.planner_client = ActionClient(self, ComputePathToPose, self.planner_action_name)

        # Publishers & Subscribers
        qos_transient = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.pub_nav_state = self.create_publisher(String, '/voice/nav_state', qos_transient)
        self.pub_places_catalog = self.create_publisher(String, '/voice/places_catalog', qos_transient)
        self.pub_places_admin_result = self.create_publisher(String, '/voice/places_admin_result', QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.RELIABLE))
        qos_manual = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_manual_drive_result = self.create_publisher(String, '/voice/manual_drive_result', qos_manual)
        self.pub_manual_teleop_cmd = self.create_publisher(String, self.manual_teleop_cmd_topic, qos_manual)
        self.pub_ui_status = self.create_publisher(String, '/voice/ui_status', qos_transient)
        self.pub_feedback = self.create_publisher(String, '/voice/feedback', 10)
        self.pub_say = self.create_publisher(String, '/voice/say', 10)
        self.pub_tts_cancel = self.create_publisher(String, '/voice/tts_cancel', 10)
        self.pub_voice_text = self.create_publisher(String, '/voice/text', 10)

        # Publishers hiển thị điểm đến & đường đi đã chốt cho RViz (tách khỏi đường thử nghiệm)
        self.pub_confirmed_goal = self.create_publisher(PoseStamped, '/voice/confirmed_goal', qos_transient)
        self.pub_confirmed_path = self.create_publisher(Path, '/voice/confirmed_path', qos_transient)
        self.pub_confirmed_markers = self.create_publisher(MarkerArray, '/voice/confirmed_goal_marker', qos_transient)
        self.pub_planner_debug_markers = self.create_publisher(MarkerArray, '/voice/planner_debug_markers', qos_transient)

        # Escort tracking integration pub/sub
        qos_safety = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.pub_nav_status = self.create_publisher(String, self.nav_status_topic, qos_transient)
        self.create_subscription(String, self.session_state_topic, self.on_session_state, qos_transient)
        self.create_subscription(String, self.safety_request_topic, self.on_safety_request, qos_safety)
        self.create_subscription(String, self.guard_status_topic, self.on_guard_status, 10)
        self.create_subscription(String, self.watchdog_status_topic, self.on_watchdog_status, 10)

        self.create_subscription(String, '/voice/intent', self.on_intent, 10)
        self.create_subscription(String, '/voice/ui_request', self.on_ui_request, qos_safety)
        self.create_subscription(String, '/voice/places_admin_request', self.on_places_admin_request, qos_safety)
        self.create_subscription(OccupancyGrid, '/map', self._on_map_grid, qos_transient)
        self.create_subscription(String, '/voice/manual_drive', self.on_manual_drive, qos_safety)
        self.create_subscription(Odometry, '/odom', self._on_odom_manual, 10)
        self.create_subscription(Bool, '/voice/speaking', self.on_speaking, 10)
        self.create_subscription(String, '/voice/tts_ack', self.on_tts_ack, 10)

        # Heartbeat timer (1.0s) để duy trì /voice/nav_state latched và fresh heartbeat cho intent_node
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._heartbeat_timer = self.create_timer(1.0, self.publish_state, clock=self._steady_clock)
        self._manual_drive_timer = self.create_timer(0.05, self._on_manual_drive_tick, clock=self._steady_clock)
        self._final_xy_timer = self.create_timer(0.10, self._check_final_xy_align, clock=self._steady_clock)

        # Công bố danh mục điểm đến và trạng thái ban đầu sạch sẽ cho các subscriber kết nối muộn
        self._clear_destination_visuals(clear_debug=True)
        self.publish_places_catalog()
        self.publish_state()
        self.get_logger().info('NavCommandNode đã khởi động và sẵn sàng.')

    # ------------------------------------------------------------------
    # Đồng bộ hiển thị điểm đến & đường đi trên RViz
    # ------------------------------------------------------------------
    def _build_confirmed_goal_markers(self, action_type: int) -> MarkerArray:
        ma = MarkerArray()
        now_msg = self.get_clock().now().to_msg()
        frame = (self._current_target_pose.header.frame_id or self.frame_id) if self._current_target_pose else self.frame_id

        if action_type != Marker.ADD:
            clear_m = Marker()
            clear_m.header.frame_id = frame
            clear_m.header.stamp = now_msg
            clear_m.ns = 'voice_confirmed_goal'
            clear_m.id = 0
            clear_m.action = Marker.DELETEALL
            ma.markers = [clear_m]
            return ma

        pin = Marker()
        pin.header.frame_id = frame
        pin.header.stamp = now_msg
        pin.ns = 'voice_confirmed_goal'
        pin.id = 0
        pin.type = Marker.CYLINDER
        pin.action = Marker.ADD

        arrow = Marker()
        arrow.header.frame_id = frame
        arrow.header.stamp = now_msg
        arrow.ns = 'voice_confirmed_goal'
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD

        label = Marker()
        label.header.frame_id = frame
        label.header.stamp = now_msg
        label.ns = 'voice_confirmed_goal'
        label.id = 2
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD

        if self._current_target_pose is not None:
            orig_pose = self._current_target_pose.pose
            pin.pose = copy.deepcopy(orig_pose)
            pin.pose.position.z = 0.15
            pin.scale.x = 0.28
            pin.scale.y = 0.28
            pin.scale.z = 0.30
            pin.color.r = 0.10
            pin.color.g = 0.85
            pin.color.b = 0.25
            pin.color.a = 0.90

            arrow.pose = copy.deepcopy(orig_pose)
            arrow.pose.position.z = 0.18
            arrow.scale.x = 0.55
            arrow.scale.y = 0.10
            arrow.scale.z = 0.10
            arrow.color.r = 0.05
            arrow.color.g = 0.95
            arrow.color.b = 0.35
            arrow.color.a = 0.95

            label.pose.position.x = float(orig_pose.position.x)
            label.pose.position.y = float(orig_pose.position.y)
            label.pose.position.z = 0.72
            label.pose.orientation.w = 1.0
            label.scale.z = 0.22
            label.color.r = 0.05
            label.color.g = 0.65
            label.color.b = 0.15
            label.color.a = 0.0
            target_id = self._current_target_key or ''
            target_name = self._current_target_name or target_id
            label.text = f'ĐÃ CHỐT: {target_name} ({target_id})'

        ma.markers = [pin, arrow, label]
        return ma

    def _publish_planner_debug_markers(self, paths_by_key: dict, results_by_key: dict, chosen_key: str = None):
        if not self.publish_rviz_markers:
            return
        ma = MarkerArray()
        clear_marker = Marker()
        clear_marker.header.frame_id = self.frame_id
        clear_marker.header.stamp = self.get_clock().now().to_msg()
        clear_marker.ns = 'voice_trial_candidates'
        clear_marker.id = 0
        clear_marker.action = Marker.DELETEALL
        ma.markers.append(clear_marker)

        now_msg = self.get_clock().now().to_msg()
        marker_id = 1
        for cand_key, length in results_by_key.items():
            path_msg = paths_by_key.get(cand_key)
            is_winner = (cand_key == chosen_key)
            frame = (path_msg.header.frame_id if path_msg and path_msg.header.frame_id else self.frame_id)
            if path_msg and getattr(path_msg, 'poses', None):
                line = Marker()
                line.header.frame_id = frame
                line.header.stamp = now_msg
                line.ns = 'voice_trial_candidates'
                line.id = marker_id
                marker_id += 1
                line.type = Marker.LINE_STRIP
                line.action = Marker.ADD
                line.scale.x = 0.06 if is_winner else 0.03
                if is_winner:
                    line.color.r, line.color.g, line.color.b, line.color.a = 0.10, 0.85, 0.25, 0.95
                else:
                    line.color.r, line.color.g, line.color.b, line.color.a = 0.95, 0.55, 0.10, 0.55
                for ps in path_msg.poses:
                    pt = Point()
                    pt.x = ps.pose.position.x
                    pt.y = ps.pose.position.y
                    pt.z = 0.06 if is_winner else 0.03
                    line.points.append(pt)
                ma.markers.append(line)

            place = self.places.get(cand_key, {})
            lbl = Marker()
            lbl.header.frame_id = frame
            lbl.header.stamp = now_msg
            lbl.ns = 'voice_trial_candidates'
            lbl.id = marker_id
            marker_id += 1
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = float(place.get('x', 0.0))
            lbl.pose.position.y = float(place.get('y', 0.0))
            lbl.pose.position.z = 0.45 if is_winner else 0.30
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.18 if is_winner else 0.14
            if is_winner:
                lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 0.10, 0.85, 0.25, 1.0
                lbl.text = f'[CHỌN] {cand_key}: {length:.2f}m'
            else:
                lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 0.95, 0.55, 0.10, 0.85
                lbl.text = f'[THỬ] {cand_key}: {length:.2f}m'
            ma.markers.append(lbl)

        self.pub_planner_debug_markers.publish(ma)

    def _publish_confirmed_destination_visuals(self):
        if self._current_target_pose is None:
            return
        now_msg = self.get_clock().now().to_msg()
        goal_msg = PoseStamped()
        goal_msg.header.frame_id = self._current_target_pose.header.frame_id or self.frame_id
        goal_msg.header.stamp = now_msg
        goal_msg.pose = copy.deepcopy(self._current_target_pose.pose)
        self.pub_confirmed_goal.publish(goal_msg)

        if self.publish_rviz_markers:
            ma = self._build_confirmed_goal_markers(Marker.ADD)
            self.pub_confirmed_markers.publish(ma)

        if self._confirmed_path is not None and getattr(self._confirmed_path, 'poses', None):
            confirmed_path = Path()
            confirmed_path.header.frame_id = self._confirmed_path.header.frame_id or self.frame_id
            confirmed_path.header.stamp = now_msg
            confirmed_path.poses = list(self._confirmed_path.poses)
        else:
            confirmed_path = Path()
            confirmed_path.header.frame_id = goal_msg.header.frame_id
            confirmed_path.header.stamp = now_msg
            confirmed_path.poses = []

        self.pub_confirmed_path.publish(confirmed_path)

    def _clear_preview_path(self):
        """Xóa đường preview (/voice/confirmed_path) khi bắt đầu điều hướng chính thức hoặc dọn dẹp."""
        self._confirmed_path = None
        empty_path = Path()
        empty_path.header.frame_id = self.frame_id
        empty_path.header.stamp = self.get_clock().now().to_msg()
        empty_path.poses = []
        self.pub_confirmed_path.publish(empty_path)

    def _clear_destination_visuals(self, clear_debug: bool = True):
        now_msg = self.get_clock().now().to_msg()
        if self.publish_rviz_markers:
            ma = self._build_confirmed_goal_markers(Marker.DELETEALL)
            self.pub_confirmed_markers.publish(ma)
            if clear_debug:
                dma = MarkerArray()
                dm = Marker()
                dm.header.frame_id = self.frame_id
                dm.header.stamp = now_msg
                dm.ns = 'voice_trial_candidates'
                dm.id = 0
                dm.action = Marker.DELETEALL
                dma.markers = [dm]
                self.pub_planner_debug_markers.publish(dma)

        self._clear_preview_path()

        # Vô hiệu hóa bản tin TransientLocal trên /voice/confirmed_goal (frame_id rỗng)
        # kết hợp cùng confirmed_goal_valid=False trong /voice/nav_state khi IDLE.
        invalid_goal = PoseStamped()
        invalid_goal.header.frame_id = ''
        self.pub_confirmed_goal.publish(invalid_goal)

    def _clear_target_and_visuals(self, clear_debug: bool = True):
        """Xóa marker/path trên RViz và reset thông tin đích hiện tại."""
        self._clear_destination_visuals(clear_debug=clear_debug)
        self._current_target_key = None
        self._current_target_name = None
        self._current_target_pose = None

    def destroy_node(self):
        if hasattr(self, '_heartbeat_timer') and self._heartbeat_timer:
            try:
                self._heartbeat_timer.cancel()
                self.destroy_timer(self._heartbeat_timer)
            except Exception:
                pass
        self._cancel_tts_timeout_timer()
        self._cancel_planner_candidate_timer()
        self._stop_acceptance_timer()
        self._stop_cancel_timer()
        super().destroy_node()

    def has_unresolved_goals(self, ignore_attempt_id: str = None) -> bool:
        """Kiểm tra xem còn attempt nào chưa được xác nhận terminal hay không."""
        if ignore_attempt_id is None:
            return len(self._unresolved_attempts) > 0 or any(not att.is_terminal_confirmed for att in self._attempts.values())
        return (
            any(aid != ignore_attempt_id for aid in self._unresolved_attempts)
            or any(aid != ignore_attempt_id and not att.is_terminal_confirmed for aid, att in self._attempts.items())
        )

    def _mark_pending_goals_for_cancel(self):
        """Đánh dấu mọi attempt chưa xác nhận terminal cần hủy ngay nếu Nav2 phản hồi chấp nhận muộn."""
        if self._current_goal_attempt_id:
            self._cancelled_attempts.add(self._current_goal_attempt_id)
            cur_rec = self._attempts.get(self._current_goal_attempt_id)
            if cur_rec and not cur_rec.is_terminal_confirmed:
                cur_rec.cancel_on_accept = True
        for aid in list(self._unresolved_attempts):
            self._cancelled_attempts.add(aid)
            rec = self._attempts.get(aid)
            if rec and not rec.is_terminal_confirmed:
                rec.cancel_on_accept = True
        for aid, rec in self._attempts.items():
            if not rec.is_terminal_confirmed:
                self._cancelled_attempts.add(aid)
                rec.cancel_on_accept = True

    def _has_inflight_or_unresolved_goals(self) -> bool:
        """Trả về True nếu còn goal đang chờ response, còn active handle hoặc còn attempt chưa terminal."""
        return (
            self.has_unresolved_goals()
            or self._pending_goal_future is not None
            or self._active_goal_handle is not None
            or self._unconfirmed_terminal
        )

    def _get_or_create_attempt(self, attempt_id: str, mission_id: str = None, session_id: str = None) -> GoalAttemptRecord:
        if attempt_id not in self._attempts:
            self._attempts[attempt_id] = GoalAttemptRecord(
                attempt_id=attempt_id,
                mission_id=mission_id or self._current_mission_id,
                target_id=self._current_target_key,
                target_name=self._current_target_name,
                session_id=session_id or self._current_session_id
            )
            self._unresolved_attempts.add(attempt_id)
        return self._attempts[attempt_id]

    def _confirm_attempt_terminal(self, attempt_id: str, status: int):
        rec = self._attempts.get(attempt_id)
        if rec:
            rec.is_terminal_confirmed = True
            rec.terminal_status = status
            if rec.state != 'REJECTED':
                rec.state = 'TERMINAL_CONFIRMED'
        self._unresolved_attempts.discard(attempt_id)
        if not self.has_unresolved_goals():
            self._unconfirmed_terminal = False

    def _mark_attempt_unconfirmed(self, attempt_id: str, status: int = GoalStatus.STATUS_UNKNOWN):
        rec = self._get_or_create_attempt(attempt_id)
        if rec.is_terminal_confirmed:
            self.get_logger().info(
                f'[{attempt_id}] Attempt đã có terminal xác nhận (status={rec.terminal_status}), '
                f'bỏ qua đánh dấu unconfirmed từ callback muộn/lặp.'
            )
            return
        rec.is_terminal_confirmed = False
        rec.terminal_status = status
        rec.state = 'UNCONFIRMED_TERMINAL'
        self._unresolved_attempts.add(attempt_id)
        self._unconfirmed_terminal = True

    # ------------------------------------------------------------------
    # Giao tiếp giọng nói và sự kiện
    # ------------------------------------------------------------------
    def say(self, text: str, speech_id: str = None, mission_id: str = None):
        """Phát thông điệp ra /voice/say. Hỗ trợ JSON payload kèm speech_id để theo dõi ack."""
        if not speech_id:
            self._speech_counter += 1
            speech_id = f"sp_{self._speech_counter}_{int(time.time() * 1000) % 100000}"

        payload = {
            'speech_id': speech_id,
            'text': text,
            'mission_id': mission_id or self._current_mission_id,
            'timestamp': time.time()
        }
        self.pub_say.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        return speech_id

    def cancel_tts(self, speech_id: str = None, mission_id: str = None):
        """Gửi thông báo vô hiệu hóa câu nói trong hàng đợi TTS khi có lệnh cancel/replace."""
        payload = {'speech_id': speech_id, 'mission_id': mission_id}
        self.pub_tts_cancel.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def on_speaking(self, msg: Bool):
        pass

    def on_tts_ack(self, msg: String):
        """Nhận phản hồi từ TTS Node. Kiểm tra speech_id, mission_id, và status trước khi xuất phát."""
        try:
            ack = json.loads(msg.data)
            ack_speech_id = ack.get('speech_id')
            ack_mission_id = ack.get('mission_id')
            status = ack.get('status', 'COMPLETED')
            engine = ack.get('engine', 'log')
            audio_played = ack.get('audio_played', False)
        except Exception:
            return

        if self.state == MissionState.ANNOUNCING and ack_speech_id == self._pending_speech_id:
            # Kiểm tra mission_id nếu có
            if ack_mission_id and ack_mission_id != self._current_mission_id:
                self.get_logger().warn(f'Bỏ qua TTS ACK vì mission_id không khớp: {ack_mission_id} != {self._current_mission_id}')
                return

            if status == 'CANCELLED_BEFORE_PLAYBACK':
                self.get_logger().info(f'Thông báo [{ack_speech_id}] đã bị hủy trước khi phát.')
                self._stop_tts_timeout_timer(ack_speech_id)
                self._pending_speech_id = None
                # Không được để node mắc lại ANNOUNCING sau khi timer đã dừng
                if self._pending_replace_target or self._pending_replace_category:
                    self._execute_pending_replace()
                elif self.state == MissionState.PAUSED and not self._pause_confirmed:
                    self._transition_to_paused()
                elif self.state == MissionState.CANCELING:
                    self._transition_to_cancelled()
                else:
                    self.state = MissionState.IDLE
                    self.publish_state()
                return

            if status == 'DROPPED_QUEUE_FULL':
                self.get_logger().warn(f'Thông báo [{ack_speech_id}] bị DROPPED_QUEUE_FULL.')
                self._stop_tts_timeout_timer(ack_speech_id)
                self._pending_speech_id = None
                if self.tts_policy == 'strict':
                    self.say('Hệ thống âm thanh bận, không thể phát thông báo.')
                    self._clear_target_and_visuals(clear_debug=True)
                    self.state = MissionState.IDLE
                    self.publish_state()
                    self.publish_feedback('FAILED', 'TTS_DROPPED_QUEUE_FULL', 'Hàng đợi âm thanh đầy')
                    return
                else:
                    self.publish_feedback('WARNING', 'TTS_DROPPED_QUEUE_FULL_FALLBACK', 'Hàng đợi âm thanh đầy, tiếp tục gửi goal')
                    self.state = MissionState.STARTING
                    self.publish_state()
                    self.send_nav_goal()
                    return

            is_error = status.startswith('ERROR_')
            is_playback_warning = (status == 'WARNING_NO_PLAYER' or status.startswith('WARNING_PLAYBACK_'))
            is_unplayed = (engine != 'log' and not audio_played)

            if is_error or is_playback_warning or (self.tts_policy == 'strict' and is_unplayed):
                self.get_logger().warn(f'Thông báo [{ack_speech_id}] gặp sự cố phát âm: status={status}, played={audio_played}, engine={engine}')
                self._stop_tts_timeout_timer(ack_speech_id)
                self._pending_speech_id = None
                if self.tts_policy == 'strict':
                    self._clear_target_and_visuals(clear_debug=True)
                    self.state = MissionState.IDLE
                    self.publish_state()
                    self.publish_feedback('FAILED', f'TTS_{status}', f'Lỗi hoặc không phát được âm thanh trong chế độ strict (status={status})')
                    return
                else:
                    self.publish_feedback('WARNING', f'TTS_{status}_FALLBACK', f'Sự cố âm thanh ({status}), tiếp tục gửi goal')
                    self.state = MissionState.STARTING
                    self.publish_state()
                    self.send_nav_goal()
                    return

            self.get_logger().info(f'Nhận được TTS ACK hợp lệ cho [{ack_speech_id}] (status={status}, played={audio_played}). Tiến hành gửi goal Nav2.')
            self._stop_tts_timeout_timer(ack_speech_id)
            self._pending_speech_id = None
            self.state = MissionState.STARTING
            self.publish_state()
            self.send_nav_goal()

    def _start_tts_timeout_timer(self, expected_speech_id: str):
        self._stop_tts_timeout_timer()
        self._tts_timer_speech_id = expected_speech_id
        self._tts_timeout_timer = self.create_timer(
            self.tts_ack_timeout,
            lambda: self._on_tts_ack_timeout(expected_speech_id),
            clock=self._steady_clock
        )

    def _stop_tts_timeout_timer(self, speech_id: str = None):
        if speech_id is not None and self._tts_timer_speech_id != speech_id:
            return
        if hasattr(self, '_tts_timeout_timer') and self._tts_timeout_timer:
            try:
                self._tts_timeout_timer.cancel()
                self.destroy_timer(self._tts_timeout_timer)
            except Exception:
                pass
            self._tts_timeout_timer = None
            self._tts_timer_speech_id = None

    def _cancel_tts_timeout_timer(self):
        self._stop_tts_timeout_timer()

    def _on_tts_ack_timeout(self, expected_speech_id: str):
        self._stop_tts_timeout_timer(expected_speech_id)
        if self.state != MissionState.ANNOUNCING or self._pending_speech_id != expected_speech_id:
            return

        if self.tts_policy == 'strict':
            self.get_logger().error(f"Timeout ({self.tts_ack_timeout}s) chờ tts_ack cho [{expected_speech_id}] ở chế độ strict. Hủy gửi goal!")
            self._pending_speech_id = None
            self._clear_target_and_visuals(clear_debug=True)
            self.state = MissionState.IDLE
            self.publish_state()
            self.publish_feedback('FAILED', 'TTS_TIMEOUT_STRICT_ABORT', 'Không nhận được xác nhận âm thanh trong chế độ strict')
            return

        self.get_logger().warn(f"Timeout ({self.tts_ack_timeout}s) chờ tts_ack cho [{expected_speech_id}] ở chế độ flexible. Tiếp tục gửi goal fallback.")
        self._pending_speech_id = None
        self.publish_feedback('WARNING', 'TTS_TIMEOUT_FALLBACK', 'Tiếp tục gửi goal dù TTS không phản hồi')
        self.state = MissionState.STARTING
        self.publish_state()
        self.send_nav_goal()

    # ------------------------------------------------------------------
    # Timer cho Acceptance, Cancel Response và Cancel Terminal
    # ------------------------------------------------------------------
    def _start_acceptance_timer(self, attempt_id: str):
        self._stop_acceptance_timer()
        self._acceptance_timer_attempt = attempt_id
        self._acceptance_timeout_timer = self.create_timer(
            self.goal_acceptance_timeout_sec,
            lambda: self._on_acceptance_timeout(attempt_id),
            clock=self._steady_clock
        )

    def _stop_acceptance_timer(self, attempt_id: str = None):
        if attempt_id is not None and self._acceptance_timer_attempt != attempt_id:
            return
        if hasattr(self, '_acceptance_timeout_timer') and self._acceptance_timeout_timer:
            try:
                self._acceptance_timeout_timer.cancel()
                self.destroy_timer(self._acceptance_timeout_timer)
            except Exception:
                pass
            self._acceptance_timeout_timer = None
            self._acceptance_timer_attempt = None

    def _on_acceptance_timeout(self, attempt_id: str):
        self._stop_acceptance_timer(attempt_id)
        # Đánh dấu attempt này bị thu hồi để nếu server accept muộn thì lập tức hủy
        self._revoked_attempts.add(attempt_id)
        self._cancelled_attempts.add(attempt_id)
        rec = self._attempts.get(attempt_id)
        if rec and not rec.is_terminal_confirmed:
            rec.cancel_on_accept = True

        if self.state in (MissionState.STARTING, MissionState.CANCELING) and attempt_id == self._current_goal_attempt_id:
            self.get_logger().error(f"[{attempt_id}] Timeout ({self.goal_acceptance_timeout_sec}s) chờ Nav2 chấp nhận goal.")
            self._current_goal_attempt_id = None
            if self.state == MissionState.CANCELING:
                self._transition_to_cancelled()
            else:
                speech = 'Hệ thống điều hướng không phản hồi yêu cầu di chuyển.'
                self.say(speech)
                self.state = MissionState.IDLE
                self.publish_state()
                self.publish_feedback('FAILED', 'ACCEPTANCE_TIMEOUT', speech)
        elif self.state == MissionState.PAUSED and not self._pause_confirmed and attempt_id == self._current_goal_attempt_id:
            # Fail-closed: goal đang chờ phản hồi khi tạm dừng bị quá hạn -> KHÔNG đặt pause_confirmed=True.
            # Giữ _current_goal_attempt_id để nếu Nav2 chấp nhận muộn thì hủy và chờ đúng terminal result.
            self.get_logger().error(
                f"[{attempt_id}] Timeout ({self.goal_acceptance_timeout_sec}s) chờ Nav2 phản hồi goal đang chờ hủy để tạm dừng."
            )
            self._unconfirmed_terminal = True
            self._pause_confirmed = False
            if self.enable_escort:
                self._escort_user_paused = True
                self._publish_escort_pause_pending(
                    attempt_id=attempt_id,
                    message="Goal acceptance timed out while paused; waiting for late response and terminal confirmation."
                )
            speech = 'Hệ thống điều hướng chưa phản hồi mục tiêu cũ. Robot giữ trạng thái tạm dừng chặn an toàn.'
            self.say(speech)
            self.publish_feedback('PAUSE_ACCEPTANCE_TIMEOUT', 'TIMEOUT', speech)
            self.publish_state()

    def _start_cancel_timer(self, attempt_id: str, purpose: str):
        self._stop_cancel_timer()
        self._cancel_response_timer_attempt = attempt_id
        self._cancel_response_timer = self.create_timer(
            self.cancel_timeout_sec,
            lambda: self._on_cancel_timeout(attempt_id, purpose),
            clock=self._steady_clock
        )

    def _stop_cancel_timer(self, attempt_id: str = None):
        if attempt_id is not None and self._cancel_response_timer_attempt != attempt_id:
            return
        if hasattr(self, '_cancel_response_timer') and self._cancel_response_timer:
            try:
                self._cancel_response_timer.cancel()
                self.destroy_timer(self._cancel_response_timer)
            except Exception:
                pass
            self._cancel_response_timer = None
            self._cancel_response_timer_attempt = None

    def _on_cancel_timeout(self, attempt_id: str, purpose: str):
        self._stop_cancel_timer(attempt_id)
        if attempt_id != self._current_goal_attempt_id:
            return
        self.get_logger().error(f"[{attempt_id}] Timeout ({self.cancel_timeout_sec}s) chờ phản hồi hủy goal (mục đích: {purpose}).")
        if self.enable_escort and self.state == MissionState.PAUSED and not self._pause_confirmed and (purpose == 'pause' or self._escort_user_paused):
            # Fail-closed trong chế độ Escort: giữ PAUSED với pause_confirmed=False, KHÔNG mở lại gate
            self._unconfirmed_terminal = True
            self._escort_user_paused = True
            self._pause_confirmed = False
            self._publish_escort_pause_pending(attempt_id=attempt_id, message="Pause cancel response timed out; motion remains blocked.")
            speech = 'Chưa nhận được phản hồi hủy từ hệ thống điều hướng. Robot giữ trạng thái tạm dừng chặn an toàn.'
            self.say(speech)
            self.publish_feedback('PAUSE_CANCEL_TIMEOUT', 'TIMEOUT', speech)
            self.publish_state()
            return
        if self.state == MissionState.PAUSED and not self._pause_confirmed:
            self.state = MissionState.NAVIGATING
            self._pause_confirmed = False
            speech = 'Không nhận được phản hồi hủy từ hệ thống điều hướng. Robot tiếp tục lộ trình.'
            self.say(speech)
            self.publish_feedback('CANCEL_TIMEOUT', 'TIMEOUT', speech)
            self.publish_state()
            return
        if self.state == MissionState.CANCELING:
            self._pending_replace_target = None
            self._pending_replace_category = None
            self._pending_replace_req_id = None
            self.state = MissionState.NAVIGATING
            speech = 'Không nhận được phản hồi hủy từ hệ thống điều hướng. Robot tiếp tục lộ trình.'
            self.say(speech)
            self.publish_feedback('CANCEL_TIMEOUT', 'TIMEOUT', speech)
            self.publish_state()

    def _start_cancel_terminal_timer(self, attempt_id: str, purpose: str):
        self._stop_cancel_terminal_timer()
        self._cancel_terminal_timer_attempt = attempt_id
        self._cancel_terminal_timer = self.create_timer(
            self.cancel_terminal_timeout_sec,
            lambda: self._on_cancel_terminal_timeout(attempt_id, purpose),
            clock=self._steady_clock
        )

    def _stop_cancel_terminal_timer(self, attempt_id: str = None):
        if attempt_id is not None and self._cancel_terminal_timer_attempt != attempt_id:
            return
        if hasattr(self, '_cancel_terminal_timer') and self._cancel_terminal_timer:
            try:
                self._cancel_terminal_timer.cancel()
                self.destroy_timer(self._cancel_terminal_timer)
            except Exception:
                pass
            self._cancel_terminal_timer = None
            self._cancel_terminal_timer_attempt = None

    def _on_cancel_terminal_timeout(self, attempt_id: str, purpose: str):
        self._stop_cancel_terminal_timer(attempt_id)
        if attempt_id != self._current_goal_attempt_id:
            return
        self.get_logger().error(f"[{attempt_id}] Timeout ({self.cancel_terminal_timeout_sec}s) chờ xác nhận kết thúc terminal sau khi hủy đã được chấp nhận.")
        if (self.state == MissionState.PAUSED and not self._pause_confirmed) or self.state == MissionState.CANCELING:
            self._unconfirmed_terminal = True
            if self.enable_escort and self.state == MissionState.PAUSED and not self._pause_confirmed:
                self._escort_user_paused = True
                self._pause_confirmed = False
                self._publish_escort_pause_pending(attempt_id=attempt_id, message="Pause terminal confirmation timed out; motion remains blocked.")
            speech = 'Hệ thống điều hướng chưa xác nhận dừng hoàn toàn. Vui lòng chờ trước khi tiếp tục.'
            self.say(speech)
            self.publish_feedback('CANCEL_TERMINAL_TIMEOUT', 'TIMEOUT', speech)
            self.publish_state()

    # ------------------------------------------------------------------
    # Công bố trạng thái
    # ------------------------------------------------------------------
    def publish_state(self):
        rec = self._attempts.get(self._current_goal_attempt_id)
        nav2_uuid = rec.nav2_uuid if rec else None
        confirmed_goal_valid = bool(
            self.state != MissionState.IDLE
            and self._current_target_pose is not None
            and self._current_target_key is not None
        )
        confirmed_goal_pose = None
        if confirmed_goal_valid:
            p = self._current_target_pose.pose
            confirmed_goal_pose = {
                'frame_id': self._current_target_pose.header.frame_id or self.frame_id,
                'x': float(p.position.x),
                'y': float(p.position.y),
                'z': float(p.position.z),
                'qx': float(p.orientation.x),
                'qy': float(p.orientation.y),
                'qz': float(p.orientation.z),
                'qw': float(p.orientation.w),
            }
        payload = {
            'schema_version': '1.0',
            'session_id': self._current_session_id,
            'node_online': True,
            'mission_state': self.state,
            'pause_confirmed': bool(self.state == MissionState.PAUSED and self._pause_confirmed),
            'mission_id': self._current_mission_id,
            'client_request_id': self._current_client_request_id,
            'goal_attempt_id': self._current_goal_attempt_id,
            'nav2_uuid': nav2_uuid,
            'current_target_id': self._current_target_key,
            'current_target_name': self._current_target_name,
            'confirmed_goal_valid': confirmed_goal_valid,
            'confirmed_goal_pose': confirmed_goal_pose,
            'distance_remaining': self._distance_remaining,
            'eta_seconds': self._eta_seconds,
            'last_feedback_time': self._last_feedback_time,
            'unresolved_attempts_count': len(self._unresolved_attempts),
            'has_unresolved_goals': self.has_unresolved_goals(),
            'pending_replace_target': self._pending_replace_target or self._pending_replace_category,
            'last_terminal_mission': self._last_terminal_mission,
            'manual_drive': self._manual_drive_snapshot(),
            'timestamp': time.time()
        }
        self.pub_nav_state.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.publish_ui_status()

    def publish_places_catalog(self):
        now = self.get_clock().now().to_msg()
        places_list = []
        for pid in sorted(self.places.keys()):
            p = self.places[pid]
            places_list.append({
                'id': pid,
                'name': p.get('name', pid),
                'description': p.get('desc', ''),
                'category': p.get('category', ''),
                'enabled': bool(p.get('enabled', True)),
                'frame_id': p.get('frame_id', self.frame_id),
                'x': float(p.get('x', 0.0)),
                'y': float(p.get('y', 0.0)),
                'yaw': float(p.get('yaw', 0.0)),
                'aliases': list(p.get('aliases', [])),
            })
        categories_list = []
        for cid in sorted(self.categories.keys()):
            c = self.categories[cid]
            categories_list.append({
                'id': cid,
                'name': c.get('name', cid),
                'description': c.get('desc', ''),
                'aliases': list(c.get('aliases', [])),
                'policy': c.get('policy', 'shortest_path'),
                'enabled': bool(c.get('enabled', True)),
                'members': list(c.get('members', [])),
            })
        payload = {
            'schema_version': '1.0',
            'read_only': not self.admin_write_enabled,
            'admin_write_enabled': self.admin_write_enabled,
            'map_id': self.map_id,
            'revision': self._catalog_revision,
            'source_file': self._places_file_name,
            'default_frame_id': self.frame_id,
            'stamp': {'sec': now.sec, 'nanosec': now.nanosec},
            'count': len(places_list),
            'places': places_list,
            'categories': categories_list,
        }
        self.pub_places_catalog.publish(String(data=json.dumps(payload, ensure_ascii=False)))



    def _on_odom_manual(self, msg: Odometry):
        tw = msg.twist.twist
        self._latest_odom_vx = float(tw.linear.x)
        self._latest_odom_vy = float(tw.linear.y)
        self._latest_odom_wz = float(tw.angular.z)
        self._latest_odom_mono = time.monotonic()
        self._sync_manual_state_if_changed()

    def _sync_manual_state_if_changed(self):
        avail, reason = self._get_manual_drive_status()
        sig = (
            avail,
            reason,
            self._manual_session is not None,
            self._manual_session['admin_id'] if self._manual_session else None,
            self._manual_session['press_id'] if self._manual_session else None,
        )
        if sig != self._last_manual_sig:
            self._last_manual_sig = sig
            self.publish_state()

    def _manual_directions_map(self) -> dict:
        vx_f = min(0.25, self.manual_max_linear_x)
        vx_t = min(0.20, self.manual_max_linear_x)
        wz_t = min(0.20, self.manual_max_angular_z)
        wz_ft = min(0.18, self.manual_max_angular_z)
        dirs = {
            'forward': {'linear_x': vx_f, 'angular_z': 0.0, 'label': 'Tiến'},
            'rotate_left': {'linear_x': 0.0, 'angular_z': wz_t, 'label': 'Quay trái (CCW)'},
            'rotate_right': {'linear_x': 0.0, 'angular_z': -wz_t, 'label': 'Quay phải (CW)'},
            'forward_left': {'linear_x': vx_t, 'angular_z': wz_ft, 'label': 'Tiến + Quay trái'},
            'forward_right': {'linear_x': vx_t, 'angular_z': -wz_ft, 'label': 'Tiến + Quay phải'},
            'stop': {'linear_x': 0.0, 'angular_z': 0.0, 'label': 'Dừng'},
        }
        if self.manual_reverse_enabled and self.manual_max_reverse_linear_x > 0.0:
            vx_r = min(0.15, self.manual_max_reverse_linear_x)
            dirs['backward'] = {'linear_x': -vx_r, 'angular_z': 0.0, 'label': 'Lùi'}
        return dirs

    def _get_manual_drive_status(self):
        if self.state != MissionState.IDLE:
            return False, f'MISSION_{self.state}'
        if self.has_unresolved_goals() or self._unconfirmed_terminal:
            return False, 'UNRESOLVED_GOALS_PENDING'
        if self.enable_escort and self._latest_session_state:
            locked = bool(self._latest_session_state.get('locked', False))
            st = str(self._latest_session_state.get('state', 'IDLE')).upper()
            if locked or st in ('NAVIGATING', 'WAITING_FOR_PASSENGER', 'PAUSED', 'ABORTING', 'LOCKED_WAIT_DESTINATION'):
                return False, 'ESCORT_SESSION_ACTIVE'
        if self._manual_session is None:
            if self._latest_odom_mono <= 0.0:
                return False, 'ODOM_UNAVAILABLE'
            if (time.monotonic() - self._latest_odom_mono) >= 1.0:
                return False, 'ODOM_STALE'
            if (
                abs(self._latest_odom_vx) > 0.03
                or abs(self._latest_odom_vy) > 0.03
                or abs(self._latest_odom_wz) > 0.03
            ):
                return False, 'ROBOT_STILL_MOVING'
        return True, 'OK'

    def _manual_drive_snapshot(self) -> dict:
        avail, reason = self._get_manual_drive_status()
        self._last_manual_sig = (
            avail,
            reason,
            self._manual_session is not None,
            self._manual_session['admin_id'] if self._manual_session else None,
            self._manual_session['press_id'] if self._manual_session else None,
        )
        return {
            'supported': True,
            'available': avail,
            'lock_reason': reason,
            'active': self._manual_session is not None,
            'active_admin_id': self._manual_session['admin_id'] if self._manual_session else None,
            'active_press_id': self._manual_session['press_id'] if self._manual_session else None,
            'hold_timeout_sec': self.manual_drive_hold_timeout_sec,
            'directions': self._manual_directions_map(),
            'note': 'rotate_left/rotate_right quay tại chỗ (angular.z), không đi ngang (linear.y=0).',
        }

    def _publish_manual_teleop(self, active: bool, linear_x: float = 0.0, angular_z: float = 0.0, press_id: str = ''):
        self.pub_manual_teleop_cmd.publish(String(data=json.dumps({
            'active': bool(active),
            'linear_x': float(linear_x),
            'linear_y': 0.0,
            'angular_z': float(angular_z),
            'press_id': str(press_id or ''),
            'timestamp': time.time(),
        })))

    def _emit_manual_result(self, client_req_id: str, ok: bool, status: str, message: str = '',
                            admin_id: str = None, press_id: str = None, action: str = None):
        self.pub_manual_drive_result.publish(String(data=json.dumps({
            'schema_version': '1.0',
            'client_request_id': client_req_id,
            'ok': bool(ok),
            'status': status,
            'message': message,
            'admin_id': admin_id,
            'press_id': press_id,
            'action': action,
            'timestamp': time.time(),
        }, ensure_ascii=False)))

    def _remember_lru(self, cache: collections.OrderedDict, key: str, limit: int = 200):
        if not key:
            return
        cache[key] = time.time()
        cache.move_to_end(key)
        while len(cache) > limit:
            cache.popitem(last=False)

    def _stop_manual_session(self, reason_status: str = 'RELEASED'):
        if self._manual_session is None:
            return
        sess = self._manual_session
        self._manual_session = None
        self._remember_lru(self._completed_press_ids, sess['press_id'])
        self._publish_manual_teleop(False, 0.0, 0.0, sess['press_id'])
        self._emit_manual_result(
            '', True, reason_status, f'Đã dừng lái tay ({reason_status}).',
            admin_id=sess['admin_id'], press_id=sess['press_id'], action='release',
        )
        self.publish_state()

    def _on_manual_drive_tick(self):
        if self._manual_session is None:
            return
        now = time.monotonic()
        avail, reason = self._get_manual_drive_status()
        if not avail:
            self._stop_manual_session(f'LOCKED_{reason}')
            return
        if (now - self._manual_session['last_mono']) > self.manual_drive_hold_timeout_sec:
            self._stop_manual_session('RELEASED_TIMEOUT')
            return
        self._publish_manual_teleop(
            True,
            self._manual_session['linear_x'],
            self._manual_session['angular_z'],
            self._manual_session['press_id'],
        )

    def on_manual_drive(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return

        client_req_id = str(data.get('client_request_id') or '')
        admin_id = str(data.get('admin_id') or '').strip()
        press_id = str(data.get('press_id') or '').strip()
        action = str(data.get('action') or '').strip().lower()

        if not bool(data.get('gateway_asserted_admin', False)):
            self._emit_manual_result(client_req_id, False, 'FORBIDDEN_ADMIN_REQUIRED',
                                     'Cần xác thực quyền Admin phía gateway.', admin_id, press_id, action)
            return

        if not admin_id or not press_id or action not in ('press', 'hold', 'release'):
            self._emit_manual_result(client_req_id, False, 'INVALID_MANUAL_PAYLOAD',
                                     'Thiếu admin_id, press_id hoặc action không hợp lệ.', admin_id, press_id, action)
            return

        if action == 'release':
            if self._manual_session and self._manual_session['press_id'] == press_id and self._manual_session['admin_id'] == admin_id:
                self._stop_manual_session('RELEASED')
            else:
                self._remember_lru(self._completed_press_ids, press_id)
                self._emit_manual_result(client_req_id, True, 'RELEASED_NOOP', 'Không có phiên giữ đang chạy cho press_id này.',
                                         admin_id, press_id, action)
            return

        if press_id in self._rejected_press_ids:
            self._emit_manual_result(client_req_id, False, 'REQUIRE_NEW_PRESS_AFTER_UNLOCK',
                                     'Nút được giữ từ lúc bị khóa; cần nhả và nhấn mới.', admin_id, press_id, action)
            return

        avail, lock_reason = self._get_manual_drive_status()
        if not avail:
            self._remember_lru(self._rejected_press_ids, press_id)
            if self._manual_session is not None:
                self._stop_manual_session(f'LOCKED_{lock_reason}')
            self._emit_manual_result(client_req_id, False, lock_reason,
                                     f'Lái tay đang bị khóa ({lock_reason}).', admin_id, press_id, action)
            return

        try:
            seq = int(data.get('seq', 0))
        except (TypeError, ValueError):
            seq = -1

        direction = str(data.get('direction') or '').strip().lower()
        dmap = self._manual_directions_map()
        if direction in dmap:
            vx = float(dmap[direction]['linear_x'])
            wz = float(dmap[direction]['angular_z'])
        elif direction == 'custom':
            try:
                min_vx = -self.manual_max_reverse_linear_x if self.manual_reverse_enabled else 0.0
                vx = max(min_vx, min(self.manual_max_linear_x, float(data.get('linear_x', 0.0))))
                wz = max(-self.manual_max_angular_z, min(self.manual_max_angular_z, float(data.get('angular_z', 0.0))))
            except (TypeError, ValueError):
                self._emit_manual_result(client_req_id, False, 'INVALID_MANUAL_VELOCITY', 'Vận tốc không hợp lệ.',
                                         admin_id, press_id, action)
                return
        else:
            self._emit_manual_result(client_req_id, False, 'UNSUPPORTED_DIRECTION',
                                     f'Hướng không hỗ trợ: {direction}.', admin_id, press_id, action)
            return

        now = time.monotonic()
        if action == 'press':
            if press_id in self._completed_press_ids:
                self._emit_manual_result(client_req_id, False, 'STALE_PRESS_ID',
                                         'press_id đã kết thúc trước đó; cần thao tác nhấn mới.', admin_id, press_id, action)
                return
            if self._manual_session is not None and (
                self._manual_session['admin_id'] != admin_id or self._manual_session['press_id'] != press_id
            ):
                self._emit_manual_result(client_req_id, False, 'MANUAL_DRIVE_BUSY_OTHER_ADMIN',
                                         'Admin khác đang giữ quyền lái tay.', admin_id, press_id, action)
                return
            self._manual_session = {
                'admin_id': admin_id,
                'press_id': press_id,
                'last_seq': seq,
                'linear_x': vx,
                'angular_z': wz,
                'direction': direction,
                'last_mono': now,
            }
            self._publish_manual_teleop(True, vx, wz, press_id)
            self._emit_manual_result(client_req_id, True, 'DRIVING', f'Đang lái: {direction}', admin_id, press_id, action)
            self.publish_state()
            return

        # action == 'hold'
        if (
            self._manual_session is None
            or self._manual_session['admin_id'] != admin_id
            or self._manual_session['press_id'] != press_id
        ):
            self._emit_manual_result(client_req_id, False, 'NEW_PRESS_REQUIRED',
                                     'Không có phiên nhấn hợp lệ đang hoạt động; cần nhấn mới.', admin_id, press_id, action)
            return
        if seq <= self._manual_session['last_seq']:
            self._emit_manual_result(client_req_id, False, 'STALE_SEQUENCE',
                                     'Số thứ tự bản tin giữ bị cũ/trùng.', admin_id, press_id, action)
            return

        self._manual_session['last_seq'] = seq
        self._manual_session['linear_x'] = vx
        self._manual_session['angular_z'] = wz
        self._manual_session['direction'] = direction
        self._manual_session['last_mono'] = now
        self._publish_manual_teleop(True, vx, wz, press_id)
        self._emit_manual_result(client_req_id, True, 'DRIVING', f'Đang giữ: {direction}', admin_id, press_id, action)

    def _on_map_grid(self, msg: OccupancyGrid):
        self._latest_map_grid = msg

    def _emit_admin_result(self, client_req_id: str, ok: bool, status: str, message: str = '',
                           operation: str = None, destination_id: str = None,
                           reachability_checked: bool = False, duplicate: bool = False):
        payload = {
            'schema_version': '1.0',
            'client_request_id': client_req_id,
            'ok': bool(ok),
            'status': status,
            'message': message,
            'operation': operation,
            'destination_id': destination_id,
            'map_id': self.map_id,
            'revision': self._catalog_revision,
            'reachability_checked': reachability_checked,
            'duplicate': duplicate,
            'timestamp': time.time(),
        }
        if client_req_id and not duplicate:
            self._admin_request_cache[client_req_id] = dict(payload)
            self._admin_request_cache.move_to_end(client_req_id)
            while len(self._admin_request_cache) > 100:
                self._admin_request_cache.popitem(last=False)
        self.pub_places_admin_result.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _validate_map_cell(self, x: float, y: float):
        if not (math.isfinite(x) and math.isfinite(y)):
            return False, 'INVALID_COORDINATES', 'Tọa độ không hợp lệ (NaN/Inf).'
        grid = self._latest_map_grid
        if grid is None:
            return True, 'MAP_UNAVAILABLE_SKIPPED', ''
        info = grid.info
        res = float(info.resolution)
        if res <= 0.0:
            return True, 'MAP_INVALID_RES', ''
        ox = float(info.origin.position.x)
        oy = float(info.origin.position.y)
        gx = int(math.floor((x - ox) / res))
        gy = int(math.floor((y - oy) / res))
        if gx < 0 or gx >= info.width or gy < 0 or gy >= info.height:
            return False, 'OUT_OF_MAP_BOUNDS', f'Tọa độ ({x:.2f}, {y:.2f}) nằm ngoài biên bản đồ.'
        val = int(grid.data[gy * info.width + gx])
        if val < 0:
            return False, 'UNKNOWN_MAP_CELL', f'Ô bản đồ tại ({x:.2f}, {y:.2f}) là vùng chưa biết (unknown).'
        if val >= 65:
            return False, 'OCCUPIED_MAP_CELL', f'Ô bản đồ tại ({x:.2f}, {y:.2f}) là vật cản/tường.'
        # Check clearance radius ~0.25m around target
        rad_cells = int(math.ceil(0.25 / res))
        for dy in range(-rad_cells, rad_cells + 1):
            for dx in range(-rad_cells, rad_cells + 1):
                if (dx * res) ** 2 + (dy * res) ** 2 > 0.25 ** 2:
                    continue
                nx, ny = gx + dx, gy + dy
                if 0 <= nx < info.width and 0 <= ny < info.height:
                    if int(grid.data[ny * info.width + nx]) >= 65:
                        return False, 'TOO_CLOSE_TO_OBSTACLE', f'Điểm ({x:.2f}, {y:.2f}) quá sát vật cản (< 0.25m).'
        return True, 'OK', ''

    def _atomic_save_places_db(self, new_db: dict):
        tmp_path = f'{self._places_path}.tmp.{os.getpid()}'
        try:
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(new_db, f, ensure_ascii=False, indent=2)
                f.write('\n')
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp_path, self._places_path)
        except Exception:
            if os.path.exists(tmp_path):
                try:
                    os.remove(tmp_path)
                except Exception:
                    pass
            raise

    def on_places_admin_request(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as e:
            self.get_logger().warn(f'Lỗi giải mã /voice/places_admin_request: {e}')
            return
        if not isinstance(data, dict):
            return

        client_req_id = str(data.get('client_request_id') or '').strip()
        if not client_req_id:
            self._emit_admin_result('', False, 'MISSING_CLIENT_REQUEST_ID', 'Thiếu client_request_id.')
            return

        if client_req_id in self._admin_request_cache:
            cached = dict(self._admin_request_cache[client_req_id])
            cached['duplicate'] = True
            self.pub_places_admin_result.publish(String(data=json.dumps(cached, ensure_ascii=False)))
            return

        op = str(data.get('operation', '')).strip().lower()
        dest_id = str(data.get('destination_id') or '').strip()

        if not bool(data.get('gateway_asserted_admin', False)):
            self._emit_admin_result(client_req_id, False, 'FORBIDDEN_ADMIN_REQUIRED',
                                    'Yêu cầu quyền Admin được xác thực phía gateway.', op, dest_id)
            return

        if not self.admin_write_enabled:
            self._emit_admin_result(client_req_id, False, 'CATALOG_READ_ONLY',
                                    'Catalog hiện tại đang ở chế độ chỉ đọc (không ghi đè dữ liệu robot thật).', op, dest_id)
            return

        req_map_id = str(data.get('map_id') or '').strip()
        if req_map_id != self.map_id:
            self._emit_admin_result(client_req_id, False, 'MAP_ID_MISMATCH',
                                    f'Sai map_id: nhận {req_map_id!r}, đang chạy {self.map_id!r}.', op, dest_id)
            return

        exp_rev = data.get('expected_revision')
        if not isinstance(exp_rev, int) or exp_rev != self._catalog_revision:
            self._emit_admin_result(client_req_id, False, 'REVISION_CONFLICT',
                                    f'Xung đột revision: expected={exp_rev}, current={self._catalog_revision}.', op, dest_id)
            return

        if op not in ('create', 'update', 'set_enabled', 'delete'):
            self._emit_admin_result(client_req_id, False, 'UNKNOWN_OPERATION',
                                    f'Thao tác không hợp lệ: {op}', op, dest_id)
            return

        if not dest_id or not re.match(r'^[a-z0-9_]+$', dest_id):
            self._emit_admin_result(client_req_id, False, 'INVALID_DESTINATION_ID',
                                    'destination_id phải khớp ^[a-z0-9_]+$.', op, dest_id)
            return

        if op in ('update', 'set_enabled', 'delete') and self.state != MissionState.IDLE:
            if dest_id in (self._current_target_key, self._pending_replace_target):
                self._emit_admin_result(client_req_id, False, 'TARGET_IN_ACTIVE_MISSION',
                                        'Không thể sửa/vô hiệu hóa/xóa đích của chuyến đang chạy.', op, dest_id)
                return

        if op == 'create' and dest_id in self.places:
            self._emit_admin_result(client_req_id, False, 'DESTINATION_ALREADY_EXISTS',
                                    f'Điểm {dest_id} đã tồn tại.', op, dest_id)
            return
        if op in ('update', 'set_enabled', 'delete') and dest_id not in self.places:
            self._emit_admin_result(client_req_id, False, 'DESTINATION_NOT_FOUND',
                                    f'Không tìm thấy điểm {dest_id}.', op, dest_id)
            return

        new_places = copy.deepcopy(self.places)
        new_cats = copy.deepcopy(self.categories)
        check_reach_pose = None

        if op == 'delete':
            del new_places[dest_id]
            for cid, cdata in new_cats.items():
                members = cdata.get('members')
                if isinstance(members, list) and dest_id in members:
                    cdata['members'] = [m for m in members if m != dest_id]
        elif op == 'set_enabled':
            new_places[dest_id]['enabled'] = bool(data.get('enabled', True))
        else:
            p_in = data.get('place') if isinstance(data.get('place'), dict) else data
            base = dict(new_places.get(dest_id, {}))
            if op == 'create':
                if 'name' not in p_in or 'x' not in p_in or 'y' not in p_in:
                    self._emit_admin_result(client_req_id, False, 'MISSING_FIELDS',
                                            'Tạo điểm cần name, x, y.', op, dest_id)
                    return
                base = {
                    'name': str(p_in['name']).strip(),
                    'desc': str(p_in.get('description', p_in.get('desc', ''))).strip(),
                    'aliases': [str(a).strip() for a in p_in.get('aliases', [str(p_in['name']).strip()]) if str(a).strip()],
                    'category': str(p_in.get('category', 'gate')).strip(),
                    'enabled': bool(p_in.get('enabled', True)),
                    'x': float(p_in['x']),
                    'y': float(p_in['y']),
                    'yaw': float(p_in.get('yaw', 0.0)),
                    'frame_id': str(p_in.get('frame_id', self.frame_id)),
                }
            else:
                if 'name' in p_in:
                    base['name'] = str(p_in['name']).strip()
                if 'description' in p_in or 'desc' in p_in:
                    base['desc'] = str(p_in.get('description', p_in.get('desc', ''))).strip()
                if 'aliases' in p_in and isinstance(p_in['aliases'], list):
                    base['aliases'] = [str(a).strip() for a in p_in['aliases'] if str(a).strip()]
                if 'category' in p_in:
                    base['category'] = str(p_in['category']).strip()
                if 'enabled' in p_in:
                    base['enabled'] = bool(p_in['enabled'])
                if 'x' in p_in:
                    base['x'] = float(p_in['x'])
                if 'y' in p_in:
                    base['y'] = float(p_in['y'])
                if 'yaw' in p_in:
                    base['yaw'] = float(p_in['yaw'])
                if 'frame_id' in p_in:
                    base['frame_id'] = str(p_in['frame_id'])

            try:
                vx, vy, vyaw = float(base['x']), float(base['y']), float(base.get('yaw', 0.0))
            except (TypeError, ValueError):
                self._emit_admin_result(client_req_id, False, 'INVALID_COORDINATES', 'x/y/yaw phải là số.', op, dest_id)
                return
            if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vyaw)):
                self._emit_admin_result(client_req_id, False, 'INVALID_COORDINATES', 'x/y/yaw không hợp lệ.', op, dest_id)
                return
            if not base.get('name'):
                self._emit_admin_result(client_req_id, False, 'INVALID_NAME', 'Tên điểm đến không được rỗng.', op, dest_id)
                return

            cell_ok, cell_code, cell_msg = self._validate_map_cell(vx, vy)
            if not cell_ok:
                self._emit_admin_result(client_req_id, False, cell_code, cell_msg, op, dest_id)
                return

            new_places[dest_id] = base
            if base.get('enabled', True):
                check_reach_pose = self.create_pose_stamped(base)

        if check_reach_pose is not None and self.planner_client.server_is_ready():
            goal = ComputePathToPose.Goal()
            goal.use_start = False
            goal.goal = check_reach_pose
            fut = self.planner_client.send_goal_async(goal)
            fut.add_done_callback(
                lambda f, cid=client_req_id, o=op, d=dest_id, np_=new_places, nc_=new_cats:
                self._on_admin_plan_goal_response(f, cid, o, d, np_, nc_)
            )
            return

        self._commit_admin_mutation(client_req_id, op, dest_id, new_places, new_cats, reachability_checked=False)

    def _on_admin_plan_goal_response(self, future, client_req_id: str, op: str, dest_id: str, new_places: dict, new_cats: dict):
        try:
            gh = future.result()
        except Exception as e:
            self._emit_admin_result(client_req_id, False, 'PLANNER_ERROR', str(e), op, dest_id, reachability_checked=True)
            return
        if not gh.accepted:
            self._emit_admin_result(client_req_id, False, 'UNREACHABLE_DESTINATION',
                                    'Planner từ chối lập đường tới điểm đến.', op, dest_id, reachability_checked=True)
            return
        rfut = gh.get_result_async()
        rfut.add_done_callback(
            lambda rf, cid=client_req_id, o=op, d=dest_id, np_=new_places, nc_=new_cats:
            self._on_admin_plan_result(rf, cid, o, d, np_, nc_)
        )

    def _on_admin_plan_result(self, future, client_req_id: str, op: str, dest_id: str, new_places: dict, new_cats: dict):
        try:
            res = future.result()
            poses = res.result.path.poses
            ok = (res.status == GoalStatus.STATUS_SUCCEEDED and len(poses) > 0)
        except Exception as e:
            self._emit_admin_result(client_req_id, False, 'PLANNER_ERROR', str(e), op, dest_id, reachability_checked=True)
            return
        if not ok:
            self._emit_admin_result(client_req_id, False, 'UNREACHABLE_DESTINATION',
                                    'Không thể lập đường tới tọa độ này trên bản đồ hiện tại.', op, dest_id, reachability_checked=True)
            return
        self._commit_admin_mutation(client_req_id, op, dest_id, new_places, new_cats, reachability_checked=True)

    def _commit_admin_mutation(self, client_req_id: str, op: str, dest_id: str,
                               new_places: dict, new_cats: dict, reachability_checked: bool):
        new_rev = self._catalog_revision + 1
        new_db = copy.deepcopy(self._places_db)
        new_db['revision'] = new_rev
        new_db['places'] = new_places
        new_db['categories'] = new_cats
        try:
            self._atomic_save_places_db(new_db)
        except Exception as e:
            self._emit_admin_result(client_req_id, False, 'PERSISTENCE_FAILED',
                                    f'Lưu catalog thất bại, giữ nguyên dữ liệu cũ: {e}',
                                    op, dest_id, reachability_checked=reachability_checked)
            return

        self._places_db = new_db
        self._catalog_revision = new_rev
        self.places = new_places
        self.categories = new_cats
        self.publish_places_catalog()
        self._emit_admin_result(client_req_id, True, 'OK',
                                f'Đã cập nhật điểm {dest_id} (revision={new_rev}).',
                                op, dest_id, reachability_checked=reachability_checked)

    def publish_ui_status(self):
        rec = self._attempts.get(self._current_goal_attempt_id)
        nav2_uuid = rec.nav2_uuid if rec else None
        active_mission = None
        if self.state != MissionState.IDLE or self._current_mission_id:
            active_mission = {
                'mission_id': self._current_mission_id,
                'client_request_id': self._current_client_request_id,
                'request_id': self._active_request_id,
                'destination_id': self._current_target_key,
                'destination_name': self._current_target_name,
                'session_id': self._current_session_id,
                'goal_attempt_id': self._current_goal_attempt_id,
                'nav2_uuid': nav2_uuid,
                'user_paused': bool(self._escort_user_paused),
                'pause_confirmed': bool(self.state == MissionState.PAUSED and self._pause_confirmed),
            }
        supported_actions = ['navigate_id', 'text_nlu', 'cancel', 'pause', 'resume', 'replace_id']
        payload = {
            'schema_version': '1.0',
            'mission_state': self.state,
            'pause_confirmed': bool(self.state == MissionState.PAUSED and self._pause_confirmed),
            'enable_escort': self.enable_escort,
            'supported_actions': supported_actions,
            'manual_drive': self._manual_drive_snapshot(),
            'active_mission': active_mission,
            'last_terminal_mission': self._last_terminal_mission,
            'recent_requests': list(self._ui_request_cache.values())[-20:],
            'timestamp': time.time(),
        }
        self.pub_ui_status.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _record_ui_request(
        self,
        client_req_id: str,
        event: str,
        status: str,
        message: str = '',
        action: str = None,
        mission_id: str = None,
        goal_attempt_id: str = None,
        nav2_uuid: str = None,
        session_id: str = None,
        destination_id: str = None,
        destination_name: str = None,
        abort_request_id: str = None,
    ):
        if not client_req_id:
            return
        existing = self._ui_request_cache.get(client_req_id, {})
        record = {
            'client_request_id': client_req_id,
            'action': action or existing.get('action'),
            'event': event,
            'status': status,
            'message': message,
            'mission_id': mission_id if mission_id is not None else existing.get('mission_id'),
            'goal_attempt_id': goal_attempt_id if goal_attempt_id is not None else existing.get('goal_attempt_id'),
            'nav2_uuid': nav2_uuid if nav2_uuid is not None else existing.get('nav2_uuid'),
            'session_id': session_id if session_id is not None else existing.get('session_id'),
            'destination_id': destination_id if destination_id is not None else existing.get('destination_id'),
            'destination_name': destination_name if destination_name is not None else existing.get('destination_name'),
            'abort_request_id': abort_request_id if abort_request_id is not None else existing.get('abort_request_id'),
            'updated_at': time.time(),
        }
        self._ui_request_cache[client_req_id] = record
        self._ui_request_cache.move_to_end(client_req_id)
        while len(self._ui_request_cache) > 100:
            self._ui_request_cache.popitem(last=False)

    def _record_terminal_mission(
        self,
        status_str: str,
        reason: str = '',
        mission_id: str = None,
        attempt_id: str = None,
        nav2_uuid: str = None,
        session_id: str = None,
        destination_id: str = None,
        destination_name: str = None,
        abort_request_id: str = None,
    ):
        c_req_id = self._current_client_request_id
        summary = {
            'mission_id': mission_id or self._current_mission_id,
            'client_request_id': c_req_id,
            'request_id': self._active_request_id,
            'destination_id': destination_id or self._current_target_key,
            'destination_name': destination_name or self._current_target_name,
            'session_id': session_id or self._current_session_id,
            'goal_attempt_id': attempt_id or self._current_goal_attempt_id,
            'nav2_uuid': nav2_uuid,
            'status': status_str,
            'reason': reason,
            'abort_request_id': abort_request_id,
            'finished_at': time.time(),
        }
        self._last_terminal_mission = summary
        if c_req_id:
            self._record_ui_request(
                c_req_id,
                event=status_str,
                status=reason or status_str,
                message=f'Mission finished with {status_str}',
                mission_id=summary['mission_id'],
                goal_attempt_id=summary['goal_attempt_id'],
                nav2_uuid=nav2_uuid,
                session_id=summary['session_id'],
                destination_id=summary['destination_id'],
                destination_name=summary['destination_name'],
                abort_request_id=abort_request_id,
            )

    def _publish_feedback_with_req(
        self,
        event: str,
        status: str,
        message: str = '',
        request_id: str = None,
        client_request_id: str = None,
    ):
        self._pending_feedback_request_id = request_id
        self._pending_feedback_client_request_id = client_request_id
        try:
            self.publish_feedback(event, status, message)
        finally:
            self._pending_feedback_request_id = None
            self._pending_feedback_client_request_id = None

    def publish_feedback(self, event: str, status: str, message: str = ''):
        rec = self._attempts.get(self._current_goal_attempt_id)
        nav2_uuid = rec.nav2_uuid if rec else None
        req_id = getattr(self, '_pending_feedback_request_id', None) or self._active_request_id
        c_req_id = getattr(self, '_pending_feedback_client_request_id', None) or self._current_client_request_id
        payload = {
            'schema_version': '1.0',
            'session_id': self._current_session_id,
            'event': event,
            'status': status,
            'message': message,
            'mission_id': self._current_mission_id,
            'goal_attempt_id': self._current_goal_attempt_id,
            'nav2_uuid': nav2_uuid,
            'target_id': self._current_target_key,
            'timestamp': time.time()
        }
        if req_id:
            payload['request_id'] = req_id
        if c_req_id:
            payload['client_request_id'] = c_req_id
            self._record_ui_request(
                c_req_id,
                event=event,
                status=status,
                message=message,
                mission_id=self._current_mission_id,
                goal_attempt_id=self._current_goal_attempt_id,
                nav2_uuid=nav2_uuid,
                session_id=self._current_session_id,
                destination_id=self._current_target_key,
                destination_name=self._current_target_name,
            )
            self.publish_ui_status()
        self.pub_feedback.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    # ------------------------------------------------------------------
    # Giao diện Escort Tracking (Phase 9)
    # ------------------------------------------------------------------
    def publish_nav_status(
        self,
        status: str,
        nav_event: str,
        is_terminal: bool,
        session_id: str = None,
        mission_id: str = None,
        goal_attempt_id: str = None,
        nav2_uuid: str = None,
        destination_id: str = None,
        request_id: str = None,
        message: str = '',
        final_xy_reached: bool = None,
        pause_confirmed: bool = None,
    ):
        now = self.get_clock().now().to_msg()
        payload = {
            "schema_version": "1.0",
            "stamp": {"sec": now.sec, "nanosec": now.nanosec},
            "session_id": session_id or self._current_session_id or "",
            "mission_id": mission_id or self._current_mission_id,
            "goal_attempt_id": goal_attempt_id or self._current_goal_attempt_id,
            "nav2_uuid": nav2_uuid,
            "destination_id": destination_id or self._current_target_key,
            "status": status,
            "nav_event": nav_event,
            "is_terminal": is_terminal,
            "message": message,
        }
        if request_id:
            payload["request_id"] = request_id
        if final_xy_reached is not None:
            payload["final_xy_reached"] = bool(final_xy_reached)
        if pause_confirmed is not None:
            payload["pause_confirmed"] = bool(pause_confirmed)
        self.pub_nav_status.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _reset_final_xy_state(self):
        self._final_xy_reached = False
        self._final_xy_attempt_id = None
        self._final_xy_max_drift_m = 0.0

    def _check_final_xy_align(self):
        if not self.enable_escort or self.state != MissionState.NAVIGATING:
            if self._final_xy_reached:
                self._reset_final_xy_state()
            return
        if not self._active_goal_handle or not self._current_target_pose or not self._current_goal_attempt_id:
            return
        if self._final_xy_attempt_id != self._current_goal_attempt_id:
            self._final_xy_reached = False
            self._final_xy_attempt_id = self._current_goal_attempt_id
            self._final_xy_max_drift_m = 0.0
        try:
            tf = self._tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = float(tf.transform.translation.x)
            ry = float(tf.transform.translation.y)
        except Exception:
            return
        gx = float(self._current_target_pose.pose.position.x)
        gy = float(self._current_target_pose.pose.position.y)
        dist_xy = math.hypot(rx - gx, ry - gy)
        if not self._final_xy_reached:
            ss = self._latest_session_state or {}
            if not (bool(ss.get('locked', False)) and str(ss.get('state', '')).upper() == 'NAVIGATING' and bool(ss.get('obs_fresh', False))):
                return
            if ss.get('goal_attempt_id') and ss.get('goal_attempt_id') != self._current_goal_attempt_id:
                return
            if dist_xy <= self.final_yaw_align_xy_tolerance_m:
                self._final_xy_reached = True
                self._final_xy_max_drift_m = dist_xy
                rec = self._attempts.get(self._current_goal_attempt_id)
                self.get_logger().info(f'[{self._current_goal_attempt_id}] Đạt XY đích (dist={dist_xy:.3f}m <= {self.final_yaw_align_xy_tolerance_m:.2f}m) -> mở căn yaw cuối.')
                self.publish_nav_status(
                    status='NAVIGATING', nav_event='FINAL_XY_REACHED', is_terminal=False,
                    goal_attempt_id=self._current_goal_attempt_id, nav2_uuid=rec.nav2_uuid if rec else None,
                    final_xy_reached=True, message=f'Đã đạt XY đích ({dist_xy:.3f}m), đang căn hướng cuối.'
                )
        else:
            self._final_xy_max_drift_m = max(self._final_xy_max_drift_m, dist_xy)
            if dist_xy > self.final_yaw_align_max_drift_m:
                att_id = self._current_goal_attempt_id
                self.get_logger().warn(f'[{att_id}] Lệch khỏi vùng đích khi căn yaw ({dist_xy:.3f}m > {self.final_yaw_align_max_drift_m:.2f}m) -> hủy goal.')
                self._reset_final_xy_state()
                self.publish_feedback('CANCELING', 'FINAL_ALIGN_DRIFT_EXCEEDED')
                self._execute_safety_abort(att_id)

    def on_session_state(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'Lỗi giải mã /tracking/session_state: {exc}')
            return

        # Trích xuất thông tin định danh và nhãn thời gian
        stamp = data.get('stamp')
        seq_num = data.get('sequence_num')
        msg_sec = None
        if isinstance(stamp, dict) and 'sec' in stamp and 'nanosec' in stamp:
            try:
                msg_sec = float(stamp['sec']) + float(stamp['nanosec']) * 1e-9
            except (ValueError, TypeError):
                msg_sec = None

        # Kiểm tra thứ tự và độ trễ đối với bản tin đã có
        if self._latest_session_state is not None:
            curr_sess = self._latest_session_state.get('session_id')
            new_sess = data.get('session_id')
            curr_stamp = self._latest_session_state.get('stamp')
            curr_sec = None
            if isinstance(curr_stamp, dict) and 'sec' in curr_stamp and 'nanosec' in curr_stamp:
                try:
                    curr_sec = float(curr_stamp['sec']) + float(curr_stamp['nanosec']) * 1e-9
                except (ValueError, TypeError):
                    curr_sec = None
            curr_seq = self._latest_session_state.get('sequence_num')

            # Nếu thời gian bản tin mới đi lùi về quá khứ so với bản tin hiện tại
            if curr_sec is not None and msg_sec is not None:
                if msg_sec < curr_sec - 0.001:
                    self.get_logger().warn(
                        f'Bỏ qua bản tin /tracking/session_state trễ/sai thứ tự: '
                        f'msg_stamp={msg_sec:.3f} < curr_stamp={curr_sec:.3f}'
                    )
                    return

            # Nếu cùng phiên mà sequence_num bị giảm
            if curr_sess == new_sess and curr_seq is not None and seq_num is not None:
                if seq_num < curr_seq:
                    self.get_logger().warn(
                        f'Bỏ qua bản tin /tracking/session_state có sequence_num giảm: '
                        f'seq={seq_num} < curr_seq={curr_seq}'
                    )
                    return

        self._latest_session_state = data
        self._last_session_state_mono = time.monotonic()
        self._sync_manual_state_if_changed()

    def _publish_escort_pause_pending(self, attempt_id: str = None, message: str = "Active pause requested; waiting for old Nav2 goal to stop."):
        """Phát ngay ESCORT_PAUSED (pause_confirmed=False, non-terminal) để TrackingManager -> VelocityGuard chặn vận tốc tức thời."""
        if not self.enable_escort or not self._current_session_id:
            return
        att_id = attempt_id or self._current_goal_attempt_id
        rec = self._attempts.get(att_id) if att_id else None
        self.publish_nav_status(
            status="PAUSED",
            nav_event="ESCORT_PAUSED",
            is_terminal=False,
            session_id=self._current_session_id,
            mission_id=self._current_mission_id,
            goal_attempt_id=att_id,
            nav2_uuid=rec.nav2_uuid if rec else None,
            destination_id=self._current_target_key,
            pause_confirmed=False,
            message=message,
        )

    def on_guard_status(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            self._latest_guard_status = {'_malformed': True}
            self._last_guard_status_mono = time.monotonic()
            return
        if isinstance(data, dict):
            self._latest_guard_status = data
            self._last_guard_status_mono = time.monotonic()
        else:
            self._latest_guard_status = {'_malformed': True}
            self._last_guard_status_mono = time.monotonic()

    def on_watchdog_status(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            self._latest_watchdog_status = {'_malformed': True}
            self._last_watchdog_status_mono = time.monotonic()
            return
        if isinstance(data, dict):
            self._latest_watchdog_status = data
            self._last_watchdog_status_mono = time.monotonic()
        else:
            self._latest_watchdog_status = {'_malformed': True}
            self._last_watchdog_status_mono = time.monotonic()

    def check_escort_resume_gating(self, ignore_attempt_id: str = None):
        """
        Kiểm tra fail-closed đầy đủ điều kiện an toàn trước khi cho phép RESUME trong chế độ Escort.
        - Bắt buộc đã nhận bản tin tươi và đúng kiểu dữ liệu từ cả Velocity Guard lẫn Velocity Watchdog.
        - Ngưỡng khoảng cách resume thống nhất lấy từ Velocity Guard (resume_ready & resume_dist_m).
        - Không tự lưu/xếp hàng lệnh resume khi bị từ chối.
        Trả về (allowed: bool, reason_code: str, user_speech: str).
        """
        if not self.enable_escort:
            return True, "OK", ""

        if self.has_unresolved_goals(ignore_attempt_id=ignore_attempt_id) or self._unconfirmed_terminal:
            return False, "UNRESOLVED_GOALS_PENDING", "Chưa xác nhận được chuyến đi cũ đã kết thúc, chưa thể tiếp tục."

        if self.state == MissionState.PAUSED and self._pause_confirmed is not True:
            return False, "PAUSE_NOT_CONFIRMED", "Robot đã tạm dừng nhưng mục tiêu cũ chưa kết thúc, chưa thể tiếp tục."

        if not self._current_session_id:
            return False, "NO_BOUND_SESSION", "Phiên dẫn đường hiện không còn hiệu lực, không thể tiếp tục."

        if self._latest_session_state is None or self._last_session_state_mono is None:
            return False, "NO_HEARTBEAT", "Chưa nhận được tín hiệu từ hệ thống theo dõi hành khách, chưa thể tiếp tục."

        now_mono = time.monotonic()
        if (now_mono - self._last_session_state_mono) > self.escort_heartbeat_timeout:
            return False, "HEARTBEAT_EXPIRED", "Mất tín hiệu từ hệ thống theo dõi hành khách, chưa thể tiếp tục."

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if now_sec <= 0.0:
            return False, "CLOCK_UNAVAILABLE", "Chưa xác minh được nguồn clock hệ thống."
        stamp = self._latest_session_state.get('stamp')
        if not isinstance(stamp, dict) or 'sec' not in stamp or 'nanosec' not in stamp:
            return False, "INVALID_STAMP", "Bản tin trạng thái phiên thiếu nhãn thời gian hợp lệ."
        try:
            msg_sec = float(stamp['sec']) + float(stamp['nanosec']) * 1e-9
        except (ValueError, TypeError):
            return False, "INVALID_STAMP", "Nhãn thời gian trạng thái phiên không hợp lệ."
        clock_age = now_sec - msg_sec
        if clock_age > self.escort_heartbeat_timeout:
            return False, "HEARTBEAT_EXPIRED", "Tín hiệu theo dõi hành khách đã quá hạn, chưa thể tiếp tục."
        if clock_age < -1.0:
            return False, "CLOCK_SKEW", "Thời gian bản tin không đồng bộ, chưa thể tiếp tục."

        session_id = self._latest_session_state.get('session_id')
        if not session_id or session_id != self._current_session_id:
            return False, "SESSION_MISMATCH", "Phiên hành khách đã thay đổi hoặc hết hiệu lực, vui lòng giơ tay lại."

        if self._latest_session_state.get('locked') is not True:
            return False, "NOT_LOCKED", "Không còn khóa hành khách, chưa thể tiếp tục dẫn đường."

        t_state = str(self._latest_session_state.get('state', '')).upper()
        if t_state not in ("PAUSED", "LOCKED_WAIT_DESTINATION"):
            return False, f"INVALID_TRACKING_STATE_{t_state}", f"Hệ thống theo dõi đang ở trạng thái {t_state}, chưa sẵn sàng tiếp tục."
        if t_state == "PAUSED":
            if 'pause_confirmed' not in self._latest_session_state:
                return False, "PAUSE_CONFIRMED_MISSING", "Bản tin trạng thái theo dõi thiếu xác nhận tạm dừng, chưa thể tiếp tục."
            raw_pc = self._latest_session_state.get('pause_confirmed')
            if not isinstance(raw_pc, bool):
                return False, "PAUSE_CONFIRMED_INVALID", "Bản tin trạng thái theo dõi có trường xác nhận tạm dừng không hợp lệ, chưa thể tiếp tục."
            if raw_pc is not True:
                return False, "PAUSE_NOT_CONFIRMED", "Hệ thống theo dõi chưa xác nhận mục tiêu cũ đã dừng hẳn, chưa thể tiếp tục."

        if self._latest_session_state.get('camera_ready') is False:
            return False, "CAMERA_NOT_READY", "Camera theo dõi chưa sẵn sàng, chưa thể tiếp tục."

        if self._latest_session_state.get('obs_fresh') is not True:
            return False, "OBSERVATION_STALE", "Chưa quan sát thấy hành khách ổn định, vui lòng đứng rõ trước camera rồi nói đi tiếp."

        if self._latest_session_state.get('auto_stop_active') is True:
            auto_reason = str(self._latest_session_state.get('auto_stop_reason') or 'AUTO_STOP_ACTIVE')
            return False, f"AUTO_STOP_{auto_reason}", "Điều kiện an toàn hành khách chưa đạt, chưa thể tiếp tục."

        if self._latest_session_state.get('position_valid') is not True:
            return False, "POSITION_INVALID", "Chưa xác định được vị trí khung xương hợp lệ của hành khách."

        if self._latest_session_state.get('near_edge') is True:
            return False, "PASSENGER_OUT_OF_SAFE_FOV", "Hành khách đang ở sát rìa vùng quan sát camera, vui lòng đứng vào giữa rồi nói đi tiếp."

        depth_proven = self._latest_session_state.get('depth_proven') is True
        person_dist = self._latest_session_state.get('person_distance_m')
        dist_valid = (
            depth_proven
            and person_dist is not None
            and not isinstance(person_dist, bool)
            and isinstance(person_dist, (int, float))
            and math.isfinite(person_dist)
            and float(person_dist) > 0.0
        )
        if not dist_valid:
            return False, "DEPTH_NOT_PROVEN", "Chưa đo được khoảng cách hợp lệ tới hành khách, chưa thể tiếp tục."

        # FAIL-CLOSED: Bắt buộc phải có trạng thái tươi, đầy đủ và đúng kiểu từ Velocity Guard
        if self._latest_guard_status is None or self._last_guard_status_mono is None:
            return False, "GUARD_STATUS_MISSING", "Chưa nhận được xác nhận từ bộ bảo vệ vận tốc, chưa thể tiếp tục."
        if (now_mono - self._last_guard_status_mono) > self.escort_heartbeat_timeout:
            return False, "GUARD_STATUS_STALE", "Mất tín hiệu từ bộ bảo vệ vận tốc, chưa thể tiếp tục."
        gs = self._latest_guard_status
        if (
            not isinstance(gs, dict)
            or gs.get('_malformed') is True
            or not isinstance(gs.get('resume_ready'), bool)
            or not isinstance(gs.get('reason_code'), str)
            or not isinstance(gs.get('resume_block_reason'), str)
        ):
            return False, "GUARD_STATUS_INVALID", "Bản tin trạng thái bộ bảo vệ vận tốc không hợp lệ, chưa thể tiếp tục."
        if gs['resume_ready'] is not True:
            g_reason = gs['resume_block_reason'] or gs['reason_code'] or 'BLOCKED'
            return False, f"GUARD_BLOCKED_{g_reason}", "Bộ bảo vệ vận tốc đang chặn chuyển động, chưa thể tiếp tục."
        if 'resume_dist_m' in gs:
            r_dist = gs['resume_dist_m']
            if (
                isinstance(r_dist, bool)
                or not isinstance(r_dist, (int, float))
                or not math.isfinite(r_dist)
                or float(r_dist) <= 0.0
            ):
                return False, "GUARD_STATUS_INVALID", "Ngưỡng khoảng cách từ bộ bảo vệ vận tốc không hợp lệ."
            if float(person_dist) > float(r_dist):
                return (
                    False,
                    "PASSENGER_TOO_FAR",
                    f"Hành khách đang đứng quá xa ({float(person_dist):.2f} mét), vui lòng bước lại gần hơn rồi nói đi tiếp.",
                )
        g_code = gs['reason_code'].upper()
        guard_block_prefixes = (
            'ESCORT_STOP_', 'CAMERA_', 'OBSERVATION_', 'HEARTBEAT_STALE',
            'DEGRADED_', 'INVALID_', 'NO_VALID_OBSERVATION', 'NO_SESSION_STATE',
            'ESCORT_PREDICTIVE_FOV_WAIT', 'ESCORT_PRETURN_WAIT',
        )
        if g_code.startswith(guard_block_prefixes):
            return False, f"GUARD_BLOCKED_{g_code}", "Bộ bảo vệ vận tốc đang chặn chuyển động, chưa thể tiếp tục."

        # FAIL-CLOSED: Bắt buộc phải có trạng thái tươi, đầy đủ và đúng kiểu từ Velocity Watchdog
        if self._latest_watchdog_status is None or self._last_watchdog_status_mono is None:
            return False, "WATCHDOG_STATUS_MISSING", "Chưa nhận được xác nhận từ bộ giám sát vận tốc, chưa thể tiếp tục."
        if (now_mono - self._last_watchdog_status_mono) > self.escort_heartbeat_timeout:
            return False, "WATCHDOG_STATUS_STALE", "Mất tín hiệu từ bộ giám sát vận tốc, chưa thể tiếp tục."
        ws = self._latest_watchdog_status
        if (
            not isinstance(ws, dict)
            or ws.get('_malformed') is True
            or not isinstance(ws.get('tripped'), bool)
            or not isinstance(ws.get('active_zeroing'), bool)
            or not isinstance(ws.get('reason_code'), str)
        ):
            return False, "WATCHDOG_STATUS_INVALID", "Bản tin trạng thái bộ giám sát vận tốc không hợp lệ, chưa thể tiếp tục."
        if ws['tripped'] is not False or ws['active_zeroing'] is not False:
            return False, "WATCHDOG_ACTIVE", "Bộ giám sát an toàn vận tốc đang kích hoạt, chưa thể tiếp tục."

        return True, "OK", ""

    def check_escort_gating(self):
        """
        Kiểm tra 6 điều kiện an toàn khi bật escort theo INTERFACES.md:
        1. Mất luồng nhận (stream timeout qua monotonic) <= escort_heartbeat_timeout (1.0s)
        2. Độ tươi Clock: so sánh stamp với ROS clock hiện tại <= escort_heartbeat_timeout (1.0s)
        3. session_id tồn tại và hợp lệ
        4. locked == True
        5. state == "LOCKED_WAIT_DESTINATION"
        6. obs_fresh == True
        7. Không có goal cũ chưa kết thúc
        Trả về (allowed: bool, reason_code: str, user_speech: str)
        """
        if not self.enable_escort:
            return True, "OK", ""

        if self._latest_session_state is None or self._last_session_state_mono is None:
            return False, "NO_HEARTBEAT", "Chưa nhận được tín hiệu từ hệ thống nhận diện hành khách."

        # 1. Kiểm tra mất luồng nhận (stream loss) qua thời gian monotonic
        age_mono = time.monotonic() - self._last_session_state_mono
        if age_mono > self.escort_heartbeat_timeout:
            return False, "HEARTBEAT_EXPIRED", "Mất luồng nhận tín hiệu từ hệ thống nhận diện hành khách."

        # 2. Siết kiểm tra độ mới của bản tin theo ROS Clock (hỗ trợ cả ROS time / sim time)
        now_time = self.get_clock().now()
        now_sec = now_time.nanoseconds * 1e-9
        if now_sec <= 0.0:
            return False, "CLOCK_UNAVAILABLE", "Chưa xác minh được nguồn clock của hệ thống."

        stamp = self._latest_session_state.get('stamp')
        if not isinstance(stamp, dict) or 'sec' not in stamp or 'nanosec' not in stamp:
            return False, "INVALID_STAMP", "Bản tin trạng thái phiên thiếu nhãn thời gian hợp lệ."

        try:
            msg_sec = float(stamp['sec']) + float(stamp['nanosec']) * 1e-9
        except (ValueError, TypeError):
            return False, "INVALID_STAMP", "Nhãn thời gian của bản tin không hợp lệ."

        clock_age = now_sec - msg_sec
        if clock_age > self.escort_heartbeat_timeout:
            return False, "HEARTBEAT_EXPIRED", f"Tín hiệu nhận diện hành khách đã quá hạn ({clock_age:.2f}s > {self.escort_heartbeat_timeout}s)."
        if clock_age < -1.0:
            return False, "CLOCK_SKEW", f"Thời gian bản tin không đồng bộ ({clock_age:.2f}s)."

        session_id = self._latest_session_state.get('session_id')
        if not session_id:
            return False, "NO_SESSION_ID", "Chưa có phiên phục vụ hành khách."

        locked = bool(self._latest_session_state.get('locked', False))
        if not locked:
            return False, "NOT_LOCKED", "Xin quý khách vui lòng giơ tay để tôi nhận diện trước khi chọn điểm đến."

        t_state = str(self._latest_session_state.get('state', ''))
        if t_state != "LOCKED_WAIT_DESTINATION":
            return False, f"INVALID_TRACKING_STATE_{t_state}", f"Hệ thống đang ở trạng thái {t_state}, chưa sẵn sàng nhận điểm đến mới."

        obs_fresh = bool(self._latest_session_state.get('obs_fresh', False))
        if not obs_fresh:
            return False, "OBSERVATION_STALE", "Mục tiêu bị mất dấu trước khi khởi hành, vui lòng giơ tay nhận diện lại."

        depth_proven = self._latest_session_state.get('depth_proven') is True
        person_dist = self._latest_session_state.get('person_distance_m')
        dist_ok = (
            depth_proven
            and person_dist is not None
            and not isinstance(person_dist, bool)
            and isinstance(person_dist, (int, float))
            and math.isfinite(person_dist)
            and float(person_dist) > 0.0
        )
        if not dist_ok:
            return False, "DEPTH_NOT_PROVEN", "Chưa đo được khoảng cách hợp lệ tới hành khách, vui lòng đứng rõ trước camera."

        if self._latest_session_state.get('position_valid') is not True:
            return False, "POSITION_INVALID", "Chưa xác định được vị trí khung xương hợp lệ của hành khách, vui lòng đứng rõ trước camera."

        if self.has_unresolved_goals() or self._unconfirmed_terminal:
            return False, "UNRESOLVED_GOALS_PENDING", "Chưa xác nhận được chuyến đi cũ đã kết thúc."

        return True, "OK", ""

    def _check_session_validity_for_acceptance(self, session_id: str) -> bool:
        """Kiểm tra session còn hiệu lực khi Nav2 chấp nhận goal hay không."""
        if not self.enable_escort:
            return True
        if not session_id or not self._latest_session_state or self._last_session_state_mono is None:
            return False
        if time.monotonic() - self._last_session_state_mono > self.escort_heartbeat_timeout:
            return False

        # Kiểm tra độ mới theo ROS Clock nếu clock khả dụng
        now_time = self.get_clock().now()
        now_sec = now_time.nanoseconds * 1e-9
        if now_sec > 0.0:
            stamp = self._latest_session_state.get('stamp')
            if isinstance(stamp, dict) and 'sec' in stamp and 'nanosec' in stamp:
                try:
                    msg_sec = float(stamp['sec']) + float(stamp['nanosec']) * 1e-9
                    clock_age = now_sec - msg_sec
                    if clock_age > self.escort_heartbeat_timeout or clock_age < -1.0:
                        return False
                except (ValueError, TypeError):
                    return False
            else:
                return False

        if self._latest_session_state.get('session_id') != session_id:
            return False
        if not bool(self._latest_session_state.get('locked', False)):
            return False
        if not bool(self._latest_session_state.get('obs_fresh', False)):
            return False
        if self._latest_session_state.get('depth_proven') is not True:
            return False
        person_dist = self._latest_session_state.get('person_distance_m')
        if (
            person_dist is None
            or isinstance(person_dist, bool)
            or not isinstance(person_dist, (int, float))
            or not math.isfinite(person_dist)
            or float(person_dist) <= 0.0
        ):
            return False
        if self._latest_session_state.get('camera_ready') is False:
            return False
        if self._latest_session_state.get('position_valid') is not True:
            return False
        state = str(self._latest_session_state.get('state', '')).upper()
        if state in ('ABORTING', 'FAULT', 'IDLE', 'WAITING_FOR_PASSENGER'):
            return False
        if state == 'PAUSED':
            if self._latest_session_state.get('pause_confirmed') is not True:
                return False
            allowed, _, _ = self.check_escort_resume_gating()
            return allowed
        return True

    def on_safety_request(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'Lỗi giải mã /tracking/safety_request: {exc}')
            return

        req_id = data.get('request_id')
        session_id = data.get('session_id')
        cmd = str(data.get('command', '')).upper()
        reason = data.get('reason_code', '')

        if cmd != 'ABORT':
            self.get_logger().info(f'Bỏ qua lệnh safety không phải ABORT: {cmd}')
            return

        # 1. Idempotent retry handling cho cùng request_id (kể cả khi session đã cleanup)
        if req_id and req_id in self._seen_abort_requests:
            self.get_logger().info(f'Nhận lại retry cho abort request_id={req_id}. Gửi lại ACK (idempotent).')
            info = self._last_abort_info.get(req_id, {})
            self.publish_nav_status(
                status="CANCELING",
                nav_event="CANCEL_ACKNOWLEDGED",
                is_terminal=False,
                session_id=info.get('session_id', session_id),
                mission_id=info.get('mission_id', self._current_mission_id),
                goal_attempt_id=info.get('goal_attempt_id', self._current_goal_attempt_id),
                nav2_uuid=info.get('nav2_uuid'),
                destination_id=info.get('destination_id', self._current_target_key),
                request_id=req_id,
                message="Duplicate abort request acknowledged."
            )
            return

        # 2. Chỉ xử lý request mới nếu khớp session hiện tại
        if not self._current_session_id or session_id != self._current_session_id:
            self.get_logger().warn(
                f'Bỏ qua ABORT cho session_id={session_id} (phiên hiện tại: {self._current_session_id})'
            )
            return

        rec = self._attempts.get(self._current_goal_attempt_id)
        attempt_id = self._current_goal_attempt_id
        nav2_uuid = rec.nav2_uuid if rec else None

        if req_id:
            self._seen_abort_requests.add(req_id)
            self._last_abort_info[req_id] = {
                'session_id': session_id,
                'mission_id': self._current_mission_id,
                'goal_attempt_id': attempt_id,
                'nav2_uuid': nav2_uuid,
                'destination_id': self._current_target_key
            }
        self._current_abort_request_id = req_id

        self.get_logger().warn(
            f'Tiếp nhận ABORT từ tracking cho session={session_id}, req_id={req_id}, reason={reason}.'
        )

        # Phát ACK non-terminal
        self.publish_nav_status(
            status="CANCELING",
            nav_event="CANCEL_ACKNOWLEDGED",
            is_terminal=False,
            session_id=session_id,
            mission_id=self._current_mission_id,
            goal_attempt_id=attempt_id,
            nav2_uuid=nav2_uuid,
            destination_id=self._current_target_key,
            request_id=req_id,
            message="Voice đã tiếp nhận lệnh ABORT và đang yêu cầu Nav2 hủy Goal."
        )

        # Phát TTS cảnh báo hành khách (chỉ 1 lần cho request này)
        self.say('Đã mất dấu hành khách, robot dừng hành trình dẫn đường.', mission_id=self._current_mission_id)

        # Thực thi hủy goal
        self._execute_safety_abort(attempt_id)

    def _execute_safety_abort(self, attempt_id: str):
        self._pause_confirmed = False
        rec = self._attempts.get(attempt_id)
        if self._active_goal_handle:
            self.get_logger().info(f'[{attempt_id}] Gọi cancel_goal_async cho active goal do ABORT.')
            self.state = MissionState.CANCELING
            self.publish_state()
            self.publish_feedback('CANCELING', 'SAFETY_ABORT')
            self._start_cancel_timer(attempt_id, 'safety_abort')
            cancel_fut = self._active_goal_handle.cancel_goal_async()
            cancel_fut.add_done_callback(
                lambda fut: self._on_cancel_action_response(fut, attempt_id)
            )
        elif self.state == MissionState.STARTING or (rec and rec.state == 'SENDING'):
            self.get_logger().info(f'[{attempt_id}] Đang STARTING, đánh dấu cancel_on_accept do ABORT.')
            self.state = MissionState.CANCELING
            if rec:
                rec.cancel_on_accept = True
            self._cancelled_attempts.add(attempt_id)
            self.publish_state()
            self.publish_feedback('CANCELING', 'SAFETY_ABORT')
        elif self.state in (MissionState.ANNOUNCING, MissionState.RESOLVING, MissionState.PAUSED):
            self.get_logger().info(f'Hủy tiến trình {self.state} do ABORT.')
            self._cancel_tts_timeout_timer()
            self.cancel_tts(speech_id=self._pending_speech_id, mission_id=self._current_mission_id)
            self._pending_speech_id = None
            self._cancel_planner_candidate_timer()
            self.state = MissionState.CANCELING
            self.publish_state()
            self.publish_feedback('CANCELING', 'SAFETY_ABORT')
            if not self.has_unresolved_goals():
                self._transition_to_cancelled()
        else:
            self.state = MissionState.IDLE
            self.publish_state()

    # ------------------------------------------------------------------
    # Tiếp nhận intent
    # ------------------------------------------------------------------
    def _emit_duplicate_ui_response(self, client_req_id: str):
        cached = self._ui_request_cache.get(client_req_id, {})
        payload = {
            'schema_version': '1.0',
            'session_id': cached.get('session_id') or self._current_session_id,
            'event': cached.get('event', 'DUPLICATE'),
            'status': cached.get('status', 'DUPLICATE_REQUEST'),
            'message': cached.get('message', ''),
            'mission_id': cached.get('mission_id'),
            'goal_attempt_id': cached.get('goal_attempt_id'),
            'nav2_uuid': cached.get('nav2_uuid'),
            'target_id': cached.get('destination_id'),
            'request_id': client_req_id,
            'client_request_id': client_req_id,
            'duplicate': True,
            'timestamp': time.time(),
        }
        self.pub_feedback.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.publish_ui_status()

    def on_ui_request(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as e:
            self.get_logger().warn(f'Lỗi giải mã /voice/ui_request: {e}')
            return

        if not isinstance(data, dict):
            return

        client_req_id = data.get('client_request_id')
        if not client_req_id:
            self.publish_feedback('REJECTED', 'MISSING_CLIENT_REQUEST_ID', 'Thiếu client_request_id.')
            return

        client_req_id = str(client_req_id)
        if client_req_id in self._ui_request_cache:
            self.get_logger().info(f'Yêu cầu UI trùng lặp (idempotent): {client_req_id}')
            self._emit_duplicate_ui_response(client_req_id)
            return

        req_type = str(data.get('type', '')).strip().lower()
        allow_replace = bool(data.get('allow_replace', False))

        if req_type == 'text_nlu':
            text = str(data.get('text', '')).strip()
            self._record_ui_request(client_req_id, event='PENDING_NLU', status='OK', message=text, action='text_nlu')
            self.publish_ui_status()
            self.pub_voice_text.publish(String(data=json.dumps({
                'text': text,
                'client_request_id': client_req_id,
                'source': 'ui',
                'allow_replace': allow_replace,
            }, ensure_ascii=False)))
            return

        dest_id = data.get('destination_id') or data.get('target_id')
        cat = data.get('category')
        action_map = {
            'navigate_id': 'navigate',
            'navigate': 'navigate',
            'replace_id': 'replace',
            'replace': 'replace',
            'cancel': 'cancel',
            'pause': 'pause',
            'resume': 'resume',
            'status': 'status',
        }
        mapped_action = action_map.get(req_type)
        if not mapped_action:
            self._publish_feedback_with_req(
                'REJECTED', 'UNKNOWN_UI_REQUEST_TYPE',
                f'Loại yêu cầu UI không hợp lệ: {req_type}',
                request_id=client_req_id, client_request_id=client_req_id,
            )
            return

        intent_data = {
            'schema_version': '1.0',
            'request_id': client_req_id,
            'client_request_id': client_req_id,
            'source': 'ui',
            'allow_replace': True if mapped_action == 'replace' else allow_replace,
            'action': mapped_action,
            'target_id': dest_id,
            'category': cat,
        }
        self._dispatch_intent_data(intent_data)

    def on_intent(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as e:
            self.get_logger().warn(f'Lỗi giải mã /voice/intent: {e}')
            return
        self._dispatch_intent_data(data)

    def _dispatch_intent_data(self, data: dict):
        action = data.get('action')
        req_id = data.get('request_id', f'req_{int(time.time()*1000)}')
        client_req_id = data.get('client_request_id')

        if client_req_id and client_req_id in self._ui_request_cache:
            cached = self._ui_request_cache[client_req_id]
            if cached.get('event') != 'PENDING_NLU':
                self.get_logger().info(f'Bỏ qua client_request_id trùng lặp (idempotent): {client_req_id}')
                self._emit_duplicate_ui_response(client_req_id)
                return

        # Deduplication request_id qua LRU Cache (cho voice thông thường)
        now = time.time()
        if not client_req_id and req_id in self._processed_requests:
            if now - self._processed_requests[req_id] < 10.0:
                self.get_logger().info(f'Bỏ qua request trùng lặp: {req_id}')
                return
        self._processed_requests[req_id] = now
        while len(self._processed_requests) > 200:
            self._processed_requests.popitem(last=False)

        self._active_request_id = req_id
        if client_req_id:
            self._record_ui_request(
                client_req_id,
                event='RECEIVED',
                status='OK',
                action=action,
                destination_id=data.get('target_id'),
            )

        if action == 'nlu_rejected':
            reason = data.get('reason', 'UNKNOWN_INTENT')
            speech = 'Xin lỗi, tôi chưa hiểu yêu cầu của bạn.'
            self._publish_feedback_with_req('REJECTED', reason, speech, request_id=req_id, client_request_id=client_req_id)
            return

        if action == 'navigate':
            self.handle_navigate_request(data)
        elif action == 'pause':
            self.handle_pause_request(req_id, client_req_id=client_req_id)
        elif action == 'resume':
            self.handle_resume_request(req_id, client_req_id=client_req_id)
        elif action == 'cancel':
            self.handle_cancel_request(req_id, client_req_id=client_req_id)
        elif action == 'replace':
            self.handle_replace_target(data)
        elif action == 'status':
            self.handle_status_request(req_id)

    # ------------------------------------------------------------------
    # GIAI ĐOẠN 1: Điều hướng & Chọn đích bằng Planner
    # ------------------------------------------------------------------
    def handle_navigate_request(self, data: dict):
        target_id = data.get('target_id')
        category = data.get('category')
        req_id = data.get('request_id')
        client_req_id = data.get('client_request_id')
        is_ui = (data.get('source') == 'ui') or ('allow_replace' in data and not bool(data.get('allow_replace', False)))

        if self._manual_session is not None:
            speech = 'Xe đang được điều khiển tay, vui lòng nhả nút lái trước khi chọn điểm đến.'
            self._publish_feedback_with_req('REJECTED', 'MANUAL_DRIVE_ACTIVE', speech, request_id=req_id, client_request_id=client_req_id)
            return

        # 1. Nếu không ở IDLE:
        if self.state != MissionState.IDLE:
            if self.state == MissionState.CANCELING:
                self.say('Hệ thống đang hủy chuyến đi hiện tại, vui lòng chờ.')
                self._publish_feedback_with_req('REJECTED', 'CANCELING_ACTIVE', request_id=req_id, client_request_id=client_req_id)
                return
            if is_ui and not bool(data.get('allow_replace', False)):
                speech = 'Hệ thống đang thực hiện chuyến đi khác. Vui lòng hủy chuyến hiện tại hoặc dùng lệnh đổi điểm đến.'
                self._publish_feedback_with_req('REJECTED', 'BUSY_MISSION_ACTIVE', speech, request_id=req_id, client_request_id=client_req_id)
                return
            self.get_logger().info(f'Nhận lệnh điều hướng khi state={self.state}. Chuyển sang luồng replace_target.')
            self.handle_replace_target(data)
            return

        # Guard khi escort mode bật
        if self.enable_escort:
            allowed, reason, speech = self.check_escort_gating()
            if not allowed:
                self.get_logger().warn(f'Từ chối tiếp nhận navigate do escort gating: {reason}')
                if speech:
                    self.say(speech)
                self._publish_feedback_with_req('REJECTED', f'ESCORT_{reason}', speech, request_id=req_id, client_request_id=client_req_id)
                return

        # 2. Guard khi ở IDLE mà còn goal chưa giải quyết từ trước
        if self.has_unresolved_goals() or self._unconfirmed_terminal:
            speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
            self.say(speech)
            self._publish_feedback_with_req('REJECTED', 'UNRESOLVED_GOALS_PENDING', speech, request_id=req_id, client_request_id=client_req_id)
            return

        # 3. Đích cụ thể
        if target_id:
            if target_id not in self.places or not self.places[target_id].get('enabled', True):
                name = self.places.get(target_id, {}).get('name', target_id)
                self.say(f'Địa điểm {name} hiện không khả dụng.')
                self._publish_feedback_with_req('REJECTED', 'DISABLED_OR_UNKNOWN_TARGET', request_id=req_id, client_request_id=client_req_id)
                return
            self._current_client_request_id = client_req_id
            self.start_specific_mission(target_id, req_id)
            return

        # 4. Đích theo category (nhóm điểm)
        if category:
            cat_ok, cat_reason, cat_msg = self.validate_category(
                category,
                requested_policy=data.get('selection_policy'),
            )
            if not cat_ok:
                self.say(cat_msg)
                self._publish_feedback_with_req(
                    'REJECTED', cat_reason, cat_msg,
                    request_id=req_id, client_request_id=client_req_id
                )
                return
            self._current_client_request_id = client_req_id
            self.resolve_category_and_start(category, req_id)
            return

        self.say('Không xác định được điểm đến hợp lệ.')
        self._publish_feedback_with_req('REJECTED', 'NO_TARGET_SPECIFIED', request_id=req_id, client_request_id=client_req_id)

    def validate_category(self, category: str, requested_policy=None):
        """Xác minh danh mục tồn tại, đang bật (enabled=True) và dùng chính sách được hỗ trợ."""
        if not category or category not in self.categories:
            return False, 'UNKNOWN_CATEGORY', 'Không tìm thấy danh mục yêu cầu.'
        cat_obj = self.categories[category]
        cat_name = cat_obj.get('name', category)
        if not bool(cat_obj.get('enabled', True)):
            return False, 'CATEGORY_DISABLED', f'Danh mục {cat_name} hiện đang tạm khóa.'
        raw_policy = cat_obj.get('policy')
        if raw_policy is None:
            policy = 'shortest_path'
        elif isinstance(raw_policy, str):
            policy = raw_policy.strip()
        else:
            policy = ''
        if policy not in SUPPORTED_CATEGORY_POLICIES:
            return (
                False,
                'UNSUPPORTED_CATEGORY_POLICY',
                f'Chính sách chọn điểm "{raw_policy}" của danh mục {cat_name} hiện chưa được hỗ trợ.',
            )
        if requested_policy is not None:
            req_pol = requested_policy.strip() if isinstance(requested_policy, str) else ''
            if req_pol not in SUPPORTED_CATEGORY_POLICIES:
                return (
                    False,
                    'UNSUPPORTED_CATEGORY_POLICY',
                    f'Chính sách chọn điểm "{requested_policy}" của danh mục {cat_name} hiện chưa được hỗ trợ.',
                )
        return True, 'OK', ''

    def get_valid_candidates(self, category: str):
        candidates = []
        cat_obj = self.categories.get(category)
        if not isinstance(cat_obj, dict) or not bool(cat_obj.get('enabled', True)):
            return candidates
        member_keys = cat_obj.get('members')
        if not member_keys:
            member_keys = [k for k, p in self.places.items() if p.get('category') == category]
        for key in member_keys:
            if key not in self.places:
                continue
            p = self.places[key]
            if not p.get('enabled', True):
                continue
            if p.get('frame_id', self.frame_id) != self.frame_id:
                continue
            try:
                x = float(p.get('x'))
                y = float(p.get('y'))
                yaw = float(p.get('yaw', 0.0))
                if any(math.isnan(v) or math.isinf(v) for v in (x, y, yaw)):
                    continue
            except (ValueError, TypeError):
                continue
            candidates.append(key)
        return candidates

    def resolve_category_and_start(self, category: str, req_id: str, is_resume: bool = False):
        if self.has_unresolved_goals() or self._unconfirmed_terminal:
            speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
            self.say(speech)
            self.publish_feedback('REJECTED', 'UNRESOLVED_GOALS_PENDING', speech)
            return

        cat_ok, cat_reason, cat_msg = self.validate_category(category)
        if not cat_ok:
            self.get_logger().warn(f'Từ chối resolve_category({category}): {cat_reason}')
            self.say(cat_msg)
            if is_resume and self.enable_escort:
                self._paused_resolution = {'category': category, 'req_id': req_id}
                self._resuming_from_pause = False
                self._escort_user_paused = True
                self._pause_confirmed = (not self._has_inflight_or_unresolved_goals())
                self.state = MissionState.PAUSED
                self.publish_state()
            self.publish_feedback('REJECTED', cat_reason, cat_msg)
            return

        if is_resume and self.enable_escort:
            allowed, reason, speech = self.check_escort_resume_gating()
            if not allowed:
                self.get_logger().warn(f'Từ chối resolve_category khi resume: {reason}')
                if speech:
                    self.say(speech)
                self._paused_resolution = {'category': category, 'req_id': req_id}
                self._resuming_from_pause = False
                self._escort_user_paused = True
                self._pause_confirmed = (not self._has_inflight_or_unresolved_goals())
                self.state = MissionState.PAUSED
                self.publish_feedback('REJECTED', f'ESCORT_RESUME_{reason}', speech)
                self.publish_state()
                return

        self._resolution_counter += 1
        res_id = f"res_{self._resolution_counter}_{int(time.time() * 1000) % 100000}"
        self._current_resolution_id = res_id
        self.state = MissionState.RESOLVING
        self._resolving_active = True
        self._paused_resolution = None
        if not is_resume:
            self._escort_user_paused = False
            self._pause_confirmed = False
            self._resuming_from_pause = False
        if self.enable_escort and self._latest_session_state and not self._current_session_id:
            self._current_session_id = self._latest_session_state.get('session_id')
        self.publish_state()

        candidates = self.get_valid_candidates(category)
        if not candidates:
            self._clear_target_and_visuals(clear_debug=True)
            self.say('Không tìm thấy địa điểm nào phù hợp trong danh mục.')
            if is_resume and self.enable_escort:
                self.state = MissionState.PAUSED
                self._pause_confirmed = (not self._has_inflight_or_unresolved_goals())
            else:
                self.state = MissionState.IDLE
                self._pause_confirmed = False
            self._resolving_active = False
            self._resuming_from_pause = False
            self.publish_state()
            self.publish_feedback('FAILED', 'NO_CANDIDATES')
            return

        # Kiểm tra planner action server (với timeout ngắn)
        if not self.planner_client.wait_for_server(timeout_sec=0.2):
            self.get_logger().warn('Bộ điều phối đường (planner) chưa sẵn sàng. Không thể chọn điểm tối ưu cho danh mục.')
            self._clear_target_and_visuals(clear_debug=True)
            self._resolving_active = False
            if is_resume and self.enable_escort:
                self._paused_resolution = {'category': category, 'req_id': req_id}
                self._resuming_from_pause = False
                self._escort_user_paused = True
                self._pause_confirmed = (not self._has_inflight_or_unresolved_goals())
                self.state = MissionState.PAUSED
            else:
                self.state = MissionState.IDLE
                self._pause_confirmed = False
            self.publish_state()
            speech = 'Bộ điều phối đường chưa sẵn sàng nên hiện tại tôi chưa thể tìm đường đến các điểm trong nhóm yêu cầu.'
            self.say(speech)
            self.publish_feedback('FAILED', 'PLANNER_UNAVAILABLE', speech)
            return

        self.get_logger().info(f'[{res_id}] Bắt đầu truy vấn planner cho {len(candidates)} ứng viên trong nhóm {category}...')
        self._confirmed_path = None
        self._clear_destination_visuals(clear_debug=True)
        self._planner_eval = {
            'resolution_id': res_id,
            'candidates': candidates,
            'current_idx': 0,
            'results': {},
            'paths': {},
            'req_id': req_id,
            'category': category
        }
        self._evaluate_next_planner_candidate()

    def _evaluate_next_planner_candidate(self):
        if not self._resolving_active or self.state != MissionState.RESOLVING:
            return
        eval_data = self._planner_eval
        if not eval_data:
            return
        res_id = eval_data.get('resolution_id')
        if res_id != self._current_resolution_id:
            return

        idx = eval_data['current_idx']
        candidates = eval_data['candidates']

        if idx >= len(candidates):
            self._resolving_active = False
            results = eval_data['results']
            if results:
                best_key = min(results, key=results.get)
                best_length = results[best_key]
                paths_by_key = eval_data.get('paths', {})
                best_path = paths_by_key.get(best_key)
                self.get_logger().info(f"[{res_id}] Planner đã chọn {best_key} (khoảng cách {best_length:.2f}m) trong các ứng viên: {results}")
                self._publish_planner_debug_markers(paths_by_key, results, chosen_key=best_key)
                self.start_specific_mission(best_key, eval_data['req_id'], confirmed_path=best_path)
            else:
                self.get_logger().error(f"[{res_id}] Tất cả các ứng viên đều không tìm được đường đi khả dụng.")
                self._clear_target_and_visuals(clear_debug=True)
                self.say('Hệ thống không tìm thấy đường đi tới các điểm yêu cầu.')
                self.state = MissionState.IDLE
                self.publish_state()
                self.publish_feedback('FAILED', 'NO_VALID_PATH')
            return

        cand_key = candidates[idx]
        cand_attempt_id = f"cand_{res_id}_{idx}"
        self._current_cand_attempt_id = cand_attempt_id
        place = self.places[cand_key]
        goal = ComputePathToPose.Goal()
        goal.goal = self.create_pose_stamped(place)
        goal.use_start = False
        goal.planner_id = ''

        self.get_logger().info(f"[{res_id}] Đang tính đường tới ứng viên [{idx + 1}/{len(candidates)}]: {cand_key}")
        self._cancel_planner_candidate_timer()
        self._planner_candidate_timer = self.create_timer(
            self.planner_timeout,
            lambda: self._on_planner_candidate_timeout(res_id, cand_attempt_id, cand_key),
            clock=self._steady_clock
        )
        future = self.planner_client.send_goal_async(goal)
        future.add_done_callback(
            lambda fut: self._on_planner_goal_response(fut, res_id, cand_attempt_id, cand_key)
        )

    def _cancel_planner_candidate_timer(self):
        if hasattr(self, '_planner_candidate_timer') and self._planner_candidate_timer:
            try:
                self._planner_candidate_timer.cancel()
                self.destroy_timer(self._planner_candidate_timer)
            except Exception:
                pass
            self._planner_candidate_timer = None

    def _on_planner_candidate_timeout(self, res_id: str, cand_attempt_id: str, cand_key: str):
        self._cancel_planner_candidate_timer()
        if (res_id != self._current_resolution_id or
            cand_attempt_id != getattr(self, '_current_cand_attempt_id', None) or
            not self._resolving_active or
            self.state != MissionState.RESOLVING):
            return
        self.get_logger().warn(f"[{res_id}] Timeout ({self.planner_timeout}s) tính đường cho ứng viên {cand_key}. Bỏ qua ứng viên này.")
        self._current_cand_attempt_id = None
        self._advance_planner_evaluation(res_id)

    def _on_planner_goal_response(self, future, res_id: str, cand_attempt_id: str, cand_key: str):
        if (res_id != self._current_resolution_id or
            cand_attempt_id != getattr(self, '_current_cand_attempt_id', None) or
            not self._resolving_active or
            self.state != MissionState.RESOLVING):
            try:
                gh = future.result()
                if gh and gh.accepted:
                    gh.cancel_goal_async()
            except Exception:
                pass
            return

        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f"[{res_id}] Lỗi gửi goal planner cho {cand_key}: {e}")
            self._advance_planner_evaluation(res_id)
            return

        if not goal_handle.accepted:
            self.get_logger().warn(f"[{res_id}] Planner từ chối tính đường cho {cand_key}")
            self._advance_planner_evaluation(res_id)
            return

        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(
            lambda rfut: self._on_planner_goal_result(rfut, res_id, cand_attempt_id, cand_key)
        )

    def _on_planner_goal_result(self, future, res_id: str, cand_attempt_id: str, cand_key: str):
        if (res_id != self._current_resolution_id or
            cand_attempt_id != getattr(self, '_current_cand_attempt_id', None) or
            not self._resolving_active or
            self.state != MissionState.RESOLVING):
            self.get_logger().info(f"[{res_id}] Bỏ qua kết quả muộn của candidate attempt cũ: {cand_attempt_id} ({cand_key})")
            return
        self._cancel_planner_candidate_timer()
        self._current_cand_attempt_id = None

        try:
            wrapped_result = future.result()
            res = wrapped_result.result
            error_code = getattr(res, 'error_code', 0)
            path = getattr(res, 'path', None)
            poses = getattr(path, 'poses', []) if path else []

            if error_code == 0 and len(poses) >= 2:
                length = compute_path_length(path)
                self._planner_eval['results'][cand_key] = length
                self._planner_eval.setdefault('paths', {})[cand_key] = path
                place = self.places.get(cand_key, {})
                self.get_logger().info(
                    f"[{res_id}] Ứng viên {cand_key}: pose=({float(place.get('x', 0.0)):.2f}, "
                    f"{float(place.get('y', 0.0)):.2f}, yaw={float(place.get('yaw', 0.0)):.2f}), "
                    f"đường đi hợp lệ = {length:.2f}m"
                )
            elif 100 <= error_code < 200:
                self.get_logger().warn(f"[{res_id}] Ứng viên {cand_key}: Lỗi TF (error_code={error_code})")
            else:
                self.get_logger().warn(f"[{res_id}] Ứng viên {cand_key}: Không tìm thấy đường đi (error_code={error_code}, poses={len(poses)})")
        except Exception as e:
            self.get_logger().error(f"[{res_id}] Lỗi đọc kết quả path cho {cand_key}: {e}")

        self._advance_planner_evaluation(res_id)

    def _advance_planner_evaluation(self, res_id: str):
        self._cancel_planner_candidate_timer()
        if (res_id != self._current_resolution_id or
            not self._resolving_active or
            self.state != MissionState.RESOLVING):
            return
        self._planner_eval['current_idx'] += 1
        self._evaluate_next_planner_candidate()

    # ------------------------------------------------------------------
    # GIAI ĐOẠN 2 & 3: Khởi động nhiệm vụ cụ thể & Đồng bộ TTS
    # ------------------------------------------------------------------
    def validate_target(self, target_key: str, category: str = None) -> str:
        """Xác minh điểm đến hợp lệ (tọa độ hữu hạn x, y, yaw, đúng map/frame)."""
        if target_key and target_key in self.places and self.places[target_key].get('enabled', True):
            p = self.places[target_key]
            if p.get('frame_id', self.frame_id) == self.frame_id:
                try:
                    x = float(p.get('x'))
                    y = float(p.get('y'))
                    yaw = float(p.get('yaw', 0.0))
                    if not any(math.isnan(v) or math.isinf(v) for v in (x, y, yaw)):
                        return target_key
                except (ValueError, TypeError):
                    pass
        return None

    def start_specific_mission(self, target_key: str, req_id: str, custom_speech: str = None, confirmed_path=None, is_resume: bool = None):
        resuming = self._resuming_from_pause if is_resume is None else bool(is_resume)
        if self.enable_escort:
            if resuming:
                allowed, reason, speech = self.check_escort_resume_gating()
                if not allowed:
                    self.get_logger().warn(f'Từ chối start_specific_mission (resume) do escort gating: {reason}')
                    if speech:
                        self.say(speech)
                    self.publish_feedback('REJECTED', f'ESCORT_RESUME_{reason}', speech)
                    self.state = MissionState.PAUSED
                    self._pause_confirmed = True
                    self._escort_user_paused = True
                    self._resuming_from_pause = False
                    self.publish_state()
                    return
            else:
                allowed, reason, speech = self.check_escort_gating()
                if not allowed:
                    self.get_logger().warn(f'Từ chối start_specific_mission do escort gating: {reason}')
                    if speech:
                        self.say(speech)
                    self.publish_feedback('REJECTED', f'ESCORT_{reason}', speech)
                    self.state = MissionState.IDLE
                    self.publish_state()
                    return

        if not (resuming and self._current_mission_id):
            self._mission_counter += 1
            self._current_mission_id = f"mis_{self._session_start_ms}_{self._mission_counter}"
        self._current_request_id = req_id
        self._current_target_key = target_key
        if not resuming:
            self._escort_user_paused = False
            self._pause_confirmed = False
            self._resuming_from_pause = False
        if self.enable_escort and self._latest_session_state:
            self._current_session_id = self._latest_session_state.get('session_id')

        place = self.places[target_key]
        self._current_target_name = place.get('name', target_key)
        self._current_target_pose = self.create_pose_stamped(place)
        self._confirmed_path = confirmed_path
        self._paused_resolution = None

        if confirmed_path is None:
            self._clear_destination_visuals(clear_debug=True)

        # Hiển thị điểm đến và đường đi đã chốt lên RViz TRƯỚC khi phát câu xác nhận
        self._publish_confirmed_destination_visuals()
        self.get_logger().info(
            f"[{self._current_mission_id}] Đã chốt đích {self._current_target_key} "
            f"({self._current_target_name}) pose=({self._current_target_pose.pose.position.x:.2f}, "
            f"{self._current_target_pose.pose.position.y:.2f}); phát TTS xác nhận trước khi gửi NavigateToPose."
        )

        # Trạng thái ANNOUNCING: Phát câu nói và chờ tts_ack
        self.state = MissionState.ANNOUNCING
        self.publish_state()

        if custom_speech:
            speech = custom_speech
        else:
            speech = f'Tôi sẽ dẫn bạn đến {self._current_target_name}. Xin hãy đi theo tôi.'

        self._pending_speech_id = self.say(speech, mission_id=self._current_mission_id)
        self.publish_feedback('ANNOUNCING', 'OK', speech)

        # Khởi động timer cho speech này
        self._start_tts_timeout_timer(self._pending_speech_id)

    def create_pose_stamped(self, place: dict) -> PoseStamped:
        p = PoseStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = place.get('frame_id', self.frame_id)
        p.pose.position.x = float(place.get('x', 0.0))
        p.pose.position.y = float(place.get('y', 0.0))
        p.pose.position.z = 0.0
        yaw = float(place.get('yaw', 0.0))
        qx, qy, qz, qw = yaw_to_quat(yaw)
        p.pose.orientation.x = qx
        p.pose.orientation.y = qy
        p.pose.orientation.z = qz
        p.pose.orientation.w = qw
        return p

    def send_nav_goal(self, is_resume: bool = None):
        if self.state != MissionState.STARTING:
            self.get_logger().info(f'Bỏ qua send_nav_goal vì trạng thái hiện tại là {self.state} (không còn STARTING).')
            return
        resuming = self._resuming_from_pause if is_resume is None else bool(is_resume)
        if self.enable_escort:
            if resuming:
                allowed, reason, speech = self.check_escort_resume_gating()
                if not allowed:
                    self.get_logger().warn(f'Chặn dispatch goal resume do không thỏa điều kiện escort: {reason}')
                    if speech:
                        self.say(speech)
                    req_id = self._pending_resume_req_id
                    c_req_id = self._pending_resume_client_req_id
                    self._pending_resume_req_id = None
                    self._pending_resume_client_req_id = None
                    self._resuming_from_pause = False
                    self.state = MissionState.PAUSED
                    self._pause_confirmed = (not self._has_inflight_or_unresolved_goals())
                    self._escort_user_paused = True
                    self._publish_feedback_with_req('REJECTED', f'ESCORT_RESUME_{reason}', speech, request_id=req_id, client_request_id=c_req_id)
                    self.publish_state()
                    return
            else:
                allowed, reason, speech = self.check_escort_gating()
                if not allowed:
                    self.get_logger().warn(f'Chặn dispatch goal Nav2 do không thỏa điều kiện escort: {reason}')
                    if speech:
                        self.say(speech)
                    self.publish_feedback('REJECTED', f'ESCORT_{reason}', speech)
                    self._clear_target_and_visuals(clear_debug=True)
                    self.state = MissionState.IDLE
                    self._pending_replace_target = None
                    self._pending_replace_category = None
                    self.publish_state()
                    return
            self._current_session_id = self._latest_session_state.get('session_id')

        if self.has_unresolved_goals():
            self.get_logger().error('Không thể gửi goal Nav2: còn attempt chưa xác minh.')
            speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
            self.say(speech)
            self.publish_feedback('REJECTED', 'UNRESOLVED_GOALS_PENDING', speech)
            self.state = MissionState.IDLE
            self.publish_state()
            return

        if not self._current_target_pose or (
            self._current_target_key and not self.validate_target(self._current_target_key)
        ):
            target_desc = self._current_target_name or self._current_target_key or 'đã chọn'
            self.get_logger().error(f'Điểm đến đã chốt ({target_desc}) không còn hợp lệ hoặc không khả dụng trước khi gửi goal Nav2!')
            speech = f'Địa điểm {target_desc} hiện không còn khả dụng để dẫn đường.'
            self._clear_target_and_visuals(clear_debug=True)
            self.say(speech)
            self.publish_feedback('FAILED', 'TARGET_BECAME_UNAVAILABLE', speech)
            self.state = MissionState.IDLE
            self.publish_state()
            return

        self._goal_attempt_counter += 1
        attempt_id = f"att_{self._session_start_ms}_{self._goal_attempt_counter}"
        self._current_goal_attempt_id = attempt_id
        self._final_xy_reached = False
        self._final_xy_attempt_id = attempt_id
        self._final_xy_max_drift_m = 0.0
        mission_id = self._current_mission_id
        rec = GoalAttemptRecord(attempt_id, mission_id, self._current_target_key, self._current_target_name, session_id=self._current_session_id)

        goal_u = uuid.uuid4()
        rec.nav2_uuid = goal_u.hex
        msg_uuid = MsgUUID(uuid=list(goal_u.bytes))

        self._attempts[attempt_id] = rec
        self._unresolved_attempts.add(attempt_id)

        goal = NavigateToPose.Goal()
        goal.pose = copy.deepcopy(self._current_target_pose)
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        self.get_logger().info(
            f'[{attempt_id}] Gửi goal tới Nav2 cho mission {mission_id} '
            f'(target={self._current_target_key}, name={self._current_target_name}, '
            f'pose=({goal.pose.pose.position.x:.2f}, {goal.pose.pose.position.y:.2f}), uuid={rec.nav2_uuid})...'
        )
        self.publish_feedback(
            'NAV_GOAL_DISPATCHED', 'OK',
            f'Gửi goal {self._current_target_key} tới Nav2 (attempt={attempt_id}, uuid={rec.nav2_uuid})'
        )
        self._start_acceptance_timer(attempt_id)
        try:
            future = self.nav_client.send_goal_async(
                goal,
                feedback_callback=lambda f_msg: self.on_nav_feedback(f_msg.feedback, attempt_id),
                goal_uuid=msg_uuid
            )
        except TypeError:
            future = self.nav_client.send_goal_async(
                goal,
                feedback_callback=lambda f_msg: self.on_nav_feedback(f_msg.feedback, attempt_id)
            )
        self._pending_goal_future = future
        future.add_done_callback(
            lambda fut: self.on_goal_response(fut, attempt_id, mission_id)
        )

    def on_nav_feedback(self, feedback_msg, attempt_id: str):
        # Bỏ qua feedback của attempt cũ
        if attempt_id != self._current_goal_attempt_id or self.state != MissionState.NAVIGATING:
            return

        self._distance_remaining = getattr(feedback_msg, 'distance_remaining', None)
        eta_obj = getattr(feedback_msg, 'estimated_time_remaining', None)
        if eta_obj:
            self._eta_seconds = getattr(eta_obj, 'sec', None)
        self._last_feedback_time = time.time()
        self.publish_state()

    def on_goal_response(self, future, attempt_id: str, mission_id: str):
        # Chỉ dừng acceptance timer của chính attempt này
        self._stop_acceptance_timer(attempt_id)
        if self._pending_goal_future == future:
            self._pending_goal_future = None

        rec = self._get_or_create_attempt(attempt_id, mission_id)
        is_revoked = (attempt_id in self._revoked_attempts or attempt_id in self._cancelled_attempts or rec.cancel_on_accept)
        is_outdated_mission = (mission_id != self._current_mission_id or attempt_id != self._current_goal_attempt_id)

        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f'[{attempt_id}] Lỗi nhận goal handle: {e}')
            self._mark_attempt_unconfirmed(attempt_id, GoalStatus.STATUS_UNKNOWN)
            if not is_outdated_mission and self.state == MissionState.PAUSED and not self._pause_confirmed:
                self._pause_confirmed = False
                if self.enable_escort:
                    self._escort_user_paused = True
                    self._publish_escort_pause_pending(
                        attempt_id=attempt_id,
                        message=f"Goal response exception while paused ({e}); motion remains blocked.",
                    )
                speech = 'Chưa xác nhận được mục tiêu cũ đã kết thúc. Robot giữ trạng thái tạm dừng chặn an toàn.'
                self.say(speech)
                self.publish_feedback('FAILED', 'GOAL_RESPONSE_EXCEPTION', speech)
                self.publish_state()
            elif not is_outdated_mission and not is_revoked:
                self.state = MissionState.IDLE
                speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
                self.say(speech)
                self.publish_feedback('FAILED', 'GOAL_RESPONSE_EXCEPTION', speech)
                self.publish_state()
            return

        # Goal bị từ chối bởi server lúc gửi goal -> Đây là bằng chứng xác nhận request bị từ chối
        if not goal_handle.accepted:
            self.get_logger().warn(f'[{attempt_id}] Goal bị Nav2 từ chối.')
            rec.goal_handle = goal_handle
            rec.state = 'REJECTED'
            self._confirm_attempt_terminal(attempt_id, GoalStatus.STATUS_ABORTED)

            # Callback reject của attempt cũ (cùng mission hoặc khác mission):
            # Chỉ được cập nhật bản ghi của chính attempt đó, không đổi trạng thái chuyến hiện tại hoặc gọi pending replace!
            if mission_id != self._current_mission_id or attempt_id != self._current_goal_attempt_id:
                self.get_logger().info(
                    f'[{attempt_id}] Callback reject của attempt cũ '
                    f'(attempt={attempt_id}, current_att={self._current_goal_attempt_id}, '
                    f'mission={mission_id}, current_mis={self._current_mission_id}), không tác động chuyến hiện tại.'
                )
                return

            if self._pending_replace_target or self._pending_replace_category:
                self._execute_pending_replace()
                return
            elif self.state == MissionState.PAUSED and not self._pause_confirmed:
                self._transition_to_paused()
                return
            elif self.state == MissionState.CANCELING:
                self._transition_to_cancelled()
                return
            elif self._resuming_from_pause and self.enable_escort:
                req_id = self._pending_resume_req_id
                c_req_id = self._pending_resume_client_req_id
                self._pending_resume_req_id = None
                self._pending_resume_client_req_id = None
                self._resuming_from_pause = False
                self._escort_user_paused = True
                self._pause_confirmed = (not self._has_inflight_or_unresolved_goals())
                self.state = MissionState.PAUSED
                speech = 'Hệ thống điều hướng từ chối yêu cầu tiếp tục lúc này. Robot giữ trạng thái tạm dừng.'
                self.say(speech)
                self._publish_feedback_with_req('REJECTED', 'GOAL_REJECTED', speech, request_id=req_id, client_request_id=c_req_id)
                self.publish_state()
                return

            self._clear_target_and_visuals(clear_debug=True)
            self.say('Tôi không thể di chuyển tới đó lúc này.')
            self.state = MissionState.IDLE
            self.publish_state()
            self.publish_feedback('REJECTED', 'GOAL_REJECTED')
            return

        # Trích xuất UUID Nav2 nếu có
        rec.goal_handle = goal_handle
        rec.state = 'ACCEPTED'
        if hasattr(goal_handle, 'goal_id') and hasattr(goal_handle.goal_id, 'uuid'):
            try:
                rec.nav2_uuid = bytes(goal_handle.goal_id.uuid).hex()
            except Exception:
                pass

        # Goal được chấp nhận nhưng đã bị thu hồi / cancel / timeout trước đó
        if is_outdated_mission or is_revoked:
            self.get_logger().info(f'[{attempt_id}] Thu hồi goal cũ được chấp nhận muộn (uuid={rec.nav2_uuid}).')
            rec.state = 'CANCEL_REQUESTED'
            if not is_outdated_mission:
                self._active_goal_handle = goal_handle
                purpose = 'pause' if self.state == MissionState.PAUSED else 'cancel'
                self._start_cancel_timer(attempt_id, purpose=purpose)
            cancel_fut = goal_handle.cancel_goal_async()
            cancel_fut.add_done_callback(
                lambda cf: self._on_delayed_cancel_confirmed(cf, attempt_id, goal_handle)
            )
            # Đồng thời theo dõi terminal result của goal thu hồi
            goal_handle.get_result_async().add_done_callback(
                lambda rf: self._on_delayed_cancel_terminal_result(rf, attempt_id, mission_id)
            )
            return

        # Goal được chấp nhận bình thường cho mission hiện tại
        # Kiểm tra tính hợp lệ của session nếu escort bật
        if self.enable_escort:
            if self._resuming_from_pause:
                resume_ok, resume_reason, resume_speech = self.check_escort_resume_gating(ignore_attempt_id=attempt_id)
                if not resume_ok:
                    self.get_logger().warn(
                        f'[{attempt_id}] Điều kiện an toàn resume bị vi phạm lúc Nav2 chấp nhận goal ({resume_reason})! '
                        f'Hủy goal ngay lập tức và giữ trạng thái chặn.'
                    )
                    self._resuming_from_pause = False
                    self._escort_user_paused = True
                    self._pause_confirmed = False
                    req_id = self._pending_resume_req_id
                    c_req_id = self._pending_resume_client_req_id
                    self._pending_resume_req_id = None
                    self._pending_resume_client_req_id = None
                    rec.state = 'CANCEL_REQUESTED'
                    self._active_goal_handle = goal_handle
                    self.state = MissionState.PAUSED
                    self._publish_escort_pause_pending(attempt_id=attempt_id, message=f"Resume aborted on accept: {resume_reason}")
                    self._start_cancel_timer(attempt_id, purpose='pause')
                    cancel_fut = goal_handle.cancel_goal_async()
                    cancel_fut.add_done_callback(
                        lambda cf: self._on_delayed_cancel_confirmed(cf, attempt_id, goal_handle)
                    )
                    goal_handle.get_result_async().add_done_callback(
                        lambda rf: self._on_delayed_cancel_terminal_result(rf, attempt_id, mission_id)
                    )
                    if resume_speech:
                        self.say(resume_speech)
                    self._publish_feedback_with_req(
                        'REJECTED',
                        f'ESCORT_RESUME_{resume_reason}',
                        resume_speech,
                        request_id=req_id,
                        client_request_id=c_req_id,
                    )
                    self.publish_state()
                    return
            else:
                sess_valid = self._check_session_validity_for_acceptance(rec.session_id)
                if not sess_valid:
                    self.get_logger().warn(
                        f'[{attempt_id}] Session {rec.session_id} mất hiệu lực trong lúc chờ Nav2 chấp nhận goal! '
                        f'Hủy goal ngay lập tức và không xác nhận khởi hành.'
                    )
                    rec.state = 'CANCEL_REQUESTED'
                    self._active_goal_handle = goal_handle
                    self._start_cancel_timer(attempt_id, purpose='cancel')
                    cancel_fut = goal_handle.cancel_goal_async()
                    cancel_fut.add_done_callback(
                        lambda cf: self._on_delayed_cancel_confirmed(cf, attempt_id, goal_handle)
                    )
                    goal_handle.get_result_async().add_done_callback(
                        lambda rf: self._on_delayed_cancel_terminal_result(rf, attempt_id, mission_id)
                    )
                    self.state = MissionState.CANCELING
                    speech = 'Mục tiêu bị mất dấu, hủy chuyến đi vừa khởi tạo.'
                    self.say(speech)
                    self.publish_feedback('CANCELING', 'SESSION_LOST_ON_ACCEPT', speech)
                    self.publish_state()
                    return

        was_resuming = self._resuming_from_pause
        resume_req_id = self._pending_resume_req_id
        resume_client_req_id = self._pending_resume_client_req_id
        self._resuming_from_pause = False
        self._pending_resume_req_id = None
        self._pending_resume_client_req_id = None
        self._escort_user_paused = False
        self._pause_confirmed = False

        self._active_goal_handle = goal_handle
        self.get_logger().info(f'[{attempt_id}] Goal được Nav2 chấp nhận (uuid={rec.nav2_uuid}). Bắt đầu di chuyển.')
        self._clear_preview_path()
        self.state = MissionState.NAVIGATING
        self.publish_state()
        if was_resuming and self.enable_escort:
            speech = 'Chúng ta tiếp tục di chuyển.'
            self.say(speech)
            self._publish_feedback_with_req(
                'RESUMED', 'OK', speech,
                request_id=resume_req_id,
                client_request_id=resume_client_req_id,
            )
        self.publish_feedback('STARTED', 'GOAL_ACCEPTED')

        if self.enable_escort:
            self.publish_nav_status(
                status="NAVIGATING",
                nav_event="NAVIGATION_STARTED",
                is_terminal=False,
                session_id=rec.session_id,
                mission_id=mission_id,
                goal_attempt_id=attempt_id,
                nav2_uuid=rec.nav2_uuid,
                destination_id=rec.target_id,
                message=f"Navigating to {rec.target_name or rec.target_id}"
            )

        # Chờ kết quả điều hướng
        goal_handle.get_result_async().add_done_callback(
            lambda fut: self.on_goal_result(fut, attempt_id, mission_id)
        )

    def _on_delayed_cancel_confirmed(self, future, attempt_id: str, goal_handle=None):
        self._stop_cancel_timer(attempt_id)
        rec = self._attempts.get(attempt_id)
        if rec and rec.is_terminal_confirmed:
            return
        try:
            res = future.result()
            return_code = getattr(res, 'return_code', 0)
            goals_canceling = getattr(res, 'goals_canceling', [])
            is_accepted = (return_code == 0 and len(goals_canceling) > 0)
            if not is_accepted:
                if rec:
                    rec.state = 'CANCEL_REJECTED'
                self.get_logger().warn(f'[{attempt_id}] Server từ chối hủy goal thu hồi muộn (code={return_code}).')
                self.publish_feedback('WARNING', 'REVOKED_GOAL_CANCEL_REJECTED', f'Goal cũ {attempt_id} từ chối hủy')
                if attempt_id == self._current_goal_attempt_id and self.state == MissionState.PAUSED and not self._pause_confirmed:
                    self._unconfirmed_terminal = True
                    self._pause_confirmed = False
                    if self.enable_escort:
                        self._escort_user_paused = True
                        self._publish_escort_pause_pending(
                            attempt_id=attempt_id,
                            message=f"Nav2 rejected cancel for late-accepted goal (code={return_code}); motion remains blocked.",
                        )
                    speech = 'Hệ thống điều hướng từ chối hủy mục tiêu cũ. Robot giữ trạng thái tạm dừng chặn an toàn.'
                    self.say(speech)
                    self.publish_feedback('PAUSE_CANCEL_REJECTED', f'RETURN_CODE_{return_code}', speech)
                    self.publish_state()
            else:
                if rec:
                    rec.state = 'CANCEL_ACCEPTED'
                self.get_logger().info(f'[{attempt_id}] Server chấp nhận hủy goal thu hồi muộn (return_code={return_code}). Đang chờ kết quả terminal...')
                if attempt_id == self._current_goal_attempt_id and (
                    (self.state == MissionState.PAUSED and not self._pause_confirmed)
                    or self.state == MissionState.CANCELING
                ):
                    purpose = 'pause' if self.state == MissionState.PAUSED else 'cancel'
                    self._start_cancel_terminal_timer(attempt_id, purpose=purpose)
        except Exception as e:
            if rec:
                rec.state = 'CANCEL_ERROR'
            self.get_logger().error(f'[{attempt_id}] Lỗi hủy goal thu hồi muộn: {e}')
            if attempt_id == self._current_goal_attempt_id and self.state == MissionState.PAUSED and not self._pause_confirmed:
                self._unconfirmed_terminal = True
                self._pause_confirmed = False
                if self.enable_escort:
                    self._escort_user_paused = True
                    self._publish_escort_pause_pending(
                        attempt_id=attempt_id,
                        message=f"Cancel error for late-accepted goal ({e}); motion remains blocked.",
                    )
                speech = 'Lỗi khi hủy mục tiêu cũ. Robot giữ trạng thái tạm dừng chặn an toàn.'
                self.say(speech)
                self.publish_feedback('PAUSE_CANCEL_ERROR', 'CANCEL_EXCEPTION', speech)
                self.publish_state()

    def _on_delayed_cancel_terminal_result(self, future, attempt_id: str, mission_id: str):
        self._stop_cancel_timer(attempt_id)
        self._stop_cancel_terminal_timer(attempt_id)
        rec = self._get_or_create_attempt(attempt_id, mission_id)
        if rec.is_terminal_confirmed:
            self.get_logger().info(
                f'[{attempt_id}] Attempt đã có terminal xác nhận trước đó (status={rec.terminal_status}), '
                f'bỏ qua callback terminal muộn/lặp.'
            )
            return
        if attempt_id == self._current_goal_attempt_id and (
            self._active_goal_handle is None or self._active_goal_handle == rec.goal_handle
        ):
            self._active_goal_handle = None
        try:
            res = future.result()
            status = getattr(res, 'status', GoalStatus.STATUS_UNKNOWN)
        except Exception as e:
            self.get_logger().error(f'[{attempt_id}] Lỗi lấy terminal result cho goal thu hồi muộn: {e}')
            status = GoalStatus.STATUS_UNKNOWN

        self.get_logger().info(f'[{attempt_id}] Goal thu hồi muộn kết thúc với status: {status}')

        # 1. Chỉ giải phóng attempt khi có bằng chứng goal đã kết thúc rõ ràng
        is_terminal_confirmed = (status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED))
        is_escort_pause_delayed = (
            self.enable_escort
            and status == GoalStatus.STATUS_CANCELED
            and mission_id == self._current_mission_id
            and attempt_id == self._current_goal_attempt_id
            and self.state == MissionState.PAUSED
            and not self._pause_confirmed
            and not (self._pending_replace_target or self._pending_replace_category)
            and not self._current_abort_request_id
        )
        if is_terminal_confirmed:
            self._confirm_attempt_terminal(attempt_id, status)
            if self.enable_escort and rec.session_id and not is_escort_pause_delayed:
                status_map = {
                    GoalStatus.STATUS_CANCELED: "CANCELED",
                    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                    GoalStatus.STATUS_ABORTED: "ABORTED"
                }
                status_str = status_map.get(status, f"STATUS_{status}")
                self.publish_nav_status(
                    status=status_str,
                    nav_event="GOAL_COMPLETED",
                    is_terminal=True,
                    session_id=rec.session_id,
                    mission_id=mission_id,
                    goal_attempt_id=attempt_id,
                    nav2_uuid=rec.nav2_uuid,
                    destination_id=rec.target_id,
                    request_id=self._current_abort_request_id if status_str == "CANCELED" else None,
                    message=f"Delayed goal completed with status {status_str}"
                )
        else:
            self.get_logger().warn(
                f'[{attempt_id}] Chưa xác minh được terminal result (status={status}). Giữ attempt trong unresolved_attempts.'
            )
            self._mark_attempt_unconfirmed(attempt_id, status)

        # 2. Xác minh mission_id VÀ attempt_id trước khi thay đổi chuyến hiện tại hoặc thực thi pending replace
        if mission_id != self._current_mission_id or attempt_id != self._current_goal_attempt_id:
            self.get_logger().info(
                f'[{attempt_id}] Callback của attempt cũ (attempt={attempt_id}, current_att={self._current_goal_attempt_id}, '
                f'mission={mission_id}, current_mis={self._current_mission_id}), không tác động chuyến hiện tại.'
            )
            return

        # 3. Phân biệt rõ trong CANCELING (gồm cả hủy chuyến và hủy goal cũ để đổi đích)
        if self.state == MissionState.CANCELING:
            if status == GoalStatus.STATUS_CANCELED:
                if (self._pending_replace_target or self._pending_replace_category) and not self._current_abort_request_id:
                    self._execute_pending_replace()
                    return
                self._pending_replace_target = None
                self._pending_replace_category = None
                self._transition_to_cancelled()
                return
            self._pending_replace_target = None
            self._pending_replace_category = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._pause_confirmed = False
                self._escort_user_paused = False
                speech = f'Chúng ta đã tới {self._current_target_name} trước khi lệnh hủy có hiệu lực. Chúc bạn chuyến đi vui vẻ!'
                self.say(speech)
                self.publish_feedback('SUCCEEDED', 'ARRIVED_BEFORE_CANCEL', speech)
                self._clear_target_and_visuals(clear_debug=True)
                self.state = MissionState.IDLE
                self.publish_state()
                return
            elif status == GoalStatus.STATUS_ABORTED:
                self._pause_confirmed = False
                self._escort_user_paused = False
                speech = 'Tôi gặp trở ngại trên đường đi và không thể tiếp tục.'
                self.say(speech)
                self.publish_feedback('FAILED', 'ABORTED', speech)
                self._clear_target_and_visuals(clear_debug=True)
                self.state = MissionState.IDLE
                self.publish_state()
                return
            else:
                speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
                self.say(speech)
                self.publish_feedback('FAILED', 'CANCEL_UNCONFIRMED_TERMINAL', speech)
                self.state = MissionState.IDLE
                self.publish_state()
                return

        # 4. Khi KHÔNG ở CANCELING:
        # Nếu goal kết thúc SUCCEEDED trước khi lệnh hủy tới nơi
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'[{attempt_id}] Goal thu hồi muộn đã hoàn thành SUCCEEDED trước khi dừng.')
            self._pause_confirmed = False
            self._escort_user_paused = False
            speech = f'Chúng ta đã tới {rec.target_name or self._current_target_name}. Chúc bạn chuyến đi vui vẻ!'
            self.say(speech)
            self.publish_feedback('SUCCEEDED', 'OK', speech)
            self.state = MissionState.IDLE
            self._current_target_key = None
            self._current_target_name = None
            self._current_target_pose = None
            self._pending_replace_target = None
            self._pending_replace_category = None
            self.publish_state()
            return

        # Nếu goal kết thúc ABORTED
        if status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn(f'[{attempt_id}] Goal thu hồi muộn bị ABORTED.')
            self._pause_confirmed = False
            self._escort_user_paused = False
            speech = 'Tôi gặp trở ngại trên đường đi và không thể tiếp tục.'
            self.say(speech)
            self.publish_feedback('FAILED', 'ABORTED', speech)
            self.state = MissionState.IDLE
            self._current_target_key = None
            self._current_target_name = None
            self._current_target_pose = None
            self._pending_replace_target = None
            self._pending_replace_category = None
            self.publish_state()
            return

        # Nếu goal kết thúc CANCELED
        if status == GoalStatus.STATUS_CANCELED:
            if self._pending_replace_target or self._pending_replace_category:
                self._execute_pending_replace()
                return
            elif self.state == MissionState.PAUSED and not self._pause_confirmed:
                self._transition_to_paused()
                return
            else:
                self._transition_to_cancelled()
                return

        # Trạng thái UNKNOWN hoặc exception khi không ở CANCELING
        self.get_logger().warn(f'[{attempt_id}] Goal thu hồi muộn kết thúc với trạng thái không xác định: {status}')
        if self.enable_escort and self.state == MissionState.PAUSED and not self._pause_confirmed:
            self._unconfirmed_terminal = True
            self._escort_user_paused = True
            self._pause_confirmed = False
            self._publish_escort_pause_pending(attempt_id=attempt_id, message=f"Delayed goal ended with unconfirmed status {status}; motion remains blocked.")
            speech = 'Chưa xác nhận được mục tiêu cũ đã kết thúc. Robot giữ trạng thái tạm dừng chặn an toàn.'
            self.say(speech)
            self.publish_feedback('FAILED', f'UNCONFIRMED_STATUS_{status}', speech)
            self.publish_state()
            return
        speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
        self.say(speech)
        self.publish_feedback('FAILED', f'UNCONFIRMED_STATUS_{status}', speech)
        self.state = MissionState.IDLE
        self._pending_replace_target = None
        self._pending_replace_category = None
        self.publish_state()

    def on_goal_result(self, future, attempt_id: str, mission_id: str):
        self._stop_cancel_timer(attempt_id)
        self._stop_cancel_terminal_timer(attempt_id)

        # Bỏ qua nếu không phải attempt hiện tại của mission hiện tại.
        # Callback attempt cũ chỉ cập nhật bản ghi của đúng attempt, không đổi trạng thái chuyến hiện tại!
        # Tuyệt đối không xóa _unconfirmed_terminal của mission mới khi callback cũ về muộn!
        if attempt_id != self._current_goal_attempt_id or mission_id != self._current_mission_id:
            self.get_logger().warn(f'Bỏ qua goal result của attempt cũ: {attempt_id}')
            rec = self._attempts.get(attempt_id)
            if rec and rec.is_terminal_confirmed:
                return
            try:
                status = future.result().status
            except Exception:
                status = GoalStatus.STATUS_UNKNOWN
            if rec:
                rec.terminal_status = status
                if status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED):
                    rec.is_terminal_confirmed = True
                    rec.state = 'TERMINAL_CONFIRMED'
                    self._unresolved_attempts.discard(attempt_id)
                else:
                    self._mark_attempt_unconfirmed(attempt_id, status)
            return

        rec = self._get_or_create_attempt(attempt_id, mission_id)
        if rec.is_terminal_confirmed:
            self.get_logger().info(
                f'[{attempt_id}] Attempt đã có terminal xác nhận trước đó (status={rec.terminal_status}), '
                f'bỏ qua callback terminal muộn/lặp.'
            )
            return

        try:
            status = future.result().status
        except Exception as e:
            self.get_logger().error(f'[{attempt_id}] Lỗi lấy kết quả goal: {e}')
            status = GoalStatus.STATUS_UNKNOWN

        self.get_logger().info(f'[{attempt_id}] Goal kết thúc terminal với status: {status}')

        is_terminal_confirmed = (status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED))
        is_escort_pause_cancel = (
            self.enable_escort
            and status == GoalStatus.STATUS_CANCELED
            and self.state == MissionState.PAUSED
            and not self._pause_confirmed
            and not (self._pending_replace_target or self._pending_replace_category)
            and not self._current_abort_request_id
        )
        if is_terminal_confirmed:
            self._confirm_attempt_terminal(attempt_id, status)
            if self.enable_escort and not is_escort_pause_cancel:
                status_map = {
                    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                    GoalStatus.STATUS_CANCELED: "CANCELED",
                    GoalStatus.STATUS_ABORTED: "ABORTED"
                }
                status_str = status_map.get(status, f"STATUS_{status}")
                sess_id = rec.session_id or self._current_session_id
                self.publish_nav_status(
                    status=status_str,
                    nav_event="GOAL_COMPLETED",
                    is_terminal=True,
                    session_id=sess_id,
                    mission_id=mission_id,
                    goal_attempt_id=attempt_id,
                    nav2_uuid=rec.nav2_uuid,
                    destination_id=rec.target_id or self._current_target_key,
                    request_id=self._current_abort_request_id if status_str == "CANCELED" else None,
                    message=f"Goal completed with status {status_str}"
                )
                if sess_id == self._current_session_id:
                    self._last_cleared_session_id = self._current_session_id
                    self._last_cleared_abort_request_id = self._current_abort_request_id
                    self._current_session_id = None
                    self._current_abort_request_id = None
                    self._escort_user_paused = False
                    self._pause_confirmed = False
        else:
            self.get_logger().warn(
                f'[{attempt_id}] Chưa xác minh được terminal result (status={status}). Giữ attempt trong unresolved_attempts.'
            )
            self._mark_attempt_unconfirmed(attempt_id, status)

        self._active_goal_handle = None

        if not is_terminal_confirmed:
            if self.enable_escort and self.state == MissionState.PAUSED and not self._pause_confirmed:
                self._unconfirmed_terminal = True
                self._escort_user_paused = True
                self._pause_confirmed = False
                self._publish_escort_pause_pending(attempt_id=attempt_id, message=f"Goal result unconfirmed (status={status}); motion remains blocked.")
                speech = 'Chưa xác nhận được mục tiêu cũ đã kết thúc. Robot giữ trạng thái tạm dừng chặn an toàn.'
                self.say(speech)
                self.publish_feedback('FAILED', 'CANCEL_UNCONFIRMED_TERMINAL', speech)
                self.publish_state()
                return
            speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
            self.say(speech)
            self.publish_feedback('FAILED', 'CANCEL_UNCONFIRMED_TERMINAL', speech)
            self.state = MissionState.IDLE
            self._pause_confirmed = False
            self._pending_replace_target = None
            self._pending_replace_category = None
            self.publish_state()
            return

        # Phân biệt rõ trong CANCELING (gồm hủy chuyến và hủy goal cũ để đổi đích)
        if self.state == MissionState.CANCELING:
            if status == GoalStatus.STATUS_CANCELED:
                if (self._pending_replace_target or self._pending_replace_category) and not self._current_abort_request_id:
                    self._execute_pending_replace()
                    return
                self._pending_replace_target = None
                self._pending_replace_category = None
                self._transition_to_cancelled()
                return
            self._pending_replace_target = None
            self._pending_replace_category = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._pause_confirmed = False
                self._escort_user_paused = False
                speech = f'Chúng ta đã tới {rec.target_name or self._current_target_name} trước khi lệnh hủy có hiệu lực. Chúc bạn chuyến đi vui vẻ!'
                self.say(speech)
                self.publish_feedback('SUCCEEDED', 'ARRIVED_BEFORE_CANCEL', speech)
                self._clear_target_and_visuals(clear_debug=True)
                self.state = MissionState.IDLE
                self.publish_state()
                return
            elif status == GoalStatus.STATUS_ABORTED:
                self._pause_confirmed = False
                self._escort_user_paused = False
                speech = 'Tôi gặp trở ngại trên đường đi và không thể tiếp tục.'
                self.say(speech)
                self.publish_feedback('FAILED', 'ABORTED', speech)
                self._clear_target_and_visuals(clear_debug=True)
                self.state = MissionState.IDLE
                self.publish_state()
                return
            else:
                speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
                self.say(speech)
                self.publish_feedback('FAILED', 'CANCEL_UNCONFIRMED_TERMINAL', speech)
                self.state = MissionState.IDLE
                self.publish_state()
                return

        # 1. TH Hủy thành công (STATUS_CANCELED) khi không ở CANCELING
        if status == GoalStatus.STATUS_CANCELED:
            if self._pending_replace_target or self._pending_replace_category:
                self._execute_pending_replace()
                return
            elif self.state == MissionState.PAUSED and not self._pause_confirmed:
                self._transition_to_paused()
                return

        # 2. TH Đã tới đích thành công trước khi kịp hủy hoặc khi đang chạy
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._pause_confirmed = False
            self._escort_user_paused = False
            self._resuming_from_pause = False
            speech = f'Chúng ta đã tới {rec.target_name or self._current_target_name}. Chúc bạn chuyến đi vui vẻ!'
            self.say(speech)
            self.publish_feedback('SUCCEEDED', 'OK', speech)
            self._record_terminal_mission(
                'SUCCEEDED', 'OK',
                mission_id=mission_id, attempt_id=attempt_id, nav2_uuid=rec.nav2_uuid,
                session_id=rec.session_id or self._current_session_id,
                destination_id=rec.target_id or self._current_target_key,
                destination_name=rec.target_name or self._current_target_name,
            )
            self._clear_target_and_visuals(clear_debug=True)
            self.state = MissionState.IDLE
            self._current_client_request_id = None
            self._pending_replace_target = None
            self._pending_replace_category = None
            self.publish_state()
            return

        # 3. TH Gặp chướng ngại hoặc abort
        if status == GoalStatus.STATUS_ABORTED:
            self._pause_confirmed = False
            self._escort_user_paused = False
            self._resuming_from_pause = False
            speech = 'Tôi gặp trở ngại trên đường đi và không thể tiếp tục.'
            self.say(speech)
            self.publish_feedback('FAILED', 'ABORTED', speech)
            self._record_terminal_mission(
                'ABORTED', 'ABORTED',
                mission_id=mission_id, attempt_id=attempt_id, nav2_uuid=rec.nav2_uuid,
                session_id=rec.session_id or self._current_session_id,
                destination_id=rec.target_id or self._current_target_key,
                destination_name=rec.target_name or self._current_target_name,
            )
            self._clear_target_and_visuals(clear_debug=True)
            self.state = MissionState.IDLE
            self._current_client_request_id = None
            self._pending_replace_target = None
            self._pending_replace_category = None
            self.publish_state()
            return

        # Các lỗi khác hoặc UNKNOWN
        speech = 'Chưa xác nhận được trạng thái kết thúc của goal điều hướng.'
        self.say(speech)
        self.publish_feedback('FAILED', f'UNCONFIRMED_STATUS_{status}', speech)
        self.state = MissionState.IDLE
        self._pause_confirmed = False
        self._pending_replace_target = None
        self._pending_replace_category = None
        self.publish_state()

    # ------------------------------------------------------------------
    # Tạm dừng (PAUSE) và Đi tiếp (RESUME)
    # ------------------------------------------------------------------
    def handle_pause_request(self, req_id: str, client_req_id: str = None):
        if self.state == MissionState.NAVIGATING:
            self.state = MissionState.PAUSED
            self._pause_confirmed = False
            self._pending_pause_req_id = req_id
            self._pending_pause_client_req_id = client_req_id
            self._resuming_from_pause = False
            if self.enable_escort:
                # Kích hoạt chặn vận tốc TỨC THỜI qua TrackingManager -> VelocityGuard (PAUSED, pause_confirmed=False)
                self._escort_user_paused = True
                self._publish_escort_pause_pending(attempt_id=self._current_goal_attempt_id)
            self.publish_state()
            if self._active_goal_handle:
                self.get_logger().info('Đã chuyển sang PAUSED (pause_confirmed=False), đang gửi yêu cầu hủy goal Nav2...')
                attempt_id = self._current_goal_attempt_id
                self._start_cancel_timer(attempt_id, purpose='pause')
                fut = self._active_goal_handle.cancel_goal_async()
                fut.add_done_callback(lambda f: self._on_pause_cancel_response(f, attempt_id))
            elif self.has_unresolved_goals() or self._pending_goal_future is not None or self._unconfirmed_terminal:
                # Fail-closed: KHÔNG đặt pause_confirmed=True chỉ vì _active_goal_handle is None khi vẫn còn goal chưa kết thúc
                self._mark_pending_goals_for_cancel()
                self.get_logger().warn(
                    'Đã chuyển sang PAUSED (pause_confirmed=False): chưa có active_goal_handle nhưng vẫn còn goal đang chờ/chưa terminal; '
                    'theo dõi để hủy và chờ kết quả terminal trước khi xác nhận tạm dừng.'
                )
            else:
                self._transition_to_paused(req_id=req_id, client_req_id=client_req_id)

        elif self.state == MissionState.STARTING:
            self.state = MissionState.PAUSED
            self._pause_confirmed = False
            self._pending_pause_req_id = req_id
            self._pending_pause_client_req_id = client_req_id
            self._resuming_from_pause = False
            if self.enable_escort:
                self._escort_user_paused = True
                self._publish_escort_pause_pending(attempt_id=self._current_goal_attempt_id)
            self.publish_state()
            self._mark_pending_goals_for_cancel()
            if self._active_goal_handle:
                attempt_id = self._current_goal_attempt_id
                self._start_cancel_timer(attempt_id, purpose='pause')
                fut = self._active_goal_handle.cancel_goal_async()
                fut.add_done_callback(lambda f: self._on_pause_cancel_response(f, attempt_id))
            self.get_logger().info('Đã nhận lệnh tạm dừng khi đang STARTING -> PAUSED (pause_confirmed=False). Sẽ hủy ngay khi goal được chấp nhận.')

        elif self.state == MissionState.ANNOUNCING:
            self._resuming_from_pause = False
            self._cancel_tts_timeout_timer()
            self.cancel_tts(speech_id=self._pending_speech_id, mission_id=self._current_mission_id)
            self._pending_speech_id = None
            self._transition_to_paused(req_id=req_id, client_req_id=client_req_id)

        elif self.state == MissionState.RESOLVING:
            self._resuming_from_pause = False
            self._resolving_active = False
            self._current_cand_attempt_id = None
            self._current_resolution_id = None
            self._cancel_planner_candidate_timer()
            self._paused_resolution = {
                'category': self._planner_eval.get('category'),
                'req_id': self._planner_eval.get('req_id')
            } if self._planner_eval else None
            self._current_target_key = None
            self._current_target_name = None
            self._current_target_pose = None
            self._confirmed_path = None
            self._clear_destination_visuals(clear_debug=True)
            self._transition_to_paused(is_resolving_pause=True, req_id=req_id, client_req_id=client_req_id)

        elif self.state == MissionState.PAUSED:
            if not self._pause_confirmed:
                speech = 'Robot đã tạm dừng nhưng đang chờ mục tiêu cũ dừng hẳn, vui lòng chờ.'
                self.say(speech)
                self._publish_feedback_with_req('REJECTED', 'PAUSE_PENDING_STOP', speech, request_id=req_id, client_request_id=client_req_id)
            else:
                speech = 'Robot đã đang ở trạng thái tạm dừng.'
                self.say(speech)
                self._publish_feedback_with_req('PAUSED', 'ALREADY_PAUSED', speech, request_id=req_id, client_request_id=client_req_id)

        else:
            speech = 'Hiện không có chuyến đi nào để tạm dừng.'
            self.say(speech)
            self._publish_feedback_with_req('REJECTED', 'NO_ACTIVE_MISSION', speech, request_id=req_id, client_request_id=client_req_id)

    def _on_pause_cancel_response(self, future, attempt_id: str):
        self._stop_cancel_timer()
        if attempt_id != self._current_goal_attempt_id:
            return
        try:
            cancel_res = future.result()
            return_code = getattr(cancel_res, 'return_code', 0)
            goals_canceling = getattr(cancel_res, 'goals_canceling', [])
        except Exception as e:
            self.get_logger().error(f"[{attempt_id}] Lỗi phản hồi cancel: {e}")
            return_code = 1
            goals_canceling = []

        is_accepted = (return_code == 0 and len(goals_canceling) > 0)
        if not is_accepted:
            self.get_logger().warn(f"[{attempt_id}] Server từ chối hủy goal để tạm dừng (code={return_code}, canceling={len(goals_canceling)}).")
            if self.state == MissionState.PAUSED and not self._pause_confirmed:
                if self.enable_escort and not (self._pending_replace_target or self._pending_replace_category):
                    # Fail-closed trong chế độ Escort: giữ PAUSED (pause_confirmed=False) và giữ Velocity Guard chặn vận tốc!
                    self._unconfirmed_terminal = True
                    self._escort_user_paused = True
                    self._pause_confirmed = False
                    self._publish_escort_pause_pending(attempt_id=attempt_id, message=f"Nav2 rejected cancel (code={return_code}); motion remains blocked.")
                    speech = 'Hệ thống điều hướng từ chối hủy goal. Robot giữ trạng thái tạm dừng chặn an toàn.'
                    self.say(speech)
                    self.publish_feedback('PAUSE_CANCEL_REJECTED', f'RETURN_CODE_{return_code}', speech)
                    self.publish_state()
                    return
                self.state = MissionState.NAVIGATING
                self._pause_confirmed = False
                speech = 'Không thể tạm dừng lúc này do hệ thống điều hướng từ chối yêu cầu.'
                self.say(speech)
                self.publish_feedback('PAUSE_REJECTED', f'RETURN_CODE_{return_code}', speech)
                self.publish_state()
            elif self.state == MissionState.CANCELING:
                if self.enable_escort and self._escort_user_paused:
                    self._unconfirmed_terminal = True
                    self._publish_escort_pause_pending(attempt_id=attempt_id, message=f"Nav2 rejected cancel during upgraded cancel (code={return_code}); motion remains blocked.")
                    speech = 'Hệ thống điều hướng từ chối hủy goal. Robot giữ trạng thái chặn an toàn.'
                    self.say(speech)
                    self.publish_feedback('CANCEL_REJECTED', f'RETURN_CODE_{return_code}', speech)
                    self.publish_state()
                    return
                self._pending_replace_target = None
                self._pending_replace_category = None
                self._pending_replace_req_id = None
                self.state = MissionState.NAVIGATING
                speech = 'Không thể hủy chuyến đi lúc này do hệ thống điều hướng từ chối yêu cầu.'
                self.say(speech)
                self.publish_feedback('CANCEL_REJECTED', f'RETURN_CODE_{return_code}', speech)
                self.publish_state()
            return

        # Server chấp nhận cancel -> Khởi động terminal timer và chờ on_goal_result
        self._stop_cancel_timer(attempt_id)
        purpose = 'cancel' if self.state == MissionState.CANCELING else 'pause'
        self._start_cancel_terminal_timer(attempt_id, purpose=purpose)
        self.get_logger().info(f"[{attempt_id}] Server chấp nhận yêu cầu dừng ({purpose}). Đang chờ mục tiêu cũ kết thúc hẳn...")

    def _transition_to_paused(self, is_resolving_pause: bool = False, req_id: str = None, client_req_id: str = None):
        # Bất biến an toàn: TUYỆT ĐỐI không đặt pause_confirmed=True khi vẫn còn goal đang chờ response,
        # còn active goal handle, còn attempt chưa xác nhận terminal hoặc đang bị unconfirmed_terminal.
        if self._has_inflight_or_unresolved_goals():
            self.get_logger().warn(
                'Chặn xác nhận pause_confirmed=True vì vẫn còn goal đang chờ phản hồi hoặc chưa xác nhận terminal.'
            )
            self._mark_pending_goals_for_cancel()
            self.state = MissionState.PAUSED
            self._pause_confirmed = False
            if self.enable_escort:
                self._escort_user_paused = True
                self._publish_escort_pause_pending(
                    attempt_id=self._current_goal_attempt_id,
                    message='Pause confirmation blocked: pending or unresolved Nav2 goal still exists.',
                )
            self.publish_state()
            return

        req_id = req_id or self._pending_pause_req_id
        client_req_id = client_req_id or self._pending_pause_client_req_id
        self._pending_pause_req_id = None
        self._pending_pause_client_req_id = None
        self.state = MissionState.PAUSED
        self._pause_confirmed = True
        self._active_goal_handle = None
        self._final_xy_reached = False
        self._final_xy_attempt_id = None
        self._escort_user_paused = bool(self.enable_escort)
        if self.enable_escort and self._current_session_id:
            self.publish_nav_status(
                status="PAUSED",
                nav_event="ESCORT_PAUSED",
                is_terminal=False,
                session_id=self._current_session_id,
                mission_id=self._current_mission_id,
                goal_attempt_id=self._current_goal_attempt_id,
                nav2_uuid=None,
                destination_id=self._current_target_key,
                pause_confirmed=True,
                message="Escort mission pause confirmed; old Nav2 goal terminated.",
            )
        if is_resolving_pause:
            speech = 'Tôi đã tạm dừng việc tìm đường. Bạn bảo đi tiếp khi sẵn sàng nhé.'
        else:
            speech = 'Tôi đã tạm dừng. Bạn bảo đi tiếp khi sẵn sàng nhé.'
        self.say(speech)
        self._publish_feedback_with_req('PAUSED', 'OK', speech, request_id=req_id, client_request_id=client_req_id)
        self.publish_state()

    def handle_resume_request(self, req_id: str, client_req_id: str = None):
        # 1. Resume CHỈ được phép khi không bị unconfirmed terminal
        if self._unconfirmed_terminal:
            speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
            self.say(speech)
            self._publish_feedback_with_req('REJECTED', 'UNCONFIRMED_TERMINAL_PENDING', speech, request_id=req_id, client_request_id=client_req_id)
            return

        # 2. Phải ở trạng thái PAUSED
        if self.state != MissionState.PAUSED:
            speech = 'Robot hiện không trong trạng thái tạm dừng hoàn tất.'
            self.say(speech)
            self._publish_feedback_with_req('REJECTED', 'NOT_PAUSED', speech, request_id=req_id, client_request_id=client_req_id)
            return

        # 2b. Đã ở PAUSED nhưng mục tiêu Nav2 cũ chưa xác nhận kết thúc -> chưa cho phép tiếp tục
        if self._pause_confirmed is not True or self._active_goal_handle is not None or self._pending_goal_future is not None:
            speech = 'Robot đã tạm dừng nhưng mục tiêu cũ chưa kết thúc, chưa thể tiếp tục.'
            self.say(speech)
            self._publish_feedback_with_req('REJECTED', 'PAUSE_NOT_CONFIRMED', speech, request_id=req_id, client_request_id=client_req_id)
            return

        # 3. Không còn unresolved attempts nào khác
        if self.has_unresolved_goals():
            speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
            self.say(speech)
            self._publish_feedback_with_req('REJECTED', 'UNRESOLVED_GOALS_PENDING', speech, request_id=req_id, client_request_id=client_req_id)
            return

        # 4. Kiểm tra đầy đủ điều kiện an toàn Escort trước khi tiếp tục
        if self.enable_escort:
            allowed, reason, speech = self.check_escort_resume_gating()
            if not allowed:
                self.get_logger().warn(f'Từ chối RESUME trong chế độ Escort: {reason}')
                if speech:
                    self.say(speech)
                self._publish_feedback_with_req(
                    'REJECTED',
                    f'ESCORT_RESUME_{reason}',
                    speech,
                    request_id=req_id,
                    client_request_id=client_req_id,
                )
                self.publish_state()
                return

        # TH1: Tạm dừng khi đang chọn đường bằng planner (RESOLVING)
        if self._paused_resolution:
            res_data = self._paused_resolution
            self._paused_resolution = None
            if self.enable_escort:
                self._resuming_from_pause = True
                self._pending_resume_req_id = req_id
                self._pending_resume_client_req_id = client_req_id
                self.resolve_category_and_start(res_data['category'], res_data['req_id'], is_resume=True)
            else:
                self._escort_user_paused = False
                cat_name = self.categories.get(res_data['category'], {}).get('name', res_data['category'])
                speech = f'Chúng ta tiếp tục tìm đường tới {cat_name}.'
                self.say(speech)
                self._publish_feedback_with_req('RESUMED', 'OK', speech, request_id=req_id, client_request_id=client_req_id)
                self.resolve_category_and_start(res_data['category'], res_data['req_id'])
            return

        # TH2: Tạm dừng khi đang trên đường tới đích cụ thể
        if not self._current_target_pose:
            speech = 'Không tìm thấy điểm đến để tiếp tục.'
            self.say(speech)
            self._publish_feedback_with_req('REJECTED', 'NO_TARGET_TO_RESUME', speech, request_id=req_id, client_request_id=client_req_id)
            self.state = MissionState.IDLE
            self._escort_user_paused = False
            self._resuming_from_pause = False
            self.publish_state()
            return

        if self.enable_escort:
            # Không thông báo tiếp tục thành công trước khi send_nav_goal re-check và Nav2 chấp nhận goal!
            self._resuming_from_pause = True
            self._pending_resume_req_id = req_id
            self._pending_resume_client_req_id = client_req_id
            self.state = MissionState.STARTING
            self.publish_state()
            self.send_nav_goal(is_resume=True)
        else:
            self._escort_user_paused = False
            speech = 'Chúng ta tiếp tục di chuyển.'
            self.say(speech)
            self._publish_feedback_with_req('RESUMED', 'OK', speech, request_id=req_id, client_request_id=client_req_id)
            self.state = MissionState.STARTING
            self.publish_state()
            self.send_nav_goal(is_resume=True)

    # ------------------------------------------------------------------
    # Hủy nhiệm vụ (CANCEL)
    # ------------------------------------------------------------------
    def handle_cancel_request(self, req_id: str, client_req_id: str = None):
        cancelled_pending_target = self._pending_replace_target
        cancelled_pending_cat = self._pending_replace_category
        if cancelled_pending_target or cancelled_pending_cat:
            p_name = cancelled_pending_target or cancelled_pending_cat
            self.get_logger().info(f'Hủy pending replace ({p_name}) khi xử lý lệnh hủy.')
            self.publish_feedback(
                'PENDING_REPLACE_CANCELLED', 'OK',
                f'Đã hủy yêu cầu đổi đích đang chờ ({p_name})'
            )

        self._pending_replace_target = None
        self._pending_replace_category = None
        self._pending_replace_req_id = None
        self._paused_resolution = None

        if self.state == MissionState.NAVIGATING:
            self.state = MissionState.CANCELING
            self.publish_state()
            if self._active_goal_handle:
                attempt_id = self._current_goal_attempt_id
                self._start_cancel_timer(attempt_id, purpose='cancel')
                fut = self._active_goal_handle.cancel_goal_async()
                fut.add_done_callback(lambda f: self._on_cancel_action_response(f, attempt_id))
            else:
                self._transition_to_cancelled()

        elif self.state == MissionState.PAUSED and not self._pause_confirmed:
            # Đang tạm dừng chờ mục tiêu cũ kết thúc -> nâng cấp sang CANCELING
            self.state = MissionState.CANCELING
            self._pause_confirmed = False
            self.publish_state()
            self.get_logger().info('Đã nhận lệnh hủy trong lúc PAUSED (pause_confirmed=False). Chuyển sang CANCELING và chờ kết thúc.')
            if self._active_goal_handle and self._cancel_response_timer is None and self._cancel_terminal_timer is None:
                attempt_id = self._current_goal_attempt_id
                self._start_cancel_timer(attempt_id, purpose='cancel')
                fut = self._active_goal_handle.cancel_goal_async()
                fut.add_done_callback(lambda f: self._on_cancel_action_response(f, attempt_id))

        elif self.state == MissionState.STARTING:
            self.state = MissionState.CANCELING
            self.publish_state()
            if self._current_goal_attempt_id:
                self._cancelled_attempts.add(self._current_goal_attempt_id)
                rec = self._attempts.get(self._current_goal_attempt_id)
                if rec:
                    rec.cancel_on_accept = True
            self.get_logger().info('Đã nhận lệnh hủy khi đang STARTING. Sẽ hủy ngay khi goal được chấp nhận.')

        elif self.state in (MissionState.ANNOUNCING, MissionState.RESOLVING, MissionState.PAUSED):
            if not cancelled_pending_target and self.state == MissionState.ANNOUNCING and self._current_target_key:
                self.publish_feedback(
                    'PENDING_REPLACE_CANCELLED', 'OK',
                    f'Đã hủy yêu cầu đổi đích đang chờ ({self._current_target_key})'
                )
            self._cancel_tts_timeout_timer()
            self.cancel_tts(speech_id=self._pending_speech_id, mission_id=self._current_mission_id)
            self._pending_speech_id = None
            self._resolving_active = False
            self._current_cand_attempt_id = None
            self._current_resolution_id = None
            self._cancel_planner_candidate_timer()
            self._paused_resolution = None
            for att_id, rec in self._attempts.items():
                if not rec.is_terminal_confirmed:
                    if rec.goal_handle:
                        try:
                            cfut = rec.goal_handle.cancel_goal_async()
                            cfut.add_done_callback(lambda f, a=att_id, gh=rec.goal_handle: self._on_delayed_cancel_confirmed(f, a, gh))
                            rec.goal_handle.get_result_async().add_done_callback(
                                lambda rf, a=att_id, m=rec.mission_id: self._on_delayed_cancel_terminal_result(rf, a, m)
                            )
                        except Exception:
                            pass
                    else:
                        rec.cancel_on_accept = True
                        self._cancelled_attempts.add(att_id)
            self._transition_to_cancelled()

        elif self.state == MissionState.CANCELING:
            self.say('Yêu cầu hủy đang được thực hiện.')

        else:
            if self.has_unresolved_goals() or self._unconfirmed_terminal:
                self.get_logger().warn('Nhận lệnh hủy ở IDLE khi còn attempt chưa xác minh. Thử hủy lại các goal cũ nếu còn khả năng.')
                for att_id, rec in self._attempts.items():
                    if not rec.is_terminal_confirmed:
                        if rec.goal_handle is not None:
                            try:
                                cfut = rec.goal_handle.cancel_goal_async()
                                cfut.add_done_callback(lambda f, a=att_id, gh=rec.goal_handle: self._on_delayed_cancel_confirmed(f, a, gh))
                                rec.goal_handle.get_result_async().add_done_callback(
                                    lambda rf, a=att_id, m=rec.mission_id: self._on_delayed_cancel_terminal_result(rf, a, m)
                                )
                            except Exception as e:
                                self.get_logger().error(f'Lỗi khi gửi lại cancel cho attempt {att_id}: {e}')
                        else:
                            rec.cancel_on_accept = True
                            self._cancelled_attempts.add(att_id)

                speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
                self.say(speech)
                self.publish_feedback('REJECTED', 'UNCONFIRMED_TERMINAL_PENDING', speech)
                self.publish_state()
            else:
                speech = 'Hiện không có chuyến đi nào đang hoạt động.'
                self.say(speech)
                self._publish_feedback_with_req('REJECTED', 'NO_ACTIVE_MISSION', speech, request_id=req_id, client_request_id=client_req_id)

    def _on_cancel_action_response(self, future, attempt_id: str):
        self._stop_cancel_timer()
        if attempt_id != self._current_goal_attempt_id:
            return
        try:
            cancel_res = future.result()
            return_code = getattr(cancel_res, 'return_code', 0)
            goals_canceling = getattr(cancel_res, 'goals_canceling', [])
        except Exception as e:
            self.get_logger().error(f"[{attempt_id}] Lỗi phản hồi cancel: {e}")
            return_code = 1
            goals_canceling = []

        is_accepted = (return_code == 0 and len(goals_canceling) > 0)
        if not is_accepted:
            # Server từ chối hủy! Robot vẫn đang di chuyển!
            self.get_logger().warn(f"[{attempt_id}] Server từ chối hủy goal (code={return_code}, canceling={len(goals_canceling)}). Robot tiếp tục di chuyển.")
            if self.state == MissionState.CANCELING:
                self._pending_replace_target = None
                self._pending_replace_category = None
                self._pending_replace_req_id = None
                self.state = MissionState.NAVIGATING
                speech = 'Không thể hủy chuyến đi lúc này do hệ thống điều hướng từ chối yêu cầu.'
                self.say(speech)
                self.publish_feedback('CANCEL_REJECTED', f'RETURN_CODE_{return_code}', speech)
                self.publish_state()
            return

        # Server chấp nhận cancel -> Khởi động terminal timer và chờ on_goal_result
        self._stop_cancel_timer(attempt_id)
        purpose = 'replace' if (self._pending_replace_target or self._pending_replace_category) else 'cancel'
        self._start_cancel_terminal_timer(attempt_id, purpose=purpose)
        self.get_logger().info(f"[{attempt_id}] Server chấp nhận yêu cầu hủy ({purpose}). Đang chờ goal kết thúc terminal...")

    def _transition_to_cancelled(self):
        speech = 'Tôi đã hủy chuyến đi hiện tại.'
        if not self._current_abort_request_id:
            self.say(speech)
        self.publish_feedback('CANCELED', 'OK', speech)

        if self.enable_escort and self._current_session_id and not self.has_unresolved_goals():
            rec = self._attempts.get(self._current_goal_attempt_id)
            nav2_uuid = rec.nav2_uuid if rec else None
            self.publish_nav_status(
                status="CANCELED",
                nav_event="GOAL_COMPLETED",
                is_terminal=True,
                session_id=self._current_session_id,
                mission_id=self._current_mission_id,
                goal_attempt_id=self._current_goal_attempt_id,
                nav2_uuid=nav2_uuid,
                destination_id=self._current_target_key,
                request_id=self._current_abort_request_id,
                message="Nhiệm vụ đã kết thúc hủy hoàn tất."
            )
            self._current_session_id = None
            self._current_abort_request_id = None

        rec = self._attempts.get(self._current_goal_attempt_id)
        nav2_uuid_term = rec.nav2_uuid if rec else None
        term_abort_id = self._current_abort_request_id or getattr(self, '_last_cleared_abort_request_id', None)
        term_sess_id = self._current_session_id or getattr(self, '_last_cleared_session_id', None)
        self._last_cleared_abort_request_id = None
        self._last_cleared_session_id = None
        self._record_terminal_mission(
            'CANCELED',
            'ESCORT_SAFETY_ABORT' if term_abort_id else 'USER_CANCELED',
            mission_id=self._current_mission_id,
            attempt_id=self._current_goal_attempt_id,
            nav2_uuid=nav2_uuid_term,
            session_id=term_sess_id,
            destination_id=self._current_target_key,
            destination_name=self._current_target_name,
            abort_request_id=term_abort_id,
        )

        # Dọn dẹp trạng thái về IDLE & xóa đánh dấu RViz
        self._clear_target_and_visuals(clear_debug=True)
        self.state = MissionState.IDLE
        self._escort_user_paused = False
        self._pause_confirmed = False
        self._resuming_from_pause = False
        self._pending_pause_req_id = None
        self._pending_pause_client_req_id = None
        self._pending_resume_req_id = None
        self._pending_resume_client_req_id = None
        self._current_mission_id = None
        self._current_client_request_id = None
        self._current_goal_attempt_id = None
        self._active_goal_handle = None
        self._pending_replace_target = None
        self._pending_replace_category = None
        self._paused_resolution = None
        self.publish_state()

    # ------------------------------------------------------------------
    # Đổi đích (REPLACE)
    # ------------------------------------------------------------------
    def handle_replace_target(self, data: dict):
        new_target_id = data.get('target_id')
        new_cat = data.get('category')
        req_id = data.get('request_id')

        # 1. Xác minh điểm đến mới trước (phản hồi rõ khi không hợp lệ, bảo toàn nhiệm vụ hiện tại)
        valid_key = self.validate_target(new_target_id)
        valid_cat = None
        cat_reject_reason = None
        cat_reject_msg = None
        if not valid_key and new_cat:
            cat_ok, cat_reason, cat_msg = self.validate_category(
                new_cat,
                requested_policy=data.get('selection_policy'),
            )
            if not cat_ok:
                cat_reject_reason = cat_reason
                cat_reject_msg = cat_msg
            elif self.get_valid_candidates(new_cat):
                valid_cat = new_cat
            else:
                cat_reject_reason = 'NO_CANDIDATES'
                cat_reject_msg = 'Không tìm thấy địa điểm nào phù hợp trong danh mục.'

        if not valid_key and not valid_cat:
            reason = cat_reject_reason or 'INVALID_NEW_TARGET'
            speech = cat_reject_msg or 'Điểm đến mới không hợp lệ. Tôi tiếp tục lộ trình hiện tại.'
            self.say(speech)
            self.publish_feedback('REJECTED', reason, speech)
            return

        if getattr(self, '_unconfirmed_terminal', False):
            self.say('Hệ thống điều hướng chưa xác nhận trạng thái dừng của chuyến đi trước. Vui lòng chờ trong giây lát.')
            self.publish_feedback('REJECTED', 'UNCONFIRMED_TERMINAL_PENDING')
            return

        # 2. Nếu đang ở IDLE:
        if self.state == MissionState.IDLE:
            if len(self._unresolved_attempts) > 0:
                self.say('Hệ thống điều hướng đang xử lý chuyến đi trước, vui lòng chờ.')
                self.publish_feedback('REJECTED', 'UNRESOLVED_GOALS_PENDING')
                return
            if valid_key:
                self.start_specific_mission(valid_key, req_id)
            else:
                self.resolve_category_and_start(valid_cat, req_id)
            return

        # 3. Nếu đang PAUSED: Cập nhật đích mới và GIỮ NGUYÊN trạng thái PAUSED
        if self.state == MissionState.PAUSED:
            if self.enable_escort:
                if (
                    not self._current_session_id
                    or not self._latest_session_state
                    or not bool(self._latest_session_state.get('locked', False))
                    or self._latest_session_state.get('session_id') != self._current_session_id
                ):
                    speech = 'Phiên hành khách không còn hiệu lực, không thể đổi điểm đến.'
                    self.say(speech)
                    self.publish_feedback('REJECTED', 'ESCORT_SESSION_INVALID', speech)
                    return
            if valid_key:
                new_place = self.places[valid_key]
                new_name = new_place.get('name', valid_key)
                self._current_target_key = valid_key
                self._current_target_name = new_name
                self._current_target_pose = self.create_pose_stamped(new_place)
                self._paused_resolution = None
                self._clear_destination_visuals(clear_debug=True)
                self._publish_confirmed_destination_visuals()
                speech = f'Đã đổi đích sang {new_name}. Bạn bảo đi tiếp khi sẵn sàng nhé.'
            else:
                cat_name = self.categories[valid_cat].get('name', valid_cat)
                self._paused_resolution = {'category': valid_cat, 'req_id': req_id}
                self._clear_target_and_visuals(clear_debug=True)
                self._current_target_name = cat_name
                speech = f'Đã đổi đích sang {cat_name}. Bạn bảo đi tiếp khi sẵn sàng để tôi tìm đường nhé.'

            self.say(speech)
            self.publish_feedback('TARGET_REPLACED', 'OK', speech)
            self.publish_state()
            return

        # 3. Nếu đang ANNOUNCING hoặc RESOLVING: Hủy tiến trình cũ và đổi ngay
        if self.state in (MissionState.ANNOUNCING, MissionState.RESOLVING):
            self._cancel_tts_timeout_timer()
            self.cancel_tts(speech_id=self._pending_speech_id, mission_id=self._current_mission_id)
            self._pending_speech_id = None
            self._resolving_active = False
            self._current_cand_attempt_id = None
            self._current_resolution_id = None
            self._cancel_planner_candidate_timer()
            if valid_cat:
                self.resolve_category_and_start(valid_cat, req_id)
            else:
                self.start_specific_mission(valid_key, req_id)
            return

        # 4. Nếu đang NAVIGATING, STARTING hoặc CANCELING: Hủy goal cũ (KHÔNG phải tạm dừng chủ động), chờ hoàn tất rồi mới gửi goal mới
        self._pending_replace_target = valid_key
        self._pending_replace_category = valid_cat
        self._pending_replace_req_id = req_id

        if self.state == MissionState.STARTING:
            if self._current_goal_attempt_id:
                self._cancelled_attempts.add(self._current_goal_attempt_id)
                rec = self._attempts.get(self._current_goal_attempt_id)
                if rec:
                    rec.cancel_on_accept = True
            self._resuming_from_pause = False
            self.state = MissionState.CANCELING
            self.publish_state()
        elif self.state == MissionState.NAVIGATING:
            self.state = MissionState.CANCELING
            self.publish_feedback('REPLACE_PENDING', 'OK', f'Chờ dừng trước khi đổi sang {valid_key or valid_cat}')
            self.publish_state()
            if self._active_goal_handle:
                attempt_id = self._current_goal_attempt_id
                self._start_cancel_timer(attempt_id, purpose='replace')
                fut = self._active_goal_handle.cancel_goal_async()
                fut.add_done_callback(lambda f: self._on_cancel_action_response(f, attempt_id))
            else:
                self._execute_pending_replace()
        elif self.state == MissionState.CANCELING:
            self.get_logger().info('Đã ghi nhận pending replace trong lúc CANCELING. Sẽ thực hiện sau khi goal dừng.')

    def _execute_pending_replace(self):
        if self.enable_escort:
            allowed, reason, speech = self.check_escort_gating()
            if not allowed:
                self.get_logger().warn(f'Từ chối pending replace do escort gating: {reason}')
                if speech:
                    self.say(speech)
                self.publish_feedback('REJECTED', f'ESCORT_{reason}', speech)
                self.state = MissionState.IDLE
                self._pending_replace_target = None
                self._pending_replace_category = None
                self.publish_state()
                return

        target_key = self._pending_replace_target
        category = self._pending_replace_category
        req_id = self._pending_replace_req_id
        self._pending_replace_target = None
        self._pending_replace_category = None
        self._pending_replace_req_id = None

        if self.has_unresolved_goals() or self._unconfirmed_terminal:
            self.get_logger().warn('Không thể thực thi replace: còn attempt chưa xác minh.')
            speech = 'Chưa xác nhận được chuyến đi cũ đã kết thúc.'
            self.say(speech)
            self.publish_feedback('REJECTED', 'UNRESOLVED_GOALS_PENDING', speech)
            return

        if category:
            cat_name = self.categories.get(category, {}).get('name', category)
            speech = f'Đã đổi lộ trình, tôi sẽ tìm đường tới {cat_name} phù hợp nhất.'
            self.say(speech)
            self.resolve_category_and_start(category, req_id)
        elif target_key:
            place = self.places[target_key]
            name = place.get('name', target_key)
            speech = f'Đã đổi lộ trình, tôi sẽ dẫn bạn đến {name}.'
            self.say(speech)
            self.start_specific_mission(target_key, req_id)

    # ------------------------------------------------------------------
    # Hỏi trạng thái (STATUS)
    # ------------------------------------------------------------------
    def handle_status_request(self, req_id: str):
        now = time.time()
        is_fresh = (self._last_feedback_time is not None and (now - self._last_feedback_time) <= self.feedback_freshness_sec)

        if self.state == MissionState.NAVIGATING:
            if is_fresh and self._distance_remaining is not None and self._distance_remaining > 0:
                dist_str = f'{int(round(self._distance_remaining))} mét'
                speech = f'Tôi đang dẫn bạn đến {self._current_target_name}, còn khoảng {dist_str}.'
            else:
                speech = f'Tôi đang dẫn bạn đến {self._current_target_name}.'
        elif self.state == MissionState.PAUSED:
            if not self._pause_confirmed:
                speech = 'Tôi đang tạm dừng và chờ mục tiêu cũ dừng hẳn.'
            elif self._paused_resolution:
                cat_key = self._paused_resolution.get('category', '')
                cat_name = self.categories.get(cat_key, {}).get('name', cat_key or 'điểm đến')
                speech = f'Tôi đang tạm dừng khi tìm đường tới {cat_name}.'
            else:
                speech = f'Tôi đang tạm dừng trên đường tới {self._current_target_name}.'
        elif self.state == MissionState.RESOLVING:
            cat_key = self._planner_eval.get('category', '') if self._planner_eval else ''
            cat_name = self.categories.get(cat_key, {}).get('name', cat_key or 'điểm đến')
            speech = f'Tôi đang tìm đường tới {cat_name} phù hợp nhất.'
        elif self.state in (MissionState.ANNOUNCING, MissionState.STARTING):
            speech = f'Tôi đang chuẩn bị dẫn bạn tới {self._current_target_name}.'
        elif self.state == MissionState.CANCELING:
            speech = 'Hệ thống đang xử lý thay đổi lộ trình, vui lòng chờ.'
        else:
            if len(self._unresolved_attempts) > 0:
                speech = 'Tôi đang ở vị trí chờ, nhưng hệ thống đang xác nhận trạng thái dừng của chuyến đi trước.'
                self.say(speech)
                self.publish_feedback('STATUS_REPORT', 'UNRESOLVED_GOALS_PENDING', speech)
                return
            speech = 'Tôi đang ở vị trí chờ, chưa có chuyến đi nào.'

        self.say(speech)
        self.publish_feedback('STATUS_REPORT', 'OK', speech)


def main(args=None):
    rclpy.init(args=args)
    node = NavCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
