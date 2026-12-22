#!/usr/bin/env python3
"""
Kiểm thử tích hợp ROS 2 cho danh mục bản đồ thật places.json (22_10_c7):
1. Đồng bộ /voice/places_catalog từ NavCommandNode sang IntentNode bảo toàn aliases và policy của categories.
2. Phân biệt gọi nhóm toilet (shortest_path -> ComputePathToPose -> toilet_1) với gọi trực tiếp toilet_1 (direct).
3. Kiểm tra cờ enabled=False của category và policy không được hỗ trợ ở cả NLU lẫn NavCommandNode (không âm thầm chạy shortest_path).
4. Kiểm tra trường hợp không còn ứng viên hợp lệ trong nhóm toilet (NO_CANDIDATES).
"""

import json
import os
import time

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from airport_robot_voice.intent_node import IntentNode
from airport_robot_voice.nav_command_node import MissionState, NavCommandNode


PLACES_REAL_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'config',
    'places.json',
)


@pytest.fixture(scope='module')
def ros_ctx():
    rclpy.init()
    yield
    rclpy.shutdown()


def _spin_until(executor, predicate, timeout=4.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


class _SpyComputePathServer(Node):
    def __init__(self, action_name='/compute_path_to_pose'):
        super().__init__(f'spy_planner_{int(time.time() * 1000) % 100000}')
        self.received_goals = []
        self.length_by_x = {}
        self._server = ActionServer(
            self,
            ComputePathToPose,
            action_name,
            execute_callback=self._execute_cb,
        )

    def _execute_cb(self, goal_handle):
        gx = float(goal_handle.request.goal.pose.position.x)
        gy = float(goal_handle.request.goal.pose.position.y)
        key_x = round(gx, 3)
        self.received_goals.append((key_x, round(gy, 3)))
        seg_len = float(self.length_by_x.get(key_x, 2.0))

        res = ComputePathToPose.Result()
        path = NavPath()
        path.header.frame_id = 'map'
        p0 = PoseStamped()
        p0.header.frame_id = 'map'
        p0.pose.position.x = gx - seg_len
        p0.pose.position.y = gy
        p1 = PoseStamped()
        p1.header.frame_id = 'map'
        p1.pose.position.x = gx
        p1.pose.position.y = gy
        path.poses = [p0, p1]
        res.path = path
        if hasattr(res, 'error_code'):
            res.error_code = 0
        goal_handle.succeed()
        return res


def test_catalog_sync_preserves_category_aliases_and_policy(ros_ctx):
    """NavCommandNode -> /voice/places_catalog -> IntentNode phải bảo toàn aliases và policy của category toilet."""
    nav_node = NavCommandNode(parameter_overrides=[
        Parameter('places_file', value=PLACES_REAL_PATH),
        Parameter('admin_write_enabled', value=False),
        Parameter('enable_escort', value=False),
        Parameter('planner_action_name', value='/test_sync_compute_path'),
    ])
    intent_node = IntentNode(parameter_overrides=[
        Parameter('places_file', value=PLACES_REAL_PATH),
    ])
    planner = _SpyComputePathServer(action_name='/test_sync_compute_path')
    client = Node('cat_sync_test_client')

    qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    qos_rel = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.RELIABLE)

    catalogs = []
    intents = []
    client.create_subscription(String, '/voice/places_catalog', lambda m: catalogs.append(json.loads(m.data)), qos_tl)
    client.create_subscription(String, '/voice/intent', lambda m: intents.append(json.loads(m.data)), qos_rel)
    pub_text = client.create_publisher(String, '/voice/text', 10)

    ex = SingleThreadedExecutor()
    for n in (nav_node, intent_node, planner, client):
        ex.add_node(n)

    try:
        assert _spin_until(
            ex,
            lambda: len(catalogs) >= 1 and intent_node._catalog_revision == nav_node._catalog_revision,
            timeout=3.0,
        )
        cat_payload = catalogs[-1]
        toilet_entries = [c for c in cat_payload['categories'] if c['id'] == 'toilet']
        assert len(toilet_entries) == 1
        tc = toilet_entries[0]
        assert tc['enabled'] is True
        assert tc['policy'] == 'shortest_path'
        assert tc['members'] == ['toilet_1', 'toilet_2']
        assert {'nhà vệ sinh', 'toilet', 'wc', 'restroom', 'phòng vệ sinh', 'vệ sinh'}.issubset(set(tc['aliases']))

        # Sau đồng bộ, IntentNode vẫn phải giữ đủ alias nhóm ("wc", "restroom") và phân biệt với "toilet 1"/"toilet 2"
        assert 'wc' in intent_node.engine.categories['toilet']['aliases']
        assert intent_node.engine.categories['toilet']['policy'] == 'shortest_path'

        # 1) Gọi nhóm bằng alias "wc" với toilet_2 (6.0m) ngắn hơn toilet_1 (22.0m) -> chọn toilet_2
        planner.length_by_x = {60.675: 22.0, 31.8: 6.0}
        pub_text.publish(String(data='WC ở đâu?'))
        assert _spin_until(
            ex,
            lambda: any(i.get('raw') == 'WC ở đâu?' for i in intents)
            and nav_node.state == MissionState.ANNOUNCING
            and nav_node._current_target_key == 'toilet_2',
            timeout=4.0,
        )
        wc_intent = [i for i in intents if i.get('raw') == 'WC ở đâu?'][-1]
        assert wc_intent['action'] == 'navigate'
        assert wc_intent['target_id'] is None
        assert wc_intent['category'] == 'toilet'
        assert wc_intent['selection_policy'] == 'shortest_path'
        assert (60.675, 45.675) in planner.received_goals
        assert (31.8, 45.8) in planner.received_goals

        # 2) Đảo chiều dài: toilet_1 (4.5m) ngắn hơn toilet_2 (28.0m) -> chọn toilet_1
        nav_node._cancel_tts_timeout_timer()
        nav_node.state = MissionState.IDLE
        nav_node._current_target_key = None
        planner.received_goals.clear()
        planner.length_by_x = {60.675: 4.5, 31.8: 28.0}
        pub_text.publish(String(data='Nhà vệ sinh ở đâu?'))
        assert _spin_until(
            ex,
            lambda: nav_node.state == MissionState.ANNOUNCING
            and nav_node._current_target_key == 'toilet_1',
            timeout=4.0,
        )
        assert (60.675, 45.675) in planner.received_goals
        assert (31.8, 45.8) in planner.received_goals

        # 3) Gọi trực tiếp toilet_2 -> đi thẳng direct, KHÔNG gọi lại ComputePathToPose
        nav_node._cancel_tts_timeout_timer()
        nav_node.state = MissionState.IDLE
        nav_node._current_target_key = None
        planner_calls_before = len(planner.received_goals)

        pub_text.publish(String(data='Đưa tôi đến nhà vệ sinh 2'))
        assert _spin_until(
            ex,
            lambda: any(i.get('raw') == 'Đưa tôi đến nhà vệ sinh 2' for i in intents)
            and nav_node.state == MissionState.ANNOUNCING
            and nav_node._current_target_key == 'toilet_2',
            timeout=4.0,
        )
        direct_intent = [i for i in intents if i.get('raw') == 'Đưa tôi đến nhà vệ sinh 2'][-1]
        assert direct_intent['action'] == 'navigate'
        assert direct_intent['target_id'] == 'toilet_2'
        assert direct_intent['selection_policy'] == 'direct'
        assert len(planner.received_goals) == planner_calls_before
    finally:
        for n in (nav_node, intent_node, planner, client):
            ex.remove_node(n)
            n.destroy_node()


def test_category_disabled_unsupported_policy_and_no_candidates_in_nav(ros_ctx):
    """NavCommandNode kiểm tra enabled, policy không hỗ trợ (không âm thầm dùng shortest_path) và NO_CANDIDATES."""
    nav_node = NavCommandNode(parameter_overrides=[
        Parameter('places_file', value=PLACES_REAL_PATH),
        Parameter('admin_write_enabled', value=False),
        Parameter('enable_escort', value=False),
        Parameter('planner_action_name', value='/test_cat_guard_compute_path'),
    ])
    planner = _SpyComputePathServer(action_name='/test_cat_guard_compute_path')
    client = Node('cat_guard_test_client')

    qos_rel = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.RELIABLE)
    feedbacks = []
    client.create_subscription(String, '/voice/feedback', lambda m: feedbacks.append(json.loads(m.data)), qos_rel)

    ex = SingleThreadedExecutor()
    for n in (nav_node, planner, client):
        ex.add_node(n)

    try:
        # 1. Category bị tắt (enabled=False) -> REJECTED / CATEGORY_DISABLED, không gọi planner
        nav_node.categories['toilet']['enabled'] = False
        assert nav_node.get_valid_candidates('toilet') == []
        nav_node.handle_navigate_request({
            'request_id': 'req-cat-dis',
            'action': 'navigate',
            'target_id': None,
            'category': 'toilet',
            'selection_policy': 'shortest_path',
        })
        assert _spin_until(
            ex,
            lambda: any(f.get('request_id') == 'req-cat-dis' and f.get('status') == 'CATEGORY_DISABLED' for f in feedbacks),
            timeout=2.0,
        )
        assert nav_node.state == MissionState.IDLE
        assert len(planner.received_goals) == 0

        # 2. Policy trong catalog không được hỗ trợ -> REJECTED / UNSUPPORTED_CATEGORY_POLICY, không âm thầm chạy shortest_path
        nav_node.categories['toilet']['enabled'] = True
        nav_node.categories['toilet']['policy'] = 'nearest_euclidean'
        nav_node.handle_navigate_request({
            'request_id': 'req-bad-pol',
            'action': 'navigate',
            'target_id': None,
            'category': 'toilet',
            'selection_policy': 'shortest_path',
        })
        assert _spin_until(
            ex,
            lambda: any(f.get('request_id') == 'req-bad-pol' and f.get('status') == 'UNSUPPORTED_CATEGORY_POLICY' for f in feedbacks),
            timeout=2.0,
        )
        assert nav_node.state == MissionState.IDLE
        assert len(planner.received_goals) == 0

        # 3. Policy truyền trong request không được hỗ trợ dù catalog hợp lệ -> vẫn REJECTED / UNSUPPORTED_CATEGORY_POLICY
        nav_node.categories['toilet']['policy'] = 'shortest_path'
        nav_node.handle_navigate_request({
            'request_id': 'req-bad-req-pol',
            'action': 'navigate',
            'target_id': None,
            'category': 'toilet',
            'selection_policy': 'random',
        })
        assert _spin_until(
            ex,
            lambda: any(f.get('request_id') == 'req-bad-req-pol' and f.get('status') == 'UNSUPPORTED_CATEGORY_POLICY' for f in feedbacks),
            timeout=2.0,
        )
        assert nav_node.state == MissionState.IDLE
        assert len(planner.received_goals) == 0

        # 4. Đổi đích (REPLACE) sang category có policy không hỗ trợ -> REJECTED, giữ nguyên nhiệm vụ hiện tại
        nav_node.state = MissionState.NAVIGATING
        nav_node._current_target_key = 'gate_b1'
        nav_node.categories['toilet']['policy'] = 'unknown_policy'
        nav_node.handle_replace_target({
            'request_id': 'req-rep-bad-pol',
            'action': 'replace',
            'target_id': None,
            'category': 'toilet',
        })
        assert _spin_until(
            ex,
            lambda: any(f.get('status') == 'UNSUPPORTED_CATEGORY_POLICY' and f.get('event') == 'REJECTED' for f in feedbacks[-2:]),
            timeout=2.0,
        )
        assert nav_node.state == MissionState.NAVIGATING
        assert nav_node._current_target_key == 'gate_b1'
        assert len(planner.received_goals) == 0

        # 5. Không còn ứng viên hợp lệ trong nhóm toilet (tắt cả toilet_1 và toilet_2) -> FAILED / NO_CANDIDATES, không gọi planner
        nav_node.state = MissionState.IDLE
        nav_node._current_target_key = None
        nav_node.categories['toilet']['policy'] = 'shortest_path'
        nav_node.places['toilet_1']['enabled'] = False
        nav_node.places['toilet_2']['enabled'] = False
        assert nav_node.get_valid_candidates('toilet') == []
        nav_node.handle_navigate_request({
            'request_id': 'req-no-cand',
            'action': 'navigate',
            'target_id': None,
            'category': 'toilet',
            'selection_policy': 'shortest_path',
        })
        assert _spin_until(
            ex,
            lambda: any(f.get('status') == 'NO_CANDIDATES' and f.get('event') == 'FAILED' for f in feedbacks),
            timeout=2.0,
        )
        assert nav_node.state == MissionState.IDLE
        assert len(planner.received_goals) == 0
    finally:
        for n in (nav_node, planner, client):
            ex.remove_node(n)
            n.destroy_node()
