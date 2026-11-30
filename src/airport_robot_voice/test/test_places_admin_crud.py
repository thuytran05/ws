import json
import os
import shutil
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from airport_robot_voice.intent_node import IntentNode
from airport_robot_voice.nav_command_node import MissionState, NavCommandNode


def _spin_until(executor, pred, timeout=4.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if pred():
            return True
    return False


def _make_grid():
    g = OccupancyGrid()
    g.header.frame_id = "map"
    g.info.resolution = 0.1
    g.info.width = 100
    g.info.height = 100
    g.info.origin.position.x = -5.0
    g.info.origin.position.y = -5.0
    data = [0] * (100 * 100)
    data[70 * 100 + 70] = 100  # obstacle at (2.0, 2.0)
    data[10 * 100 + 10] = -1   # unknown at (-4.0, -4.0)
    g.data = data
    return g


def test_places_admin_crud_full_lifecycle(tmp_path):
    pkg = get_package_share_directory("airport_robot_voice")
    src_sim = os.path.join(pkg, "config", "places_sim.json")
    sim_copy = tmp_path / "places_sim.json"
    shutil.copy2(src_sim, sim_copy)

    rclpy.init(args=["--ros-args", "-p", f"places_file:={sim_copy}"])
    try:
        nav_node = NavCommandNode()
        intent_node = IntentNode()
        client = Node("admin_test_client")

        qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        qos_rel = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.RELIABLE)

        catalogs = []
        admin_results = []
        intents = []
        client.create_subscription(String, "/voice/places_catalog", lambda m: catalogs.append(json.loads(m.data)), qos_tl)
        client.create_subscription(String, "/voice/places_admin_result", lambda m: admin_results.append(json.loads(m.data)), qos_rel)
        client.create_subscription(String, "/voice/intent", lambda m: intents.append(json.loads(m.data)), qos_rel)

        pub_admin = client.create_publisher(String, "/voice/places_admin_request", qos_rel)
        pub_map = client.create_publisher(OccupancyGrid, "/map", qos_tl)
        pub_text = client.create_publisher(String, "/voice/text", 10)

        ex = SingleThreadedExecutor()
        ex.add_node(nav_node)
        ex.add_node(intent_node)
        ex.add_node(client)

        try:
            pub_map.publish(_make_grid())
            assert _spin_until(ex, lambda: len(catalogs) >= 1 and nav_node._latest_map_grid is not None)
            rev0 = catalogs[-1]["revision"]
            assert catalogs[-1]["map_id"] == "turtlebot3_world"
            assert catalogs[-1]["admin_write_enabled"] is True

            # 1. Missing gateway_asserted_admin -> FORBIDDEN_ADMIN_REQUIRED
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-noauth-1",
                "map_id": "turtlebot3_world",
                "expected_revision": rev0,
                "operation": "create",
                "destination_id": "temp_cafe",
                "place": {"name": "Quán cà phê", "x": 1.0, "y": 1.0},
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-noauth-1" and r["status"] == "FORBIDDEN_ADMIN_REQUIRED" for r in admin_results))

            # 2. Wrong map_id -> MAP_ID_MISMATCH
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-badmap-1",
                "gateway_asserted_admin": True,
                "map_id": "other_map",
                "expected_revision": rev0,
                "operation": "create",
                "destination_id": "temp_cafe",
                "place": {"name": "Quán cà phê", "x": 1.0, "y": 1.0},
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-badmap-1" and r["status"] == "MAP_ID_MISMATCH" for r in admin_results))

            # 3. Occupied / unknown / out-of-bounds cell rejected
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-occ-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev0,
                "operation": "create",
                "destination_id": "temp_cafe",
                "place": {"name": "Quán cà phê", "x": 2.05, "y": 2.05},
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-occ-1" and r["status"] == "OCCUPIED_MAP_CELL" for r in admin_results))

            # 4. Create valid temp_cafe -> OK & revision increments
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-create-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev0,
                "operation": "create",
                "destination_id": "temp_cafe",
                "place": {"name": "Quán cà phê", "aliases": ["quán cà phê"], "x": 0.5, "y": 0.5, "yaw": 0.5},
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-create-1" and r["ok"] is True for r in admin_results))
            rev1 = rev0 + 1
            assert catalogs[-1]["revision"] == rev1

            # 5. Concurrent second admin with stale rev0 -> REVISION_CONFLICT
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-conflict-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev0,
                "operation": "update",
                "destination_id": "temp_cafe",
                "place": {"name": "Xung đột"},
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-conflict-1" and r["status"] == "REVISION_CONFLICT" for r in admin_results))

            # 6. Retry same client_request_id -> duplicate=True
            prev_len = len(admin_results)
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-create-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev0,
                "operation": "create",
                "destination_id": "temp_cafe",
                "place": {"name": "Quán cà phê", "x": 0.5, "y": 0.5},
            })))
            assert _spin_until(ex, lambda: len(admin_results) > prev_len and admin_results[-1].get("duplicate") is True)

            # 7. Update name, alias & pose -> NLU cache reloads immediately!
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-upd-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev1,
                "operation": "update",
                "destination_id": "temp_cafe",
                "place": {"name": "Sảnh VIP", "aliases": ["sảnh vip"], "x": 1.1, "y": -0.3, "yaw": 1.2},
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-upd-1" and r["ok"] is True for r in admin_results))
            rev2 = rev1 + 1
            assert _spin_until(ex, lambda: intent_node._catalog_revision == rev2)

            # Verify NLU recognizes new alias 'sảnh vip' -> target_id='temp_cafe'
            pub_text.publish(String(data="Dẫn tôi tới sảnh vip"))
            assert _spin_until(ex, lambda: any(i.get("target_id") == "temp_cafe" and i.get("action") == "navigate" for i in intents))
            # Verify pose updated on nav_command_node
            pose = nav_node.create_pose_stamped(nav_node.places["temp_cafe"])
            assert abs(pose.pose.position.x - 1.1) < 1e-6 and abs(pose.pose.position.y - (-0.3)) < 1e-6

            # 8. Active mission protection
            nav_node.state = MissionState.NAVIGATING
            nav_node._current_target_key = "temp_cafe"
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-active-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev2,
                "operation": "delete",
                "destination_id": "temp_cafe",
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-active-1" and r["status"] == "TARGET_IN_ACTIVE_MISSION" for r in admin_results))
            nav_node.state = MissionState.IDLE
            nav_node._current_target_key = None

            # 9. Set disabled then delete
            pub_admin.publish(String(data=json.dumps({
                "client_request_id": "adm-dis-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev2,
                "operation": "set_enabled",
                "destination_id": "temp_cafe",
                "enabled": False,
            })))
            assert _spin_until(ex, lambda: any(r.get("client_request_id") == "adm-dis-1" and r["ok"] is True for r in admin_results))
            rev3 = rev2 + 1
            assert nav_node.places["temp_cafe"]["enabled"] is False
        finally:
            ex.remove_node(client)
            ex.remove_node(intent_node)
            ex.remove_node(nav_node)
            client.destroy_node()
            intent_node.destroy_node()
            nav_node.destroy_node()

        # 10. Restart check: new NavCommandNode reads persisted revision & disabled temp_cafe, then deletes it
        nav2 = NavCommandNode()
        client2 = Node("admin_restart_client")
        res2 = []
        client2.create_subscription(String, "/voice/places_admin_result", lambda m: res2.append(json.loads(m.data)), qos_rel)
        pub2 = client2.create_publisher(String, "/voice/places_admin_request", qos_rel)
        ex2 = SingleThreadedExecutor()
        ex2.add_node(nav2)
        ex2.add_node(client2)
        try:
            assert nav2._catalog_revision == rev3
            assert nav2.places["temp_cafe"]["enabled"] is False
            assert abs(nav2.places["temp_cafe"]["x"] - 1.1) < 1e-6

            pub2.publish(String(data=json.dumps({
                "client_request_id": "adm-del-1",
                "gateway_asserted_admin": True,
                "map_id": "turtlebot3_world",
                "expected_revision": rev3,
                "operation": "delete",
                "destination_id": "temp_cafe",
            })))
            assert _spin_until(ex2, lambda: any(r.get("client_request_id") == "adm-del-1" and r["ok"] is True for r in res2))
            assert "temp_cafe" not in nav2.places
        finally:
            ex2.remove_node(client2)
            ex2.remove_node(nav2)
            client2.destroy_node()
            nav2.destroy_node()
    finally:
        rclpy.shutdown()
