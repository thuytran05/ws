#!/usr/bin/env python3
"""Interactive / CLI fake passenger controller with Gazebo Translate drag support."""

import argparse
import json
import math
import threading
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import tf2_ros
from visualization_msgs.msg import MarkerArray

from person_tracking.sim_passenger_viz import GazeboPassengerVisual, TAN_HALF_HFOV, build_debug_markers

CAM_X_OFFSET = -0.20


class FakePassengerController(Node):
    def __init__(self, auto_follow: bool = False):
        super().__init__(
            'fake_passenger_controller',
            parameter_overrides=[
                rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)
            ],
        )
        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_obs = self.create_publisher(String, '/tracking/observation', reliable_qos)
        self.pub_initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/tracking/debug_markers', 10)
        self.gz_viz = GazeboPassengerVisual(world_name='turtlebot3_world', entity_name='fake_passenger')

        self.robot_pose = (-1.0, -0.5, 0.0)
        self.init_offset = (-1.0, -0.5, 0.0)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.latest_session = None
        self.latest_ui_status = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(String, '/tracking/session_state', self._on_session, transient_qos)
        self.create_subscription(String, '/voice/ui_status', self._on_ui_status, transient_qos)

        self.active = False
        self.auto_follow = auto_follow
        self.hand_raised = False
        self.world_px: Optional[float] = None
        self.world_py: Optional[float] = None
        self._last_stamp = (0, 0)
        self._hand_timer = None
        self.create_timer(0.05, self._tick)

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ox, oy, oyaw = self.init_offset
        self.robot_pose = (
            ox + p.x * math.cos(oyaw) - p.y * math.sin(oyaw),
            oy + p.x * math.sin(oyaw) + p.y * math.cos(oyaw),
            oyaw + yaw,
        )

    def _get_robot_map_pose(self) -> Tuple[float, float, float]:
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (float(tf.transform.translation.x), float(tf.transform.translation.y), yaw)
        except Exception:
            return self.robot_pose

    def _on_session(self, msg: String):
        try:
            self.latest_session = json.loads(msg.data)
        except Exception:
            pass

    def _on_ui_status(self, msg: String):
        try:
            self.latest_ui_status = json.loads(msg.data)
        except Exception:
            pass

    def publish_initial_pose(self, x: float = -1.0, y: float = -0.5, yaw: float = 0.0):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.068
        self.pub_initial_pose.publish(msg)

    def place_relative_to_robot(self, dist_m: float = 1.6, offset_x_norm: float = 0.0):
        rx, ry, ryaw = self._get_robot_map_pose()
        x_base = -dist_m + CAM_X_OFFSET
        y_base = dist_m * offset_x_norm * TAN_HALF_HFOV
        px = rx + x_base * math.cos(ryaw) - y_base * math.sin(ryaw)
        py = ry + x_base * math.sin(ryaw) + y_base * math.cos(ryaw)
        self.world_px, self.world_py = px, py
        self.active = True
        self.gz_viz.set_pose(px, py, ryaw, one_shot=not self.auto_follow)
        return px, py

    def raise_hand(self, duration_sec: float = 2.5):
        self.active = True
        if self.world_px is None or self.world_py is None:
            self.place_relative_to_robot(1.6, 0.0)
        self.hand_raised = True
        if self._hand_timer is not None:
            self._hand_timer.cancel()
        self._hand_timer = threading.Timer(duration_sec, self._lower_hand)
        self._hand_timer.daemon = True
        self._hand_timer.start()

    def _lower_hand(self):
        self.hand_raised = False

    def _tick(self):
        if not self.active:
            return
        rx, ry, ryaw = self._get_robot_map_pose()
        if self.auto_follow:
            x_base_f = -1.6 + CAM_X_OFFSET
            self.world_px = rx + x_base_f * math.cos(ryaw)
            self.world_py = ry + x_base_f * math.sin(ryaw)
            self.gz_viz.set_pose(self.world_px, self.world_py, ryaw, one_shot=False)
        else:
            if not self.gz_viz.has_pending_set():
                gz_p = self.gz_viz.get_pose()
                if gz_p is not None:
                    self.world_px, self.world_py = gz_p

        if self.world_px is None or self.world_py is None:
            return

        now = self.get_clock().now().to_msg()
        sec, nanosec = now.sec, now.nanosec
        if (sec, nanosec) <= self._last_stamp:
            sec, nanosec = self._last_stamp
            nanosec += 50_000_000
            if nanosec >= 1_000_000_000:
                sec += 1
                nanosec -= 1_000_000_000
        self._last_stamp = (sec, nanosec)

        # Compute observation from world passenger pose & robot map pose
        dx, dy = self.world_px - rx, self.world_py - ry
        x_base = dx * math.cos(ryaw) + dy * math.sin(ryaw)
        y_base = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
        z_opt = -(x_base - CAM_X_OFFSET)
        x_opt = y_base

        visible = False
        status_tag = 'RANGE_OUT'
        offset_x_norm = 0.0
        bearing_rad = 0.0
        if 0.35 < z_opt < 5.0:
            bearing_rad = math.atan2(x_opt, z_opt)
            offset_x_norm = (x_opt / z_opt) / TAN_HALF_HFOV
            if abs(offset_x_norm) <= 1.0:
                visible = True
                status_tag = 'VISIBLE'
            else:
                status_tag = 'OUT_OF_FOV'

        candidates = []
        if visible:
            cx = 320.0 + offset_x_norm * 320.0
            cand = {
                'track_id': 1,
                'is_confirmed': True,
                'is_ambiguous': False,
                'confidence': 0.95,
                'bbox_xyxy': [cx - 100.0, 100.0, cx + 100.0, 400.0],
                'torso_depth_m': float(z_opt),
                'depth_valid': True,
                'depth_proven': True,
                'center_offset_x_norm': float(offset_x_norm),
                'near_edge': abs(offset_x_norm) > 0.70,
                'bearing_optical_rad': float(bearing_rad),
                'keypoints': [[cx, 200.0, 0.9]] * 17,
            }
            cand['keypoints'][5] = [cx - 20.0, 180.0, 0.9]
            cand['keypoints'][6] = [cx + 20.0, 180.0, 0.9]
            cand['keypoints'][9] = [cx - 20.0, 120.0 if self.hand_raised else 240.0, 0.95]
            cand['keypoints'][10] = [cx + 20.0, 240.0, 0.9]
            candidates.append(cand)

        payload = {
            'schema_version': '1.0',
            'stamp': {'sec': sec, 'nanosec': nanosec},
            'frame_id': 'camera_color_optical_frame',
            'source_session_id': 'fake-passenger-cli',
            'data_quality': 'VALID_RGBD',
            'is_metric_valid': True,
            'candidates': candidates,
            'persons': candidates,
        }
        self.pub_obs.publish(String(data=json.dumps(payload)))

        mode_str = 'follow' if self.auto_follow else 'Gazebo world'
        lbl = f'Passenger ({mode_str}) [{status_tag}]' + (' [HAND]' if self.hand_raised else '')
        self.pub_markers.publish(
            build_debug_markers(now, 'map', rx, ry, ryaw, self.world_px, self.world_py, visible, lbl, self.hand_raised, passenger_frame_id='map')
        )


HELP = """Commands (drag fake_passenger in Gazebo with Translate tool anytime!):
  1 / spawn  : Spawn passenger 1.6m behind robot (world-fixed for Gazebo Translate)
  2 / hand   : Raise hand 2.5s to lock passenger (does NOT move passenger)
  3 / left   : Place passenger left (offset -0.35)
  4 / right  : Place passenger right (offset +0.35)
  5 / lag    : Place passenger lagging (dist=2.7m)
  6 / lose   : Disappear (stop observation & hide Gazebo model)
  7 / reset  : Place back at 1.6m behind robot
  f / follow : Toggle auto-follow mode (default OFF for Gazebo Translate)
  p / pose   : Publish AMCL /initialpose (-1.0, -0.5, 0.0)
  s / status : Print session_state, passenger world pose & ui_status
  q / quit   : Exit
"""


def main(args=None):
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--follow', action='store_true')
    known, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = FakePassengerController(auto_follow=known.follow)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    print(HELP, flush=True)
    try:
        while rclpy.ok():
            cmd = input('passenger> ').strip().lower()
            if cmd in ('1', 'spawn', '7', 'reset'):
                node.hand_raised = False
                px, py = node.place_relative_to_robot(1.6, 0.0)
                print(f'-> Passenger placed at world ({px:.2f}, {py:.2f}); drag with Gazebo Translate anytime', flush=True)
            elif cmd in ('2', 'hand'):
                node.raise_hand(2.5)
                print('-> Raising hand for 2.5s (world pose unchanged)...', flush=True)
            elif cmd in ('3', 'left'):
                px, py = node.place_relative_to_robot(1.6, -0.35)
                print(f'-> Placed left at world ({px:.2f}, {py:.2f})', flush=True)
            elif cmd in ('4', 'right'):
                px, py = node.place_relative_to_robot(1.6, 0.35)
                print(f'-> Placed right at world ({px:.2f}, {py:.2f})', flush=True)
            elif cmd in ('5', 'lag'):
                px, py = node.place_relative_to_robot(2.7, 0.0)
                print(f'-> Placed lagging (2.7m) at world ({px:.2f}, {py:.2f})', flush=True)
            elif cmd in ('6', 'lose'):
                node.active = False
                node.hand_raised = False
                node.gz_viz.hide()
                print('-> Passenger disappeared (observation stopped)', flush=True)
            elif cmd in ('f', 'follow'):
                node.auto_follow = not node.auto_follow
                print(f'-> auto_follow = {node.auto_follow}', flush=True)
            elif cmd in ('p', 'pose'):
                node.publish_initial_pose()
                print('-> Published /initialpose (-1.0, -0.5, 0.0)', flush=True)
            elif cmd in ('s', 'status'):
                print('world_passenger:', (node.world_px, node.world_py), 'auto_follow:', node.auto_follow, flush=True)
                print('session_state:', json.dumps(node.latest_session, ensure_ascii=False), flush=True)
                print('ui_status:', json.dumps(node.latest_ui_status, ensure_ascii=False), flush=True)
            elif cmd in ('h', 'help'):
                print(HELP, flush=True)
            elif cmd in ('q', 'quit', 'exit'):
                break
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        node.gz_viz.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
