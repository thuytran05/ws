#!/usr/bin/env python3
"""Localization-gated lifecycle activator for Nav2 navigation stack on real robot.

When running on physical hardware with AMCL set_initial_pose:=false, the robot has no
map -> odom transform until the operator sets 2D Pose Estimate (/initialpose) in RViz.
Launching Nav2 navigation_launch.py with autostart:=true immediately causes planner_server
(global_costmap) to fail activation waiting for map -> base_link, stranding downstream
nodes (behavior_server, velocity_smoother, collision_monitor, bt_navigator) in INACTIVE.

This lightweight one-shot gate node:
1. Leaves map_server & amcl active (via localization_launch.py autostart:=true).
2. Waits until TF (global_frame -> base_frame, default map -> base_link) is available AND
   /lifecycle_manager_navigation/manage_nodes service is ready.
3. Calls STARTUP (command=0) on lifecycle_manager_navigation, retrying cleanly on transient
   failure until success, then exits cleanly (zero runtime overhead during navigation).
"""

import signal
import sys
import time
from typing import Optional

from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
import tf2_ros


class Nav2LocalizationGateNode(Node):
    """One-shot gate that triggers lifecycle_manager_navigation STARTUP once TF is ready."""

    def __init__(self):
        super().__init__('nav2_localization_gate')

        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('lifecycle_manager_service', '/lifecycle_manager_navigation/manage_nodes')
        self.declare_parameter('poll_period_sec', 0.5)
        self.declare_parameter('retry_interval_sec', 2.0)

        self.global_frame = str(self.get_parameter('global_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.service_name = str(self.get_parameter('lifecycle_manager_service').value)
        poll_period = max(0.1, float(self.get_parameter('poll_period_sec').value))
        self.retry_interval_sec = max(0.5, float(self.get_parameter('retry_interval_sec').value))

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cli = self.create_client(ManageLifecycleNodes, self.service_name)

        self.activated = False
        self._request_in_flight = False
        self._last_attempt_mono = 0.0
        self._last_wait_log_mono = 0.0
        self._tf_ready_logged = False

        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(poll_period, self._on_tick, clock=self.steady_clock)

        self.get_logger().info(
            f"Waiting for localization TF ({self.global_frame} -> {self.base_frame}) "
            f"via RViz 2D Pose Estimate before starting '{self.service_name}'..."
        )

    def is_tf_ready(self) -> bool:
        try:
            return bool(
                self.tf_buffer.can_transform(
                    self.global_frame,
                    self.base_frame,
                    rclpy.time.Time(),
                )
            )
        except Exception:
            return False

    def _on_tick(self):
        if self.activated or self._request_in_flight:
            return

        now_mono = time.monotonic()
        if not self.is_tf_ready():
            if now_mono - self._last_wait_log_mono >= 10.0:
                self._last_wait_log_mono = now_mono
                self.get_logger().info(
                    f"Still waiting for TF {self.global_frame} -> {self.base_frame} "
                    f"(set 2D Pose Estimate in RViz to localize AMCL)..."
                )
            return

        if not self._tf_ready_logged:
            self._tf_ready_logged = True
            self.get_logger().info(
                f"Localization TF ({self.global_frame} -> {self.base_frame}) is available."
            )

        if not self.cli.service_is_ready():
            if now_mono - self._last_wait_log_mono >= 5.0:
                self._last_wait_log_mono = now_mono
                self.get_logger().info(f"Waiting for service '{self.service_name}'...")
            return

        if self._last_attempt_mono > 0.0 and (now_mono - self._last_attempt_mono) < self.retry_interval_sec:
            return

        self._last_attempt_mono = now_mono
        self._request_in_flight = True
        req = ManageLifecycleNodes.Request()
        req.command = ManageLifecycleNodes.Request.STARTUP
        self.get_logger().info(
            f"Calling STARTUP on '{self.service_name}' to activate Nav2 navigation nodes..."
        )
        future = self.cli.call_async(req)
        future.add_done_callback(self._on_startup_response)

    def _on_startup_response(self, future):
        self._request_in_flight = False
        try:
            res = future.result()
            if res is not None and bool(res.success):
                self.activated = True
                self.get_logger().info(
                    "Nav2 navigation lifecycle nodes activated successfully! Gate exiting cleanly."
                )
            else:
                self.get_logger().warn(
                    f"'{self.service_name}' STARTUP returned success=False; "
                    f"will retry in {self.retry_interval_sec:.1f}s..."
                )
        except Exception as exc:
            self.get_logger().warn(
                f"Error calling '{self.service_name}' STARTUP: {exc}; "
                f"will retry in {self.retry_interval_sec:.1f}s..."
            )


def main(args=None):
    rclpy.init(args=args)
    node: Optional[Nav2LocalizationGateNode] = None
    try:
        node = Nav2LocalizationGateNode()

        def _sig_handler(sig, frame):
            sys.exit(0)

        signal.signal(signal.SIGTERM, _sig_handler)
        signal.signal(signal.SIGINT, _sig_handler)

        while rclpy.ok() and not node.activated:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
