#!/usr/bin/env python3
"""Localization-gated lifecycle activator for Nav2 navigation stack on real robot.

When running on physical hardware with AMCL set_initial_pose:=false, the robot has no
map -> odom transform until the operator sets 2D Pose Estimate (/initialpose) in RViz.
Launching Nav2 navigation_launch.py with autostart:=true immediately causes planner_server
(global_costmap) to fail activation waiting for map -> base_link, stranding downstream
nodes (behavior_server, velocity_smoother, collision_monitor, bt_navigator) in INACTIVE.

This lightweight one-shot gate node:
1. Leaves map_server & amcl active (via localization_launch.py autostart:=true).
2. Verifies TF (global_frame -> base_frame, default map -> base_link) is BOTH fresh
   (dynamic stamp age <= tf_max_age_sec) AND continuous across required_consecutive_tf_checks.
3. Calls STARTUP (command=0) on lifecycle_manager_navigation with service timeout protection
   (abandoning hung calls cleanly and ignoring late responses).
4. Verifies full stack activation via lifecycle_manager_navigation/is_active so partial-stack
   failures trigger clean retry rather than false completion, then exits cleanly.
"""

import math
import signal
import sys
import time
from typing import Optional

from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_srvs.srv import Trigger
import tf2_ros


class Nav2LocalizationGateNode(Node):
    """One-shot gate that triggers lifecycle_manager_navigation STARTUP once TF is fresh & continuous."""

    def __init__(self, **kwargs):
        super().__init__('nav2_localization_gate', **kwargs)

        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('lifecycle_manager_service', '/lifecycle_manager_navigation/manage_nodes')
        self.declare_parameter('is_active_service', '/lifecycle_manager_navigation/is_active')
        self.declare_parameter('verify_active', True)
        self.declare_parameter('poll_period_sec', 0.5)
        self.declare_parameter('retry_interval_sec', 2.0)
        self.declare_parameter('service_timeout_sec', 20.0)
        self.declare_parameter('tf_max_age_sec', 1.0)
        self.declare_parameter('tf_max_future_sec', 2.0)
        self.declare_parameter('required_consecutive_tf_checks', 3)

        self.global_frame = str(self.get_parameter('global_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.service_name = str(self.get_parameter('lifecycle_manager_service').value)
        self.is_active_service = str(self.get_parameter('is_active_service').value)
        self.verify_active = bool(self.get_parameter('verify_active').value)
        poll_period = max(0.05, float(self.get_parameter('poll_period_sec').value))
        self.retry_interval_sec = max(0.1, float(self.get_parameter('retry_interval_sec').value))
        self.service_timeout_sec = max(0.2, float(self.get_parameter('service_timeout_sec').value))
        self.tf_max_age_sec = max(0.1, float(self.get_parameter('tf_max_age_sec').value))
        self.tf_max_future_sec = max(0.5, float(self.get_parameter('tf_max_future_sec').value))
        self.required_consecutive_tf_checks = max(1, int(self.get_parameter('required_consecutive_tf_checks').value))

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cli = self.create_client(ManageLifecycleNodes, self.service_name)
        self.is_active_cli = self.create_client(Trigger, self.is_active_service)

        self.activated = False
        self._consecutive_tf_ok = 0
        self._request_in_flight = False
        self._verify_in_flight = False
        self._request_id = 0
        self._request_sent_mono = 0.0
        self._active_future = None
        self._last_attempt_mono = 0.0
        self._last_wait_log_mono = 0.0
        self._tf_ready_logged = False

        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(poll_period, self._on_tick, clock=self.steady_clock)

        self.get_logger().info(
            f"Waiting for fresh continuous TF ({self.global_frame} -> {self.base_frame}, "
            f"checks={self.required_consecutive_tf_checks}, max_age={self.tf_max_age_sec:.1f}s) "
            f"via RViz 2D Pose Estimate before starting '{self.service_name}'..."
        )

    def check_tf_fresh(self) -> bool:
        """Return True iff TF global_frame -> base_frame exists, is finite, and is fresh."""
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.base_frame,
                rclpy.time.Time(),
            )
        except Exception:
            return False

        tr = tf_msg.transform.translation
        rot = tf_msg.transform.rotation
        vals = (tr.x, tr.y, tr.z, rot.x, rot.y, rot.z, rot.w)
        if not all(math.isfinite(v) for v in vals):
            return False
        q_norm = math.sqrt(rot.x * rot.x + rot.y * rot.y + rot.z * rot.z + rot.w * rot.w)
        if q_norm < 0.5:
            return False

        stamp = tf_msg.header.stamp
        # Static transforms carry stamp (0, 0); dynamic AMCL/EKF transforms carry live timestamps.
        if stamp.sec > 0 or stamp.nanosec > 0:
            now_sec = self.get_clock().now().nanoseconds * 1e-9
            tf_sec = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            if now_sec > 0.0:
                age = now_sec - tf_sec
                # Note: AMCL future-dates map->odom by transform_tolerance (typically 1.0s)
                if age > self.tf_max_age_sec or age < -self.tf_max_future_sec:
                    return False
        return True

    def is_tf_ready(self) -> bool:
        """Return True only after required consecutive fresh TF checks succeed."""
        if self.check_tf_fresh():
            self._consecutive_tf_ok += 1
        else:
            self._consecutive_tf_ok = 0
        return self._consecutive_tf_ok >= self.required_consecutive_tf_checks

    def _on_tick(self):
        if self.activated:
            return

        now_mono = time.monotonic()

        # Timeout guard for hung STARTUP or is_active service calls
        if self._request_in_flight or self._verify_in_flight:
            if (now_mono - self._request_sent_mono) >= self.service_timeout_sec:
                phase = "STARTUP" if self._request_in_flight else "is_active"
                self.get_logger().warn(
                    f"Service call '{phase}' timed out after {self.service_timeout_sec:.1f}s; "
                    f"abandoning hung request and scheduling retry."
                )
                if self._active_future is not None:
                    try:
                        self._active_future.cancel()
                    except Exception:
                        pass
                self._request_id += 1  # Invalidate any late callback from abandoned call
                self._request_in_flight = False
                self._verify_in_flight = False
                self._active_future = None
                self._last_attempt_mono = now_mono
            return

        if not self.is_tf_ready():
            if now_mono - self._last_wait_log_mono >= 10.0:
                self._last_wait_log_mono = now_mono
                self.get_logger().info(
                    f"Still waiting for fresh continuous TF {self.global_frame} -> {self.base_frame} "
                    f"({self._consecutive_tf_ok}/{self.required_consecutive_tf_checks}; "
                    f"set 2D Pose Estimate in RViz to localize AMCL)..."
                )
            return

        if not self._tf_ready_logged:
            self._tf_ready_logged = True
            self.get_logger().info(
                f"Localization TF ({self.global_frame} -> {self.base_frame}) verified fresh and continuous."
            )

        if not self.cli.service_is_ready():
            if now_mono - self._last_wait_log_mono >= 5.0:
                self._last_wait_log_mono = now_mono
                self.get_logger().info(f"Waiting for service '{self.service_name}'...")
            return

        if self._last_attempt_mono > 0.0 and (now_mono - self._last_attempt_mono) < self.retry_interval_sec:
            return

        self._last_attempt_mono = now_mono
        self._request_sent_mono = now_mono
        self._request_in_flight = True
        self._request_id += 1
        req_id = self._request_id

        req = ManageLifecycleNodes.Request()
        req.command = ManageLifecycleNodes.Request.STARTUP
        self.get_logger().info(
            f"Calling STARTUP on '{self.service_name}' to activate Nav2 navigation nodes..."
        )
        future = self.cli.call_async(req)
        self._active_future = future
        future.add_done_callback(lambda fut, rid=req_id: self._on_startup_response(fut, rid))

    def _on_startup_response(self, future, req_id: int):
        if req_id != self._request_id:
            return  # Late response from a timed-out/abandoned request
        self._request_in_flight = False
        self._active_future = None
        try:
            res = future.result()
            if res is not None and bool(res.success):
                if self.verify_active and self.is_active_cli.service_is_ready():
                    self._start_active_verification()
                elif self.verify_active and self.is_active_service:
                    # Wait/retry if verification requested but service not yet ready
                    self.get_logger().warn(
                        f"STARTUP succeeded, but '{self.is_active_service}' is not ready; will retry verification."
                    )
                else:
                    self.activated = True
                    self.get_logger().info(
                        "Nav2 navigation lifecycle nodes activated successfully! Gate exiting cleanly."
                    )
            else:
                self.get_logger().warn(
                    f"'{self.service_name}' STARTUP returned success=False (possible partial activation); "
                    f"will retry in {self.retry_interval_sec:.1f}s..."
                )
        except Exception as exc:
            self.get_logger().warn(
                f"Error calling '{self.service_name}' STARTUP: {exc}; "
                f"will retry in {self.retry_interval_sec:.1f}s..."
            )

    def _start_active_verification(self):
        self._verify_in_flight = True
        self._request_sent_mono = time.monotonic()
        self._request_id += 1
        req_id = self._request_id
        future = self.is_active_cli.call_async(Trigger.Request())
        self._active_future = future
        future.add_done_callback(lambda fut, rid=req_id: self._on_verify_active_response(fut, rid))

    def _on_verify_active_response(self, future, req_id: int):
        if req_id != self._request_id:
            return
        self._verify_in_flight = False
        self._active_future = None
        try:
            res = future.result()
            if res is not None and bool(res.success):
                self.activated = True
                self.get_logger().info(
                    "Verified Nav2 navigation lifecycle stack is fully active! Gate exiting cleanly."
                )
            else:
                msg = res.message if res is not None else "no response"
                self.get_logger().warn(
                    f"Partial/inactive stack detected via '{self.is_active_service}' ({msg}); "
                    f"will retry STARTUP in {self.retry_interval_sec:.1f}s..."
                )
        except Exception as exc:
            self.get_logger().warn(
                f"Error verifying '{self.is_active_service}': {exc}; "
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
