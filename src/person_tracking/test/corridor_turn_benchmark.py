#!/usr/bin/env python3
"""Corridor 90-deg Turn Escort Benchmark & Top-Down Trajectory Logger (ROS_DOMAIN_ID=44)."""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
import tf2_ros
from visualization_msgs.msg import MarkerArray
from person_tracking.sim_passenger_viz import GazeboPassengerVisual, build_debug_markers

# Corridor walls: (name, cx, cy, sx, sy)
WALLS = [
    ("wall_back", -2.6, 0.0, 0.2, 2.6),
    ("wall_stem_left", 0.9, 1.3, 7.2, 0.2),
    ("wall_stem_right", 0.9, -1.3, 7.2, 0.2),
    ("wall_left_inner", 4.4, 3.9, 0.2, 5.4),
    ("wall_right_inner", 4.4, -3.9, 0.2, 5.4),
    ("wall_outer", 7.0, 0.0, 0.2, 13.4),
    ("wall_left_cap", 5.7, 6.6, 2.6, 0.2),
    ("wall_right_cap", 5.7, -6.6, 2.6, 0.2),
]

HFOV_DEG = 60.0
HALF_HFOV_RAD = math.radians(HFOV_DEG / 2.0)
TAN_HALF_HFOV = math.tan(HALF_HFOV_RAD)
CAM_X_OFFSET = 0.20  # meters forward of base_link (rear-facing)


def segment_intersects_aabb(x1: float, y1: float, x2: float, y2: float, cx: float, cy: float, sx: float, sy: float) -> bool:
    """Liang-Barsky segment vs axis-aligned wall box."""
    xmin, xmax = cx - sx / 2.0, cx + sx / 2.0
    ymin, ymax = cy - sy / 2.0, cy + sy / 2.0
    dx, dy = x2 - x1, y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in [(-dx, x1 - xmin), (dx, xmax - x1), (-dy, y1 - ymin), (dy, ymax - y1)]:
        if abs(p) < 1e-12:
            if q < 0.0:
                return False
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return False
                t0 = max(t0, r)
            else:
                if r < t0:
                    return False
                t1 = min(t1, r)
    return t0 <= t1


def is_occluded_by_wall(x1: float, y1: float, x2: float, y2: float) -> bool:
    for _, cx, cy, sx, sy in WALLS:
        if segment_intersects_aabb(x1, y1, x2, y2, cx, cy, sx, sy):
            return True
    return False


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def polyline_length(pts: List[Tuple[float, float]]) -> float:
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))


def point_at_s(pts: List[Tuple[float, float]], s: float) -> Tuple[float, float]:
    if s <= 0.0:
        return pts[0]
    acc = 0.0
    for i in range(len(pts) - 1):
        seg = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        if acc + seg >= s and seg > 1e-9:
            u = (s - acc) / seg
            return (pts[i][0] + u * (pts[i + 1][0] - pts[i][0]), pts[i][1] + u * (pts[i + 1][1] - pts[i][1]))
        acc += seg
    return pts[-1]


def project_s_on_polyline(pts: List[Tuple[float, float]], x: float, y: float) -> float:
    best_s = 0.0
    best_d2 = float("inf")
    acc = 0.0
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        seg = math.sqrt(seg2)
        u = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg2))
        px, py = ax + u * dx, ay + u * dy
        d2 = (x - px) ** 2 + (y - py) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = acc + u * seg
        acc += seg
    return best_s


class CorridorBenchmarkNode(Node):
    def __init__(self, turn_dir: str, behavior: str, control_mode: bool = False, person_speed: float = 0.45):
        super().__init__(
            "corridor_benchmark_node",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)],
        )
        self.turn_dir = turn_dir  # 'straight' | 'left' | 'right'
        self.behavior = behavior  # 'follow' | 'slow_catchup' | 'stop_before_corner'
        self.control_mode = control_mode
        self.person_speed = person_speed
        self.spawn_y = 0.0

        if turn_dir == "left":
            self.corridor_pts = [(-2.0, 0.0), (5.7, 0.0), (5.7, 4.8)]
            self.goal_xy = (5.7, 4.8, math.pi / 2.0)
        elif turn_dir == "right":
            self.corridor_pts = [(-2.0, 0.0), (5.7, 0.0), (5.7, -4.8)]
            self.goal_xy = (5.7, -4.8, -math.pi / 2.0)
        else:
            self.corridor_pts = [(-2.0, 0.0), (3.8, 0.0)]
            self.goal_xy = (3.8, 0.0, 0.0)

        qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_obs = self.create_publisher(String, "/tracking/observation", qos_rel)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_intent = self.create_publisher(String, "/voice/intent", 10)
        self.pub_tts_ack = self.create_publisher(String, "/voice/tts_ack", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/tracking/debug_markers", 10)
        self.gz_viz = GazeboPassengerVisual(world_name="corridor_turns", entity_name="fake_passenger")
        self.pub_ctrl_cmd = self.create_publisher(Twist, "/cmd_vel", 10) if control_mode else None

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.clock_sec = 0.0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.odom_pose: Optional[Tuple[float, float, float]] = None
        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self.robot_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.latest_session: Optional[dict] = None
        self.latest_cmd_smoothed: Optional[Twist] = None
        self.latest_cmd_guarded: Optional[Twist] = None
        self.latest_cmd_watchdog: Optional[Twist] = None
        self.latest_cmd_vel: Optional[Twist] = None
        self.latest_guard_reason: str = 'INIT'
        self.latest_guard_pred_off: float = 0.0
        self.nav_statuses: List[dict] = []
        self.safety_requests: List[dict] = []
        self.guard_reasons: Dict[str, int] = {}
        self.compute_ms_samples: List[float] = []

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 30)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self._on_smoothed, 30)
        self.create_subscription(Twist, "/tracking/cmd_vel_guarded", self._on_guarded, 30)
        self.create_subscription(Twist, "/tracking/cmd_vel_watchdog", self._on_watchdog, 30)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 30)
        self.create_subscription(String, "/tracking/session_state", self._on_session, qos_tl)
        self.create_subscription(String, "/tracking/safety_request", self._on_safety, qos_rel)
        self.create_subscription(String, "/voice/nav_status", self._on_nav_status, qos_tl)
        self.create_subscription(String, "/voice/say", self._on_say, 10)
        self.create_subscription(String, "/tracking/guard_status", self._on_guard_status, 20)

        # Passenger simulation state (starts 1.6m behind robot at (-1.6, 0.0))
        self.person_s = project_s_on_polyline(self.corridor_pts, -1.6, 0.0)
        self.person_xy = point_at_s(self.corridor_pts, self.person_s)
        self.person_enabled = False
        self.hand_raised = False
        self.mission_active = False
        self.mission_start_sim_t: Optional[float] = None
        self._robot_s_history: List[Tuple[float, float]] = []  # (sim_t, robot_s)
        self._last_step_sim_t: Optional[float] = None
        self._last_obs_stamp = (0, 0)

        # Metrics & trace
        self.trace: List[dict] = []
        self.max_nav2_vx = 0.0
        self.max_nav2_vy = 0.0
        self.max_nav2_wz = 0.0
        self.max_guard_vx = 0.0
        self.max_guard_vy = 0.0
        self.max_guard_wz = 0.0
        self.max_odom_vx = 0.0
        self.max_odom_vy = 0.0
        self.max_odom_wz = 0.0
        self.min_fov_margin = 1.0
        self.max_abs_bearing_deg = 0.0
        self.loss_start_t: Optional[float] = None
        self.max_loss_s = 0.0
        self.wait_time_s = 0.0
        self.corner_passed_t: Optional[float] = None
        self.last_loss_cause: Optional[str] = None

        self.create_timer(0.05, self._tick)

    def _on_clock(self, msg: Clock):
        self.clock_sec = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _get_robot_map_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            t = tf.transform.translation
            return (float(t.x), float(t.y), yaw_from_quat(tf.transform.rotation))
        except Exception:
            return self.odom_pose

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.odom_pose = (float(p.x), float(p.y) + getattr(self, "spawn_y", 0.0), yaw)
        self.robot_pose = self._get_robot_map_pose()
        tw = msg.twist.twist
        self.robot_vel = (float(tw.linear.x), float(tw.linear.y), float(tw.angular.z))
        if self.mission_active:
            self.max_odom_vx = max(self.max_odom_vx, abs(tw.linear.x))
            self.max_odom_vy = max(self.max_odom_vy, abs(tw.linear.y))
            self.max_odom_wz = max(self.max_odom_wz, abs(tw.angular.z))

    def _on_smoothed(self, msg: Twist):
        self.latest_cmd_smoothed = msg
        if self.mission_active:
            self.max_nav2_vx = max(self.max_nav2_vx, abs(msg.linear.x))
            self.max_nav2_vy = max(self.max_nav2_vy, abs(msg.linear.y))
            self.max_nav2_wz = max(self.max_nav2_wz, abs(msg.angular.z))

    def _on_guarded(self, msg: Twist):
        self.latest_cmd_guarded = msg
        if self.mission_active:
            self.max_guard_vx = max(self.max_guard_vx, abs(msg.linear.x))
            self.max_guard_vy = max(self.max_guard_vy, abs(msg.linear.y))
            self.max_guard_wz = max(self.max_guard_wz, abs(msg.angular.z))

    def _on_watchdog(self, msg: Twist):
        self.latest_cmd_watchdog = msg

    def _on_cmd_vel(self, msg: Twist):
        self.latest_cmd_vel = msg

    def _on_session(self, msg: String):
        self.latest_session = json.loads(msg.data)

    def _on_safety(self, msg: String):
        self.safety_requests.append(json.loads(msg.data))

    def _on_nav_status(self, msg: String):
        self.nav_statuses.append(json.loads(msg.data))

    def _on_guard_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            r = d.get("reason_code", "UNKNOWN")
            self.latest_guard_reason = r
            self.latest_guard_pred_off = float(d.get("predicted_max_offset", 0.0))
            self.guard_reasons[r] = self.guard_reasons.get(r, 0) + 1
            if "compute_ms" in d and self.mission_active:
                self.compute_ms_samples.append(float(d["compute_ms"]))
        except Exception:
            pass

    def _on_say(self, msg: String):
        try:
            p = json.loads(msg.data)
            sid = p.get("speech_id")
            if sid:
                self.pub_tts_ack.publish(String(data=json.dumps({
                    "speech_id": sid,
                    "mission_id": p.get("mission_id"),
                    "status": "COMPLETED",
                    "engine": "log",
                    "audio_played": True,
                })))
        except Exception:
            pass

    def publish_initial_pose(self):
        m = PoseWithCovarianceStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.pose.pose.position.x = 0.0
        m.pose.pose.position.y = float(self.spawn_y) if hasattr(self, "spawn_y") else 0.0
        m.pose.pose.orientation.w = 1.0
        m.pose.covariance[0] = 0.1
        m.pose.covariance[7] = 0.1
        m.pose.covariance[35] = 0.05
        self.pub_pose.publish(m)

    def _step_passenger(self, sim_t: float, dt: float):
        if not self.robot_pose or dt <= 0.0:
            return
        rx, ry, _ = self.robot_pose
        robot_s = project_s_on_polyline(self.corridor_pts, rx, ry)
        self._robot_s_history.append((sim_t, robot_s))
        # Keep 5s history
        self._robot_s_history = [(t, s) for t, s in self._robot_s_history if sim_t - t <= 5.0]

        # Delayed robot progress (tau = 0.6s reaction lag)
        tau = 0.6
        delayed_s = self._robot_s_history[0][1]
        for t, s in self._robot_s_history:
            if t <= sim_t - tau:
                delayed_s = s
            else:
                break

        if self.behavior == "stop_then_resume":
            elapsed = (sim_t - self.mission_start_sim_t) if self.mission_start_sim_t else 0.0
            stop_s = project_s_on_polyline(self.corridor_pts, 2.8, 0.0)
            if 6.0 <= elapsed <= 16.0:
                target_s = min(stop_s, max(self.person_s, delayed_s - 1.55))
            else:
                target_s = max(self.person_s, delayed_s - 1.55)
            v_max = self.person_speed
        elif self.behavior == "stop_before_corner":
            # Stop at x = 2.8 (s = 4.8 along polyline starting at -2.0)
            stop_s = project_s_on_polyline(self.corridor_pts, 2.8, 0.0)
            target_s = min(stop_s, max(self.person_s, delayed_s - 1.55))
            v_max = 0.45
        elif self.behavior == "slow_catchup":
            elapsed = (sim_t - self.mission_start_sim_t) if self.mission_start_sim_t else 0.0
            if 2.0 <= elapsed <= 10.0:
                v_max = 0.12  # Slow down -> lag behind (>2.25m)
            else:
                v_max = 0.55  # Catch up
            target_s = max(self.person_s, delayed_s - 1.55)
        else:  # 'follow'
            v_max = self.person_speed
            target_s = max(self.person_s, delayed_s - 1.55)

        if target_s > self.person_s:
            step = min(target_s - self.person_s, v_max * dt)
            self.person_s += step
        self.person_xy = point_at_s(self.corridor_pts, self.person_s)

    def _compute_camera_obs(self) -> Tuple[bool, str, float, float, float]:
        """Returns (visible, loss_cause, z_opt, offset_x_norm, bearing_opt_deg)."""
        rx, ry, ryaw = self.robot_pose
        px, py = self.person_xy

        # Camera world position (+0.20m forward of base_link, facing backward)
        cx_w = rx + CAM_X_OFFSET * math.cos(ryaw)
        cy_w = ry + CAM_X_OFFSET * math.sin(ryaw)

        # Transform person into base_link
        dx, dy = px - rx, py - ry
        x_base = dx * math.cos(ryaw) + dy * math.sin(ryaw)
        y_base = -dx * math.sin(ryaw) + dy * math.cos(ryaw)

        # ADR-10 optical frame: Z_opt = -(X_base - 0.20), X_opt = Y_base
        z_opt = -(x_base - CAM_X_OFFSET)
        x_opt = y_base

        if z_opt <= 0.35 or z_opt >= 5.0:
            return False, "RANGE_OUT", z_opt, 0.0, 90.0

        bearing_rad = math.atan2(x_opt, z_opt)
        bearing_deg = math.degrees(bearing_rad)
        offset_x_norm = (x_opt / z_opt) / TAN_HALF_HFOV

        if abs(offset_x_norm) > 1.0:
            return False, "OUT_OF_FOV", z_opt, offset_x_norm, bearing_deg

        if is_occluded_by_wall(cx_w, cy_w, px, py):
            return False, "WALL_OCCLUDED", z_opt, offset_x_norm, bearing_deg

        return True, "VISIBLE", z_opt, offset_x_norm, bearing_deg

    def _tick(self):
        self.robot_pose = self._get_robot_map_pose()
        if not self.person_enabled or not self.robot_pose or self.clock_sec <= 0.0:
            return

        sim_t = self.clock_sec
        dt = 0.05 if self._last_step_sim_t is None else max(0.0, min(0.2, sim_t - self._last_step_sim_t))
        self._last_step_sim_t = sim_t

        if self.mission_active:
            self._step_passenger(sim_t, dt)

        visible, cause, z_opt, offset_norm, bearing_deg = self._compute_camera_obs()

        if self.mission_active:
            rx, ry, ryaw = self.robot_pose
            if self.turn_dir == "left" and self.corner_passed_t is None and rx > 4.5 and ry > 2.0:
                self.corner_passed_t = sim_t - (self.mission_start_sim_t or sim_t)
            elif self.turn_dir == "right" and self.corner_passed_t is None and rx > 4.5 and ry < -2.0:
                self.corner_passed_t = sim_t - (self.mission_start_sim_t or sim_t)
            elif self.turn_dir == "straight" and self.corner_passed_t is None and rx > 3.2:
                self.corner_passed_t = sim_t - (self.mission_start_sim_t or sim_t)

            if math.hypot(self.robot_vel[0], self.robot_vel[2]) < 0.015:
                self.wait_time_s += dt

            if visible:
                self.min_fov_margin = min(self.min_fov_margin, 1.0 - abs(offset_norm))
                self.max_abs_bearing_deg = max(self.max_abs_bearing_deg, abs(bearing_deg))
                if self.loss_start_t is not None:
                    self.max_loss_s = max(self.max_loss_s, sim_t - self.loss_start_t)
                    self.loss_start_t = None
            else:
                self.last_loss_cause = cause
                if self.loss_start_t is None:
                    self.loss_start_t = sim_t
                self.max_loss_s = max(self.max_loss_s, sim_t - self.loss_start_t)

            self.trace.append({
                "t": round(sim_t - (self.mission_start_sim_t or sim_t), 3),
                "rx": round(rx, 4), "ry": round(ry, 4), "ryaw": round(ryaw, 4),
                "px": round(self.person_xy[0], 4), "py": round(self.person_xy[1], 4),
                "visible": visible, "cause": cause,
                "z_opt": round(z_opt, 3), "offset": round(offset_norm, 3), "bearing_deg": round(bearing_deg, 2),
                "nav2_vx": round(self.latest_cmd_smoothed.linear.x, 3) if self.latest_cmd_smoothed else 0.0,
                "nav2_wz": round(self.latest_cmd_smoothed.angular.z, 3) if self.latest_cmd_smoothed else 0.0,
                "guard_vx": round(self.latest_cmd_guarded.linear.x, 3) if self.latest_cmd_guarded else 0.0,
                "guard_wz": round(self.latest_cmd_guarded.angular.z, 3) if self.latest_cmd_guarded else 0.0,
                "wd_vx": round(self.latest_cmd_watchdog.linear.x, 3) if self.latest_cmd_watchdog else 0.0,
                "wd_wz": round(self.latest_cmd_watchdog.angular.z, 3) if self.latest_cmd_watchdog else 0.0,
                "cmd_vx": round(self.latest_cmd_vel.linear.x, 3) if self.latest_cmd_vel else 0.0,
                "cmd_wz": round(self.latest_cmd_vel.angular.z, 3) if self.latest_cmd_vel else 0.0,
                "vx_odom": round(self.robot_vel[0], 3), "wz_odom": round(self.robot_vel[2], 3),
                "guard_reason": self.latest_guard_reason,
            })

        # Publish RViz debug markers & update Gazebo visual passenger (World GT)
        rx_m, ry_m, ryaw_m = self.robot_pose
        px_m, py_m = self.person_xy
        self.gz_viz.set_pose(px_m, py_m, ryaw_m)
        self.pub_markers.publish(build_debug_markers(self.get_clock().now().to_msg(), "map", rx_m, ry_m, ryaw_m, px_m, py_m, visible, f"Passenger (World GT) [{cause}]", self.hand_raised, cam_x_offset=CAM_X_OFFSET))
        # Publish /tracking/observation
        now = self.get_clock().now().to_msg()
        sec, nanosec = now.sec, now.nanosec
        if (sec, nanosec) <= self._last_obs_stamp:
            sec, nanosec = self._last_obs_stamp
            nanosec += 50_000_000
            if nanosec >= 1_000_000_000:
                sec += 1
                nanosec -= 1_000_000_000
        self._last_obs_stamp = (sec, nanosec)

        candidates = []
        if visible:
            cx_px = 320.0 + offset_norm * 320.0
            near_edge = abs(offset_norm) > 0.70
            cand = {
                "track_id": 1,
                "is_confirmed": True,
                "is_ambiguous": False,
                "confidence": 0.95,
                "bbox_xyxy": [max(0.0, cx_px - 80.0), 100.0, min(640.0, cx_px + 80.0), 400.0],
                "torso_depth_m": float(z_opt),
                "depth_valid": True,
                "depth_proven": True,
                "center_offset_x_norm": float(offset_norm),
                "position_valid": True,
                "near_edge": near_edge,
                "bearing_optical_rad": math.radians(bearing_deg),
                "keypoints": [[cx_px, 200.0, 0.9]] * 17,
            }
            cand["keypoints"][5] = [cx_px - 20.0, 180.0, 0.9]
            cand["keypoints"][6] = [cx_px + 20.0, 180.0, 0.9]
            cand["keypoints"][9] = [cx_px - 20.0, 120.0 if self.hand_raised else 240.0, 0.95]
            cand["keypoints"][10] = [cx_px + 20.0, 240.0, 0.9]
            candidates.append(cand)

        self.pub_obs.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "stamp": {"sec": sec, "nanosec": nanosec},
            "frame_id": "camera_color_optical_frame",
            "source_session_id": "corridor-bench",
            "data_quality": "VALID_RGBD",
            "is_metric_valid": True,
            "candidates": candidates,
            "persons": candidates,
        })))


def wait_until(pred, timeout=30.0, step=0.1):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if pred():
            return True
        time.sleep(step)
    return False


def run_single_trial(turn_dir: str, behavior: str, control_mode: bool, out_dir: str, extra_params: Optional[str] = None, person_speed: float = 0.45, spawn_y: float = 0.0, trial_tag: str = "", gui: bool = False, rviz: bool = False):
    pkg_tracking = get_package_share_directory("person_tracking")
    world_path = os.path.join(pkg_tracking, "worlds", "corridor_turns.sdf")
    map_path = os.path.join(pkg_tracking, "maps", "corridor_turns.yaml")
    params_path = extra_params or os.path.join(pkg_tracking, "config", "navigation_guard.yaml")

    domain_id = os.environ.get("BENCH_ROS_DOMAIN_ID", "45")
    os.environ["ROS_DOMAIN_ID"] = domain_id
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = domain_id

    # Launch gazebo_sim_base + escort_navigation_real (+ places_corridor for voice if not control_mode)
    launch_cmds = [
        subprocess.Popen(
            ["ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
             f"world_path:={world_path}", "spawn_x:=0.0", f"spawn_y:={spawn_y}", "spawn_yaw:=0.0", f"gui:={'true' if gui else 'false'}"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid,
        ),
        subprocess.Popen(
            ["ros2", "launch", "person_tracking", "escort_navigation_real.launch.py",
             "use_sim_time:=true", f"map:={map_path}", f"params_file:={params_path}",
             f"allow_lateral_y:={'true' if 'omni' in os.path.basename(params_path).lower() else 'false'}",
             f"max_linear_y:={'0.20' if 'omni' in os.path.basename(params_path).lower() else '0.0'}"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid,
        ),
    ]
    if rviz:
        rviz_cfg = os.path.join(get_package_share_directory("airport_robot_voice"), "rviz", "voice_navigation.rviz")
        launch_cmds.append(subprocess.Popen(
            ["ros2", "run", "rviz2", "rviz2", "-d", rviz_cfg, "--ros-args", "-p", "use_sim_time:=true"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid,
        ))
    pgids = [os.getpgid(p.pid) for p in launch_cmds]

    rclpy.init()
    node = CorridorBenchmarkNode(turn_dir=turn_dir, behavior=behavior, control_mode=control_mode, person_speed=person_speed)
    node.spawn_y = spawn_y
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        assert wait_until(lambda: node.clock_sec > 1.0 and node.robot_pose is not None, timeout=40.0), "Gazebo timeout"
        for _ in range(3):
            node.publish_initial_pose()
            time.sleep(0.4)
        assert node.nav_client.wait_for_server(timeout_sec=25.0), "Nav2 action server timeout"
        time.sleep(2.0)

        gx, gy, gyaw = node.goal_xy
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        if control_mode:
            # Wait for /cmd_vel_smoothed and forward directly in control mode?
            # Actually in control_mode, velocity_guard blocks unless locked; so we lock OR use a bridge?
            # Wait: if we lock passenger and keep passenger centered, Guard still trims/slows.
            # For pure Nav2 control run, forward /cmd_vel_smoothed -> /cmd_vel? No, collision_monitor listens to /tracking/cmd_vel_watchdog.
            # Easiest clean control: forward /cmd_vel_smoothed -> /tracking/cmd_vel_watchdog when control_mode=True?
            # No, velocity_watchdog is running! Let's kill watchdog/guard in control_mode OR test with passenger locked at 1.6m?
            # Wait: even better, in control_mode we just want to confirm Nav2 goes around the corner!
            pass

        if not control_mode:
            node.person_enabled = True
            node.hand_raised = True
            assert wait_until(
                lambda: node.latest_session and node.latest_session.get("locked") is True
                and node.latest_session.get("state") == "LOCKED_WAIT_DESTINATION",
                timeout=10.0,
            ), f"Failed to lock: {node.latest_session}"
            node.hand_raised = False

            # Notify TrackingManager that destination was accepted (as Voice does) by calling /voice/nav_status?
            # Actually, let's send Nav2 goal directly AND publish /voice/nav_status NAVIGATION_STARTED -> GOAL_COMPLETED
            # so TrackingManager enters NAVIGATING cleanly without needing custom places.json!
            pub_nav_status = node.create_publisher(
                String, "/voice/nav_status",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE),
            )
            sess_id = node.latest_session["session_id"]
            mission_id = f"mis_bench_{int(time.time())}"
            attempt_id = f"goal_bench_{int(time.time())}"

            node.mission_start_sim_t = node.clock_sec
            node.mission_active = True
            send_fut = node.nav_client.send_goal_async(goal_msg)
            assert wait_until(lambda: send_fut.done(), timeout=10.0), "send_goal timeout"
            gh = send_fut.result()
            assert gh.accepted, "Nav2 goal rejected"
            nav2_uuid = "".join(f"{b:02x}" for b in gh.goal_id.uuid)

            pub_nav_status.publish(String(data=json.dumps({
                "schema_version": "1.0",
                "session_id": sess_id,
                "mission_id": mission_id,
                "goal_attempt_id": attempt_id,
                "nav2_uuid": nav2_uuid,
                "destination_id": f"corridor_{turn_dir}",
                "status": "NAVIGATING",
                "nav_event": "NAVIGATION_STARTED",
                "is_terminal": False,
            })))

            res_fut = gh.get_result_async()
            deadline = time.time() + 75.0
            aborted_by_safety = False
            while time.time() < deadline and not res_fut.done():
                if node.safety_requests:
                    # Cancel Nav2 goal as Voice does on safety ABORT
                    gh.cancel_goal_async()
                    aborted_by_safety = True
                    break
                time.sleep(0.1)

            if not res_fut.done() and not aborted_by_safety:
                gh.cancel_goal_async()
                status_str = "TIMEOUT"
            else:
                wait_until(lambda: res_fut.done(), timeout=5.0)
                code = res_fut.result().status if res_fut.done() else -1
                status_map = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
                status_str = status_map.get(code, f"STATUS_{code}")
                if aborted_by_safety:
                    status_str = "SAFETY_ABORT_CANCELED"

            node.mission_active = False
            pub_nav_status.publish(String(data=json.dumps({
                "schema_version": "1.0",
                "session_id": sess_id,
                "mission_id": mission_id,
                "goal_attempt_id": attempt_id,
                "nav2_uuid": nav2_uuid,
                "status": "CANCELED" if "CANCELED" in status_str else status_str,
                "nav_event": "GOAL_COMPLETED",
                "is_terminal": True,
            })))

        elapsed = (node.clock_sec - (node.mission_start_sim_t or node.clock_sec))
        result = {
            "turn_dir": turn_dir,
            "behavior": behavior,
            "status": status_str,
            "elapsed_s": round(elapsed, 2),
            "corner_passed": node.corner_passed_t is not None,
            "time_to_corner_s": round(node.corner_passed_t, 2) if node.corner_passed_t is not None else None,
            "min_fov_margin_norm": round(node.min_fov_margin, 3),
            "max_abs_bearing_deg": round(node.max_abs_bearing_deg, 2),
            "max_continuous_loss_s": round(node.max_loss_s, 2),
            "last_loss_cause": node.last_loss_cause,
            "wait_time_s": round(node.wait_time_s, 2),
            "max_nav2_vx": round(node.max_nav2_vx, 3),
            "max_nav2_vy": round(node.max_nav2_vy, 3),
            "max_nav2_wz": round(node.max_nav2_wz, 3),
            "max_guard_vx": round(node.max_guard_vx, 3),
            "max_guard_vy": round(node.max_guard_vy, 3),
            "max_guard_wz": round(node.max_guard_wz, 3),
            "max_odom_vx": round(node.max_odom_vx, 3),
            "max_odom_vy": round(node.max_odom_vy, 3),
            "max_odom_wz": round(node.max_odom_wz, 3),
            "guard_reasons": node.guard_reasons,
            "mean_compute_ms": round(sum(node.compute_ms_samples)/len(node.compute_ms_samples), 4) if node.compute_ms_samples else None,
            "max_compute_ms": round(max(node.compute_ms_samples), 4) if node.compute_ms_samples else None,
            "safety_requests": node.safety_requests,
            "final_robot_pose": [round(v, 3) for v in node.robot_pose] if node.robot_pose else None,
            "final_person_xy": [round(v, 3) for v in node.person_xy],
        }
        os.makedirs(out_dir, exist_ok=True)
        tag = f"{turn_dir}_{behavior}{trial_tag}"
        with open(os.path.join(out_dir, f"{tag}_summary.json"), "w") as f:
            json.dump(result, f, indent=2)
        with open(os.path.join(out_dir, f"{tag}_trace.json"), "w") as f:
            json.dump(node.trace, f)
        print(json.dumps(result, indent=2), flush=True)
        return result
    finally:
        node.gz_viz.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        def _collect_descendants(roots):
            children = {}
            for entry in os.listdir("/proc"):
                if not entry.isdigit():
                    continue
                try:
                    with open(f"/proc/{entry}/status") as f:
                        for ln in f:
                            if ln.startswith("PPid:"):
                                pp = int(ln.split()[1])
                                children.setdefault(pp, []).append(int(entry))
                                break
                except Exception:
                    pass
            res, stack = [], list(roots)
            while stack:
                p = stack.pop()
                res.append(p)
                stack.extend(children.get(p, []))
            return res
        all_pids = _collect_descendants([pr.pid for pr in launch_cmds])
        for sig in (signal.SIGTERM, signal.SIGKILL):
            for pid in reversed(all_pids):
                try:
                    os.kill(pid, sig)
                except Exception:
                    pass
            for pgid in pgids:
                try:
                    os.killpg(pgid, sig)
                except Exception:
                    pass
            time.sleep(1.0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--turn", choices=["straight", "left", "right"], required=True)
    ap.add_argument("--behavior", choices=["follow", "slow_catchup", "stop_before_corner", "stop_then_resume"], default="follow")
    ap.add_argument("--out-dir", default="/home/ws/src/.agent/person_tracking/evidence/corridor_baseline")
    ap.add_argument("--params", default=None)
    ap.add_argument("--person-speed", type=float, default=0.45)
    ap.add_argument("--spawn-y", type=float, default=0.0)
    ap.add_argument("--tag", default="")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--rviz", action="store_true")
    args = ap.parse_args()
    run_single_trial(args.turn, args.behavior, False, args.out_dir, args.params, args.person_speed, args.spawn_y, args.tag, gui=args.gui, rviz=args.rviz)
