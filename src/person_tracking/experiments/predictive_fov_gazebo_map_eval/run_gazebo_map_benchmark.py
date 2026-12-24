#!/usr/bin/env python3
"""Master Gazebo + Nav2 MPPI Omni evaluation runner on the full 22_10_c7 World
(ROS_DOMAIN_ID=42).

Logs synchronized time-series data and all 20 Section-8 metrics per trial,
checkpointed to results/trials/<combo_id>__<mode>__s<seed>.json.

Zero modifications to production code. Cleans up only processes spawned by itself.
"""

import argparse
from collections import Counter
import heapq
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
import tf2_ros

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from scenarios_22c7 import COMBO_MAP, COMBOS, ROUTES, RouteSpec, ScenarioCombo  # noqa: E402

RESULTS_DIR = os.path.join(THIS_DIR, "results")
TRIALS_DIR = os.path.join(RESULTS_DIR, "trials")
os.makedirs(TRIALS_DIR, exist_ok=True)

SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
WORLD_SDF = os.path.join(THIS_DIR, "worlds", "airport_22_10_c7.sdf")
MAP_YAML = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")
EXP_LAUNCH = os.path.join(THIS_DIR, "experimental_escort_22c7.launch.py")

HFOV_DEG = 60.0
TAN_HALF_HFOV = math.tan(math.radians(HFOV_DEG / 2.0))
CAM_X_OFFSET = 0.20


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Map22C7Geometry:
    """Exact 22_10_c7 occupancy grid geometry for wall-occlusion raycast and
    free-space passenger clamping (passenger never clips walls)."""

    def __init__(self, pgm_path: str = MAP_PGM, res: float = 0.05):
        arr = np.array(Image.open(pgm_path))
        self.H, self.W = arr.shape
        self.res = res
        self.occ = arr < 100
        self.free = arr >= 250
        self.dist_nonfree_m = distance_transform_edt(self.free) * res
        self._path_cache: Dict[Tuple, List[Tuple[float, float]]] = {}

    def plan_free_centerline(
        self, start_xy: Tuple[float, float], goal_xy: Tuple[float, float], stride: int = 2
    ) -> List[Tuple[float, float]]:
        """Deterministic clearance-weighted A* strictly inside free space of 22_10_c7.pgm.
        Guarantees identical, wall-free corridor centerline for the cooperative passenger
        across all modes and seeds (never affected by costmap startup race conditions)."""
        key = (round(start_xy[0], 2), round(start_xy[1], 2), round(goal_xy[0], 2), round(goal_xy[1], 2))
        if key in self._path_cache:
            return self._path_cache[key]

        sr, sc = self.world_to_rc(*start_xy)
        gr, gc = self.world_to_rc(*goal_xy)
        sr, sc = (sr // stride) * stride, (sc // stride) * stride
        gr, gc = (gr // stride) * stride, (gc // stride) * stride

        pq = [(0.0, sr, sc)]
        g_cost = {(sr, sc): 0.0}
        parent: Dict[Tuple[int, int], Tuple[int, int]] = {}
        dirs = [
            (stride, 0, 1.0), (-stride, 0, 1.0), (0, stride, 1.0), (0, -stride, 1.0),
            (stride, stride, 1.414), (stride, -stride, 1.414), (-stride, stride, 1.414), (-stride, -stride, 1.414),
        ]
        found = False
        while pq:
            _, r, c = heapq.heappop(pq)
            if abs(r - gr) <= stride and abs(c - gc) <= stride:
                gr, gc = r, c
                found = True
                break
            cg = g_cost[(r, c)]
            for dr, dc, step_c in dirs:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < self.H and 0 <= nc < self.W):
                    continue
                if not self.free[nr, nc]:
                    continue
                clr = float(self.dist_nonfree_m[nr, nc])
                if clr < 0.25:
                    continue
                # Mild preference for corridor centerline (higher clearance)
                pen = 0.0 if clr >= 0.85 else (0.85 - clr) * 6.0
                ng = cg + step_c * (1.0 + pen)
                if ng < g_cost.get((nr, nc), 1e18):
                    g_cost[(nr, nc)] = ng
                    parent[(nr, nc)] = (r, c)
                    h = math.hypot(nr - gr, nc - gc) / stride
                    heapq.heappush(pq, (ng + h, nr, nc))

        if not found:
            pts = [start_xy, goal_xy]
        else:
            raw = []
            cur = (gr, gc)
            while cur in parent:
                raw.append(cur)
                cur = parent[cur]
            raw.append((sr, sc))
            raw.reverse()
            # Convert to world & gently smooth (3-point moving average keeping free)
            pts = [((c + 0.5) * self.res, (self.H - 1 - r + 0.5) * self.res) for r, c in raw]
            for _ in range(3):
                sm = [pts[0]]
                for k in range(1, len(pts) - 1):
                    nx = 0.25 * pts[k - 1][0] + 0.5 * pts[k][0] + 0.25 * pts[k + 1][0]
                    ny = 0.25 * pts[k - 1][1] + 0.5 * pts[k][1] + 0.25 * pts[k + 1][1]
                    sm.append((nx, ny) if self.clearance_at(nx, ny) >= 0.25 else pts[k])
                sm.append(pts[-1])
                pts = sm
        self._path_cache[key] = pts
        return pts

    def world_to_rc(self, x: float, y: float) -> Tuple[int, int]:
        c = int(math.floor(x / self.res))
        r = self.H - 1 - int(math.floor(y / self.res))
        return r, c

    def clearance_at(self, x: float, y: float) -> float:
        r, c = self.world_to_rc(x, y)
        if 0 <= r < self.H and 0 <= c < self.W:
            return float(self.dist_nonfree_m[r, c])
        return 0.0

    def is_free(self, x: float, y: float) -> bool:
        r, c = self.world_to_rc(x, y)
        return (0 <= r < self.H and 0 <= c < self.W) and bool(self.free[r, c])

    def is_wall_occluded(self, x1: float, y1: float, x2: float, y2: float) -> bool:
        """Raycast segment against true occupied wall pixels (matches Gazebo 2.20 m walls)."""
        dist = math.hypot(x2 - x1, y2 - y1)
        steps = max(2, int(math.ceil(dist / (self.res * 0.8))))
        for i in range(1, steps):
            u = i / steps
            r, c = self.world_to_rc(x1 + u * (x2 - x1), y1 + u * (y2 - y1))
            if not (0 <= r < self.H and 0 <= c < self.W):
                return True
            if self.occ[r, c]:
                return True
        return False


def polyline_cumlen(pts: List[Tuple[float, float]]) -> List[float]:
    cum = [0.0]
    for i in range(1, len(pts)):
        cum.append(cum[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    return cum


def sample_polyline(pts: List[Tuple[float, float]], cum: List[float], s: float) -> Tuple[float, float, float]:
    if s <= 0.0:
        dx, dy = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
        return pts[0][0], pts[0][1], math.atan2(dy, dx)
    if s >= cum[-1]:
        dx, dy = pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]
        return pts[-1][0], pts[-1][1], math.atan2(dy, dx)
    lo, hi = 0, len(cum) - 2
    while lo < hi:
        mid = (lo + hi) // 2
        if cum[mid + 1] < s:
            lo = mid + 1
        else:
            hi = mid
    seg = max(1e-9, cum[lo + 1] - cum[lo])
    u = max(0.0, min(1.0, (s - cum[lo]) / seg))
    dx, dy = pts[lo + 1][0] - pts[lo][0], pts[lo + 1][1] - pts[lo][1]
    return pts[lo][0] + u * dx, pts[lo][1] + u * dy, math.atan2(dy, dx)


def project_polyline_s(pts: List[Tuple[float, float]], cum: List[float], x: float, y: float) -> float:
    best_s, best_d2 = 0.0, float("inf")
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        u = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg2))
        d2 = (x - (ax + u * dx)) ** 2 + (y - (ay + u * dy)) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = cum[i] + u * math.sqrt(seg2)
    return best_s


class GazeboMapEvalDriver(Node):
    def __init__(
        self,
        combo: ScenarioCombo,
        route: RouteSpec,
        gmap: Map22C7Geometry,
        seed: int,
    ):
        super().__init__(
            "gazebo_22c7_eval_driver",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)],
        )
        self.combo = combo
        self.route = route
        self.gmap = gmap
        self.rng = np.random.default_rng(seed)

        qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_obs = self.create_publisher(String, "/tracking/observation", qos_rel)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_nav_status = self.create_publisher(String, "/voice/nav_status", qos_tl)
        self.plan_client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.clock_sec = 0.0
        self.global_costmap_ready = False
        self.robot_pose_map: Optional[Tuple[float, float, float]] = None
        self.latest_odom_twist: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.latest_smoothed: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.latest_guarded: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.latest_cmd_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.latest_session: Optional[dict] = None
        self.latest_guard_status: Optional[dict] = None
        self.safety_requests: List[dict] = []

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 30)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self._on_smoothed, 30)
        self.create_subscription(Twist, "/tracking/cmd_vel_guarded", self._on_guarded, 30)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 30)
        self.create_subscription(String, "/tracking/session_state", self._on_session, qos_tl)
        self.create_subscription(String, "/tracking/safety_request", self._on_safety, qos_rel)
        self.create_subscription(String, "/tracking/guard_status", self._on_guard_status, 30)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_global_costmap, qos_tl)

        # Deterministic free-space centerline on 22_10_c7.pgm (identical across all modes/seeds)
        sx, sy, syaw = route.start_pose
        # Prepend approach stub of length init_dist_m behind start_pose (verified free>=0.30m for all 12 combos)
        stub_len = max(1.25, combo.init_dist_m)
        back_x = sx - stub_len * math.cos(syaw)
        back_y = sy - stub_len * math.sin(syaw)
        core_pts = gmap.plan_free_centerline(route.start_pose[:2], route.goal_pose[:2])
        self.ref_pts = [(back_x, back_y)] + core_pts
        self.ref_cum = polyline_cumlen(self.ref_pts)
        self.start_s = project_polyline_s(self.ref_pts, self.ref_cum, sx, sy)
        self.person_s = max(0.0, self.start_s - combo.init_dist_m)
        px0, py0, tang0 = sample_polyline(self.ref_pts, self.ref_cum, self.person_s)
        if abs(combo.lat_bias_m) > 1e-4:
            for frac in (1.0, 0.8, 0.6, 0.4, 0.0):
                tx = px0 - (combo.lat_bias_m * frac) * math.sin(tang0)
                ty = py0 + (combo.lat_bias_m * frac) * math.cos(tang0)
                if gmap.clearance_at(tx, ty) >= 0.32:
                    px0, py0 = tx, ty
                    break
        self.person_xy = (px0, py0)
        self.person_enabled = False
        self.hand_raised = False
        self.mission_active = False
        self.mission_start_t: Optional[float] = None
        self.last_step_t: Optional[float] = None
        self._last_stamp = (0, 0)
        self.trace: List[dict] = []
        self.compute_ms_samples: List[float] = []
        self.guard_reasons: Counter = Counter()

        self.timer = self.create_timer(0.05, self._on_tick)

    def _on_clock(self, msg: Clock):
        self.clock_sec = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_global_costmap(self, msg: OccupancyGrid):
        # Verify static map obstacles are actually populated (>100 lethal cells)
        if not self.global_costmap_ready and msg.data:
            lethal = sum(1 for v in msg.data[::4] if v >= 99)
            if lethal > 50:
                self.global_costmap_ready = True

    def _on_odom(self, msg: Odometry):
        tw = msg.twist.twist
        self.latest_odom_twist = (float(tw.linear.x), float(tw.linear.y), float(tw.angular.z))
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            t = tf.transform.translation
            self.robot_pose_map = (t.x, t.y, yaw_from_quat(tf.transform.rotation))
        except Exception:
            pass

    def _on_smoothed(self, msg: Twist):
        self.latest_smoothed = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

    def _on_guarded(self, msg: Twist):
        self.latest_guarded = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

    def _on_cmd_vel(self, msg: Twist):
        self.latest_cmd_vel = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

    def _on_session(self, msg: String):
        try:
            self.latest_session = json.loads(msg.data)
        except Exception:
            pass

    def _on_safety(self, msg: String):
        try:
            self.safety_requests.append(json.loads(msg.data))
        except Exception:
            pass

    def _on_guard_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.latest_guard_status = d
            if self.mission_active:
                self.guard_reasons[d.get("reason_code", "UNK")] += 1
                cm = d.get("compute_ms")
                if isinstance(cm, (int, float)):
                    self.compute_ms_samples.append(float(cm))
        except Exception:
            pass

    def publish_initial_pose(self):
        sx, sy, syaw = self.route.start_pose
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = sx
        msg.pose.pose.position.y = sy
        msg.pose.pose.orientation.z = math.sin(syaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(syaw / 2.0)
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.05
        self.pub_pose.publish(msg)

    def _step_passenger(self, rx: float, ry: float, rel_t: float, dt: float):
        """Fair cooperative passenger model walking smoothly along the fixed corridor
        centerline arc-length person_s (never cuts diagonally through corner walls,
        never chases camera yaw, driven solely by corridor progress & time)."""
        c = self.combo
        if c.stop_window_sec[1] > c.stop_window_sec[0] and c.stop_window_sec[0] <= rel_t <= c.stop_window_sec[1]:
            return  # Paused inside scheduled stop window

        rob_s = project_polyline_s(self.ref_pts, self.ref_cum, rx, ry)
        tgt_s = max(0.0, rob_s - 1.35)
        if dt > 0.0:
            ds = tgt_s - self.person_s
            if abs(ds) > 0.02:
                max_step = c.person_speed * dt
                self.person_s += max(-max_step, min(max_step, ds))

        cx_c, cy_c, tang = sample_polyline(self.ref_pts, self.ref_cum, self.person_s)

        # Lateral offset from corridor centerline (bias + sinusoidal sway), clamped safely inside corridor
        lat = c.lat_bias_m
        if c.swerve_amp_m > 0.0:
            lat += c.swerve_amp_m * math.sin(2.0 * math.pi * c.swerve_freq_hz * rel_t)

        tx, ty = cx_c, cy_c
        if abs(lat) > 1e-4:
            for frac in (1.0, 0.85, 0.70, 0.55, 0.40, 0.20, 0.0):
                cx_t = cx_c - (lat * frac) * math.sin(tang)
                cy_t = cy_c + (lat * frac) * math.cos(tang)
                if self.gmap.clearance_at(cx_t, cy_t) >= 0.30:
                    tx, ty = cx_t, cy_t
                    break

        # Move smoothly toward corridor-local target (tx, ty) respecting speed limit
        px, py = self.person_xy
        dx, dy = tx - px, ty - py
        dist = math.hypot(dx, dy)
        if dist > 0.02 and dt > 0.0:
            step = min(dist, max(c.person_speed, 0.40) * dt)
            npx = px + (dx / dist) * step
            npy = py + (dy / dist) * step
            if self.gmap.is_free(npx, npy):
                self.person_xy = (npx, npy)
            elif self.gmap.is_free(tx, ty):
                self.person_xy = (tx, ty)

    def _on_tick(self):
        if not self.person_enabled or self.robot_pose_map is None:
            return
        rx, ry, ryaw = self.robot_pose_map
        t_sim = self.clock_sec
        dt = 0.05 if self.last_step_t is None else max(0.0, min(0.15, t_sim - self.last_step_t))
        self.last_step_t = t_sim

        rel_t = (t_sim - self.mission_start_t) if (self.mission_active and self.mission_start_t is not None) else 0.0
        if self.mission_active:
            self._step_passenger(rx, ry, rel_t, dt)

        px, py = self.person_xy
        dx, dy = px - rx, py - ry
        x_base = dx * math.cos(ryaw) + dy * math.sin(ryaw)
        y_base = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
        z_opt = CAM_X_OFFSET - x_base
        x_opt = y_base

        cx_w = rx + CAM_X_OFFSET * math.cos(ryaw)
        cy_w = ry + CAM_X_OFFSET * math.sin(ryaw)

        offset_gt = (x_opt / z_opt) / TAN_HALF_HFOV if z_opt > 0.05 else (99.0 if x_opt >= 0 else -99.0)
        loss_geom = (z_opt <= 0.0) or (abs(offset_gt) > 1.0)
        loss_depth = (z_opt <= 0.40) or (z_opt >= 5.0)
        loss_wall = self.gmap.is_wall_occluded(cx_w, cy_w, px, py)
        geom_visible = (not loss_geom) and (not loss_depth) and (not loss_wall)

        # Controlled sensor drop / invalid observation ONLY during active mission
        c = self.combo
        loss_drop = bool(self.mission_active and c.frame_drop_prob > 0.0 and self.rng.random() < c.frame_drop_prob)
        loss_invalid = bool(
            self.mission_active and geom_visible and (not loss_drop)
            and c.invalid_obs_prob > 0.0 and self.rng.random() < c.invalid_obs_prob
        )
        obs_usable = geom_visible and (not loss_drop) and (not loss_invalid)

        now = self.get_clock().now().to_msg()
        sec, nsec = now.sec, now.nanosec
        if (sec, nsec) <= self._last_stamp:
            sec, nsec = self._last_stamp
            nsec += 50_000_000
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
        self._last_stamp = (sec, nsec)

        cands = []
        if geom_visible and not loss_drop:
            if loss_invalid:
                cx_px = max(0.0, min(640.0, 320.0 + offset_gt * 320.0))
                cands.append({
                    "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.90,
                    "torso_depth_m": None, "depth_valid": False, "depth_proven": False,
                    "center_offset_x_norm": max(-0.99, min(0.99, float(offset_gt))),
                    "position_valid": True, "near_edge": abs(offset_gt) > 0.70,
                    "keypoints": _make_kp(cx_px, self.hand_raised),
                })
            else:
                d_meas = float(z_opt)
                e_meas = float(offset_gt)
                if self.mission_active and c.noise_depth_std > 0.0:
                    d_meas = max(0.45, d_meas + float(self.rng.normal(0.0, c.noise_depth_std)))
                if self.mission_active and c.noise_offset_std > 0.0:
                    e_meas = max(-0.99, min(0.99, e_meas + float(self.rng.normal(0.0, c.noise_offset_std))))
                cx_px = max(0.0, min(640.0, 320.0 + e_meas * 320.0))
                cands.append({
                    "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.95,
                    "torso_depth_m": d_meas, "depth_valid": True, "depth_proven": True,
                    "center_offset_x_norm": e_meas, "position_valid": True,
                    "near_edge": abs(e_meas) > 0.70,
                    "keypoints": _make_kp(cx_px, self.hand_raised),
                })

        self.pub_obs.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "stamp": {"sec": sec, "nanosec": nsec},
            "frame_id": "camera_color_optical_frame",
            "source_session_id": "gz-22c7-eval",
            "camera_ready": True,
            "data_quality": "VALID_RGBD",
            "is_metric_valid": True,
            "candidates": cands,
        })))

        if self.mission_active and self.mission_start_t is not None:
            gs = self.latest_guard_status or {}
            p_dbg = gs.get("pred_debug") or {}
            fsm_st = (self.latest_session or {}).get("state", "UNKNOWN")
            self.trace.append({
                "t": round(rel_t, 3),
                "dt": round(dt, 4),
                "rx": round(rx, 3), "ry": round(ry, 3), "ryaw": round(ryaw, 4),
                "px": round(px, 3), "py": round(py, 3),
                "dist": round(z_opt, 3),
                "offset": round(max(-2.0, min(2.0, offset_gt)), 4),
                "geom_visible": geom_visible,
                "obs_usable": obs_usable,
                "loss_geom": loss_geom,
                "loss_depth": loss_depth,
                "loss_wall": loss_wall,
                "loss_drop": loss_drop,
                "loss_invalid": loss_invalid,
                "nav_vx": round(self.latest_smoothed[0], 4),
                "nav_vy": round(self.latest_smoothed[1], 4),
                "nav_wz": round(self.latest_smoothed[2], 4),
                "gd_vx": round(self.latest_guarded[0], 4),
                "gd_vy": round(self.latest_guarded[1], 4),
                "gd_wz": round(self.latest_guarded[2], 4),
                "cm_vx": round(self.latest_cmd_vel[0], 4),
                "cm_vy": round(self.latest_cmd_vel[1], 4),
                "cm_wz": round(self.latest_cmd_vel[2], 4),
                "od_vx": round(self.latest_odom_twist[0], 4),
                "od_vy": round(self.latest_odom_twist[1], 4),
                "od_wz": round(self.latest_odom_twist[2], 4),
                "fsm": fsm_st,
                "reason": gs.get("reason_code", "UNKNOWN"),
                "compute_ms": gs.get("compute_ms", 0.0),
                "pred_max_off": gs.get("predicted_max_offset", 0.0),
                "sel_sv": p_dbg.get("sel_sv"),
                "sel_w_tag": p_dbg.get("sel_w_tag"),
                "num_cands": p_dbg.get("num_candidates"),
                "num_valid": p_dbg.get("num_valid"),
            })


def _make_kp(cx_px: float, hand_up: bool):
    kp = [[cx_px, 200.0, 0.9]] * 17
    kp[5] = [cx_px - 20.0, 180.0, 0.9]
    kp[6] = [cx_px + 20.0, 180.0, 0.9]
    kp[9] = [cx_px - 20.0, 120.0 if hand_up else 240.0, 0.95]
    kp[10] = [cx_px + 20.0, 240.0, 0.9]
    return kp


def wait_until(pred, timeout=45.0, step=0.1) -> bool:
    dl = time.time() + timeout
    while time.time() < dl:
        if pred():
            return True
        time.sleep(step)
    return False


def _cleanup(procs, pgids):
    children = {}
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/status") as f:
                for ln in f:
                    if ln.startswith("PPid:"):
                        children.setdefault(int(ln.split()[1]), []).append(int(entry))
                        break
        except Exception:
            pass
    all_pids, stack = [], [p.pid for p in procs]
    while stack:
        p = stack.pop()
        all_pids.append(p)
        stack.extend(children.get(p, []))
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for pid in reversed(all_pids):
            try:
                os.kill(pid, sig)
            except Exception:
                pass
        for pg in pgids:
            try:
                os.killpg(pg, sig)
            except Exception:
                pass
        time.sleep(1.0)


def compute_trial_metrics(
    combo: ScenarioCombo,
    route: RouteSpec,
    mode: str,
    seed: int,
    status: str,
    elapsed_sim_s: float,
    elapsed_wall_s: float,
    cmd_vel_pubs: List[str],
    tr: List[dict],
    compute_ms: List[float],
    guard_reasons: Dict[str, int],
    gmap: Map22C7Geometry,
) -> Dict:
    """Compute all 20 Section-8 metrics explicitly from synchronized trace."""
    n = len(tr)
    dur_s = max(0.05, sum(x["dt"] for x in tr))

    # 1-3. Path length traveled by robot (from AMCL map pose)
    dist_traveled = 0.0
    for i in range(1, n):
        dist_traveled += math.hypot(tr[i]["rx"] - tr[i - 1]["rx"], tr[i]["ry"] - tr[i - 1]["ry"])

    # 4-8. Stop event & duration accounting (commanded zero after Guard/Collision Monitor while Nav2 requests motion)
    # Explicit definition: robot stop tick = hypot(cm_vx, cm_vy) < 1e-3 and abs(cm_wz) < 1e-3
    # Classified by Guard reason code:
    #   - fov_conflict : NAV2_EDGE_TURNING_CONFLICT_STOP or ESCORT_PREDICTIVE_FOV_WAIT
    #   - distance     : DISTANCE_EXCEEDED_STOP or DISTANCE_STOP_LATCHED
    #   - other_safety : waiting/gate closed/collision monitor zeroing while Guard output > 0
    stop_all_s = stop_fov_s = stop_dist_s = stop_other_s = 0.0
    stop_all_ev = stop_fov_ev = stop_dist_ev = stop_other_ev = 0
    prev_stop = prev_fov = prev_dist = prev_oth = False

    # 9-13. Separated observation-loss accounting & recovery time
    geom_loss_s = depth_loss_s = wall_loss_s = drop_loss_s = inv_loss_s = unobs_s = 0.0
    geom_loss_ev = wall_loss_ev = unobs_ev = 0
    prev_geom = prev_wall = prev_unobs = False
    unobs_start_t = None
    recovery_times: List[float] = []

    # 14-20. Offsets, deviations, TV, candidate switches, safety violations
    vis_offs: List[float] = []
    yaw_devs: List[float] = []
    vx_devs: List[float] = []
    dvx_list: List[float] = []
    dwz_list: List[float] = []
    cand_switches = 0
    prev_cand_key = None
    vel_limit_viol = 0
    collision_ticks = 0

    for i, x in enumerate(tr):
        dt = x["dt"]
        r = x["reason"]

        # Guard output speed limit check
        if x["gd_vx"] < -1e-4 or x["gd_vx"] > 0.3005 or abs(x["gd_vy"]) > 0.2005 or abs(x["gd_wz"]) > 0.2005:
            vel_limit_viol += 1
        if gmap.clearance_at(x["rx"], x["ry"]) < 0.20:
            collision_ticks += 1

        is_stop = (math.hypot(x["cm_vx"], x["cm_vy"]) < 1e-3 and abs(x["cm_wz"]) < 1e-3)
        is_fov_stop = r in ("NAV2_EDGE_TURNING_CONFLICT_STOP", "ESCORT_PREDICTIVE_FOV_WAIT")
        is_dist_stop = r in ("DISTANCE_EXCEEDED_STOP", "DISTANCE_STOP_LATCHED")
        is_oth_stop = is_stop and (not is_fov_stop) and (not is_dist_stop)

        if is_stop:
            stop_all_s += dt
            if not prev_stop:
                stop_all_ev += 1
        if is_fov_stop:
            stop_fov_s += dt
            if not prev_fov:
                stop_fov_ev += 1
        if is_dist_stop:
            stop_dist_s += dt
            if not prev_dist:
                stop_dist_ev += 1
        if is_oth_stop:
            stop_other_s += dt
            if not prev_oth:
                stop_other_ev += 1
        prev_stop, prev_fov, prev_dist, prev_oth = is_stop, is_fov_stop, is_dist_stop, is_oth_stop

        # Observation losses
        if x["geom_visible"]:
            vis_offs.append(abs(x["offset"]))
        if x["loss_geom"]:
            geom_loss_s += dt
            if not prev_geom:
                geom_loss_ev += 1
        if x["loss_depth"]:
            depth_loss_s += dt
        if x["loss_wall"]:
            wall_loss_s += dt
            if not prev_wall:
                wall_loss_ev += 1
        if x["loss_drop"]:
            drop_loss_s += dt
        if x["loss_invalid"]:
            inv_loss_s += dt
        is_unobs = not x["obs_usable"]
        if is_unobs:
            unobs_s += dt
            if not prev_unobs:
                unobs_ev += 1
                unobs_start_t = x["t"]
        else:
            if prev_unobs and unobs_start_t is not None:
                recovery_times.append(x["t"] - unobs_start_t)
                unobs_start_t = None
        prev_geom, prev_wall, prev_unobs = x["loss_geom"], x["loss_wall"], is_unobs

        # Command deviations: clamped Nav2 input vs Guard output (NOT odom!)
        nav_vx_cl = max(0.0, min(0.30, x["nav_vx"]))
        nav_wz_cl = max(-0.20, min(0.20, x["nav_wz"]))
        vx_devs.append(abs(x["gd_vx"] - nav_vx_cl))
        yaw_devs.append(abs(x["gd_wz"] - nav_wz_cl))

        if i > 0:
            dvx_list.append(abs(x["gd_vx"] - tr[i - 1]["gd_vx"]))
            dwz_list.append(abs(x["gd_wz"] - tr[i - 1]["gd_wz"]))

        # Candidate level switches (when predictive debug active)
        if x["sel_w_tag"] is not None:
            ck = (x["sel_sv"], x["sel_w_tag"])
            if prev_cand_key is not None and ck != prev_cand_key:
                cand_switches += 1
            prev_cand_key = ck
        else:
            prev_cand_key = None

    if prev_unobs and unobs_start_t is not None and tr:
        recovery_times.append(tr[-1]["t"] - unobs_start_t)

    ct_arr = np.array(compute_ms) if compute_ms else np.array([0.0])
    vis_arr = np.array(vis_offs) if vis_offs else np.array([0.0])

    return {
        "combo_id": combo.combo_id,
        "route_id": route.route_id,
        "route_category": route.category,
        "behavior": combo.behavior,
        "mode": mode,
        "seed": seed,
        "status": status,
        "succeeded": status == "SUCCEEDED",
        "completion_time_sim_s": round(elapsed_sim_s, 2),
        "wall_time_s": round(elapsed_wall_s, 2),
        "rtf": round(elapsed_sim_s / max(1e-6, elapsed_wall_s), 3),
        "robot_dist_m": round(dist_traveled, 3),
        "cmd_vel_publishers": cmd_vel_pubs,
        "samples": n,

        # Stops
        "stop_all_events": stop_all_ev,
        "stop_all_time_s": round(stop_all_s, 3),
        "stop_fov_events": stop_fov_ev,
        "stop_fov_time_s": round(stop_fov_s, 3),
        "stop_dist_events": stop_dist_ev,
        "stop_dist_time_s": round(stop_dist_s, 3),
        "stop_other_events": stop_other_ev,
        "stop_other_time_s": round(stop_other_s, 3),

        # Observation losses
        "loss_geom_fov_events": geom_loss_ev,
        "loss_geom_fov_time_s": round(geom_loss_s, 3),
        "loss_depth_time_s": round(depth_loss_s, 3),
        "loss_wall_occ_events": wall_loss_ev,
        "loss_wall_occ_time_s": round(wall_loss_s, 3),
        "loss_drop_time_s": round(drop_loss_s, 3),
        "loss_invalid_time_s": round(inv_loss_s, 3),
        "loss_drop_or_invalid_time_s": round(drop_loss_s + inv_loss_s, 3),
        "total_unobs_events": unobs_ev,
        "total_unobs_time_s": round(unobs_s, 3),
        "mean_recovery_time_s": round(float(np.mean(recovery_times)), 3) if recovery_times else 0.0,
        "max_recovery_time_s": round(float(np.max(recovery_times)), 3) if recovery_times else 0.0,

        # Offsets (visible-only, uncapped)
        "p95_abs_offset_visible": round(float(np.percentile(vis_arr, 95)), 4),
        "max_abs_offset_visible": round(float(np.max(vis_arr)), 4),
        "mean_abs_offset_visible": round(float(np.mean(vis_arr)), 4),

        # Command deviations & smoothness (Guard output vs clamped Nav2 input)
        "mean_yaw_dev_rads": round(float(np.mean(yaw_devs)), 5) if yaw_devs else 0.0,
        "mean_vx_dev_mps": round(float(np.mean(vx_devs)), 5) if vx_devs else 0.0,
        "tv_vx": round(float(np.sum(dvx_list)), 4),
        "tv_vx_per_s": round(float(np.sum(dvx_list)) / dur_s, 5),
        "tv_wz": round(float(np.sum(dwz_list)), 4),
        "tv_wz_per_s": round(float(np.sum(dwz_list)) / dur_s, 5),
        "cand_level_switches": cand_switches,
        "cand_switches_per_min": round(cand_switches / (dur_s / 60.0), 2),

        # Compute & safety
        "compute_ms_mean": round(float(np.mean(ct_arr)), 4),
        "compute_ms_p95": round(float(np.percentile(ct_arr, 95)), 4),
        "compute_ms_max": round(float(np.max(ct_arr)), 4),
        "steps_over_50ms": int(np.sum(ct_arr > 50.0)),
        "vel_limit_violations": vel_limit_viol,
        "collision_ticks": collision_ticks,
        "guard_reasons": dict(guard_reasons),
    }


def run_single_trial(combo_id: str, mode: str, seed: int, gmap: Map22C7Geometry, resume: bool = True) -> Dict:
    out_file = os.path.join(TRIALS_DIR, f"{combo_id}__{mode}__s{seed}.json")
    if resume and os.path.isfile(out_file):
        with open(out_file, "r", encoding="utf-8") as f:
            cached = json.load(f)
        print(f"  [CACHED] {combo_id} | {mode} | s{seed} -> {cached['metrics']['status']} ({cached['metrics']['completion_time_sim_s']}s)", flush=True)
        return cached["metrics"]

    combo = COMBO_MAP[combo_id]
    route = ROUTES[combo.route_id]
    sx, sy, syaw = route.start_pose
    gx, gy, gyaw = route.goal_pose

    pkg_tracking = get_package_share_directory("person_tracking")
    params_path = os.path.join(pkg_tracking, "config", "navigation_guard_omni.yaml")

    os.environ["ROS_DOMAIN_ID"] = "42"
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "42"

    print(f"\n>>> TRIAL: {combo_id} | mode={mode} | seed={seed} | route={route.route_id}", flush=True)
    procs = [
        subprocess.Popen(
            ["ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
             f"world_path:={WORLD_SDF}", f"spawn_x:={sx}", f"spawn_y:={sy}", f"spawn_yaw:={syaw}", "gui:=false"],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        ),
        subprocess.Popen(
            ["ros2", "launch", EXP_LAUNCH,
             f"map:={MAP_YAML}", f"params_file:={params_path}",
             f"eval_mode:={mode}", "w1:=0.15", "w2:=0.50", "w3:=0.35"],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        ),
    ]
    pgids = [os.getpgid(p.pid) for p in procs]

    rclpy.init()
    node = GazeboMapEvalDriver(combo=combo, route=route, gmap=gmap, seed=seed)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_th = threading.Thread(target=ex.spin, daemon=True)
    spin_th.start()

    try:
        assert wait_until(lambda: node.clock_sec > 1.0, timeout=45.0), "Gazebo /clock timeout"
        for _ in range(4):
            node.publish_initial_pose()
            time.sleep(0.35)
        assert wait_until(lambda: node.robot_pose_map is not None, timeout=30.0), "AMCL TF timeout"
        assert node.plan_client.wait_for_server(timeout_sec=30.0), "ComputePathToPose timeout"
        assert node.nav_client.wait_for_server(timeout_sec=30.0), "NavigateToPose timeout"
        # Wait until global_costmap has populated static map obstacles (prevents uninitialized diagonal plan)
        wait_until(lambda: node.global_costmap_ready, timeout=15.0)
        time.sleep(1.0)

        cmd_vel_pubs = sorted({p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")})

        # Lock passenger via hand-raise gesture (identical across modes)
        node.person_enabled = True
        node.hand_raised = True
        assert wait_until(
            lambda: node.latest_session and node.latest_session.get("locked") is True
            and node.latest_session.get("state") == "LOCKED_WAIT_DESTINATION",
            timeout=15.0,
        ), f"Passenger lock failed: {node.latest_session}"
        node.hand_raised = False
        sess_id = node.latest_session["session_id"]

        # Send NavigateToPose goal
        ng = NavigateToPose.Goal()
        ng.pose.header.frame_id = "map"
        ng.pose.header.stamp = node.get_clock().now().to_msg()
        ng.pose.pose.position.x = gx; ng.pose.pose.position.y = gy
        ng.pose.pose.orientation.z = math.sin(gyaw / 2.0); ng.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        t_wall0 = time.time()
        node.mission_start_t = node.clock_sec
        node.mission_active = True
        sf = node.nav_client.send_goal_async(ng)
        assert wait_until(lambda: sf.done(), timeout=15.0), "send_goal timeout"
        gh = sf.result()
        assert gh.accepted, "Nav2 goal rejected"
        nav2_uuid = "".join(f"{b:02x}" for b in gh.goal_id.uuid)

        node.pub_nav_status.publish(String(data=json.dumps({
            "schema_version": "1.0", "session_id": sess_id,
            "mission_id": f"mis_{combo_id}_{mode}", "goal_attempt_id": f"att_{combo_id}_{mode}",
            "nav2_uuid": nav2_uuid, "destination_id": route.goal_name,
            "status": "NAVIGATING", "nav_event": "NAVIGATION_STARTED", "is_terminal": False,
        })))

        rf = gh.get_result_async()
        aborted_safety = False
        wall_limit = max(140.0, combo.max_sim_sec * 1.6)
        while not rf.done():
            sim_elapsed = node.clock_sec - node.mission_start_t
            if sim_elapsed >= combo.max_sim_sec or (time.time() - t_wall0) >= wall_limit:
                break
            if node.safety_requests:
                gh.cancel_goal_async()
                aborted_safety = True
                break
            time.sleep(0.1)

        if not rf.done() and not aborted_safety:
            gh.cancel_goal_async()
            status_str = "TIMEOUT"
        else:
            wait_until(lambda: rf.done(), timeout=6.0)
            code = rf.result().status if rf.done() else -1
            status_str = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(code, f"STATUS_{code}")
            if aborted_safety:
                status_str = "SAFETY_ABORT_CANCELED"
        node.mission_active = False

        elapsed_sim = node.clock_sec - node.mission_start_t
        elapsed_wall = time.time() - t_wall0

        metrics = compute_trial_metrics(
            combo, route, mode, seed, status_str, elapsed_sim, elapsed_wall,
            cmd_vel_pubs, node.trace, node.compute_ms_samples, dict(node.guard_reasons), gmap,
        )
        payload = {
            "metrics": metrics,
            "safety_requests": node.safety_requests,
            "ref_path_sampled": [[round(x, 3), round(y, 3)] for x, y in node.ref_pts[::max(1, len(node.ref_pts) // 80)]],
            "trace": node.trace,
        }
        with open(out_file, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        print(
            f"  DONE {combo_id} | {mode:17s} | {metrics['status']:10s} | sim={metrics['completion_time_sim_s']:5.1f}s "
            f"(wall={metrics['wall_time_s']:5.1f}s, rtf={metrics['rtf']:.2f}) | stop_all={metrics['stop_all_time_s']:5.2f}s "
            f"(fov={metrics['stop_fov_time_s']:4.2f}s, dist={metrics['stop_dist_time_s']:4.2f}s) | "
            f"geom_loss={metrics['loss_geom_fov_time_s']:4.2f}s wall={metrics['loss_wall_occ_time_s']:4.2f}s | "
            f"p95={metrics['p95_abs_offset_visible']:.3f} max={metrics['max_abs_offset_visible']:.3f} | "
            f"ydev={metrics['mean_yaw_dev_rads']:.4f} tvw={metrics['tv_wz_per_s']:.3f} sw/m={metrics['cand_switches_per_min']:4.1f}",
            flush=True,
        )
        return metrics
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        _cleanup(procs, pgids)
        time.sleep(1.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--combos", nargs="+", default=[c.combo_id for c in COMBOS])
    ap.add_argument("--modes", nargs="+", default=["pred_off", "pred_legacy", "pred_new"])
    ap.add_argument("--seeds", nargs="+", type=int, default=[421])
    ap.add_argument("--no-resume", action="store_true")
    args = ap.parse_args()

    gmap = Map22C7Geometry()
    all_metrics = []
    t0 = time.time()
    for cid in args.combos:
        for seed in args.seeds:
            for mode in args.modes:
                m = run_single_trial(cid, mode, seed, gmap, resume=not args.no_resume)
                all_metrics.append(m)
    print(f"\nBatch finished: {len(all_metrics)} trials in {time.time() - t0:.1f}s", flush=True)


if __name__ == "__main__":
    main()
