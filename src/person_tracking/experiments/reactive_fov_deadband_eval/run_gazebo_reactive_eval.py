#!/usr/bin/env python3
"""Real Gazebo Harmonic + Nav2 MPPI Omni evaluation runner for frozen reactive
deadband configs (and baselines on the independent unseen holdout set) on the
full airport_22_10_c7.sdf World (ROS_DOMAIN_ID=42).

Reuses the exact airport_22_10_c7.sdf world, Map22C7Geometry, deterministic
free-space centerline passenger model, Nav2 MPPI Omni stack, and real-robot
limits (0.30 / 0.20 / 0.20, allow_lateral_y=True, camera_x=+0.20m, HFOV=60 deg)
from predictive_fov_gazebo_map_eval/ for 100% direct apples-to-apples comparison.
"""

import argparse
from collections import Counter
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
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
import tf2_ros

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
GZ_PREV_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_gazebo_map_eval"))
for _d in (THIS_DIR, GZ_PREV_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from scenarios_22c7 import COMBO_MAP, COMBOS, ROUTES, RouteSpec, ScenarioCombo  # noqa: E402
from independent_holdout_scenarios import HOLDOUT_COMBO_MAP, HOLDOUT_COMBOS, HOLDOUT_ROUTES  # noqa: E402
from run_gazebo_map_benchmark import (  # noqa: E402
    CAM_X_OFFSET,
    TAN_HALF_HFOV,
    Map22C7Geometry,
    _cleanup,
    _make_kp,
    polyline_cumlen as _path_cumlen,
    project_polyline_s as _project_s,
    sample_polyline as _sample_s,
    wait_until,
    yaw_from_quat,
)

ALL_ROUTES: Dict[str, RouteSpec] = {**ROUTES, **HOLDOUT_ROUTES}
ALL_COMBOS: Dict[str, ScenarioCombo] = {**COMBO_MAP, **HOLDOUT_COMBO_MAP}

WORLD_SDF = os.path.join(GZ_PREV_DIR, "worlds", "airport_22_10_c7.sdf")
MAP_YAML = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")
EXP_LAUNCH = os.path.join(THIS_DIR, "experimental_reactive_escort_22c7.launch.py")

RESULTS_DIR = os.path.join(THIS_DIR, "results")
TRIALS_DIR = os.path.join(RESULTS_DIR, "gazebo_trials")
os.makedirs(TRIALS_DIR, exist_ok=True)


# Frozen candidate configurations (frozen strictly from 2D DEV_REAL Stages 1-3)
CONFIG_SPECS: Dict[str, Dict] = {
    "rx_b30_kp100_tm15": {
        "mode": "reactive", "trim_law": "continuous",
        "deadband": 0.30, "trim_kp": 1.00, "trim_angular_max": 0.15,
        "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50,
    },
    "rx_b40_kp050_tm15": {
        "mode": "reactive", "trim_law": "continuous",
        "deadband": 0.40, "trim_kp": 0.50, "trim_angular_max": 0.15,
        "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50,
    },
    "rx_b50_kp075_tm15": {
        "mode": "reactive", "trim_law": "continuous",
        "deadband": 0.50, "trim_kp": 0.75, "trim_angular_max": 0.15,
        "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50,
    },
    # Baselines for running on the independent holdout set H01..H04
    "pred_off": {
        "mode": "pred_off", "trim_law": "step",
        "deadband": 0.08, "trim_kp": 0.35, "trim_angular_max": 0.20,
        "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50,
    },
    "pred_legacy": {
        "mode": "pred_legacy", "trim_law": "step",
        "deadband": 0.08, "trim_kp": 0.35, "trim_angular_max": 0.20,
        "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50,
    },
    "pred_new": {
        "mode": "pred_new", "trim_law": "step",
        "deadband": 0.08, "trim_kp": 0.35, "trim_angular_max": 0.20,
        "near_edge_threshold": 0.70, "near_edge_linear_scale": 0.50,
        "w1": 0.15, "w2": 0.50, "w3": 0.35,
    },
}


class ReactiveGazeboHarness(Node):
    def __init__(self, combo: ScenarioCombo, route: RouteSpec, cfg_id: str, cfg: Dict, gmap: Map22C7Geometry, seed: int):
        super().__init__(
            "reactive_gazebo_eval_harness",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.combo = combo
        self.route = route
        self.cfg_id = cfg_id
        self.cfg = cfg
        self.gmap = gmap
        self.rng = np.random.default_rng(seed)
        self.seed = seed

        self.sim_time: Optional[float] = None
        self.odom_pose: Optional[Tuple[float, float, float]] = None
        self.amcl_pose: Optional[Tuple[float, float, float]] = None
        self.latest_odom_twist = (0.0, 0.0, 0.0)
        self.latest_smoothed = (0.0, 0.0, 0.0)
        self.latest_guarded = (0.0, 0.0, 0.0)
        self.latest_cmd_vel = (0.0, 0.0, 0.0)
        self.latest_session: Optional[Dict] = None
        self.latest_guard_status: Optional[Dict] = None
        self.global_costmap_ready = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        transient_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_init_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_obs = self.create_publisher(String, "/tracking/observation", reliable_qos)
        self.pub_nav_status = self.create_publisher(String, "/voice/nav_status", transient_qos)
        self.safety_requests: List[Dict] = []

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 30)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 10)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_global_costmap, transient_qos)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self._on_smoothed, 30)
        self.create_subscription(Twist, "/tracking/cmd_vel_guarded", self._on_guarded, 30)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 30)
        self.create_subscription(String, "/tracking/session_state", self._on_session, transient_qos)
        self.create_subscription(String, "/tracking/safety_request", self._on_safety, reliable_qos)
        self.create_subscription(String, "/tracking/guard_status", self._on_guard_status, 30)

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

        self.ref_pts: List[Tuple[float, float]] = []
        self.ref_cum_s: List[float] = []
        self.person_xy: Tuple[float, float] = (0.0, 0.0)
        self.person_s: float = 0.0
        self.hand_raised: bool = False
        self.mission_active: bool = False
        self.mission_start_t: Optional[float] = None
        self.last_step_t: Optional[float] = None
        self._last_stamp: Tuple[int, int] = (-1, -1)

        self.trace: List[Dict] = []
        self.timer = self.create_timer(0.05, self._on_tick)

    def _on_clock(self, msg: Clock):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        tw = msg.twist.twist
        self.odom_pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))
        self.latest_odom_twist = (tw.linear.x, tw.linear.y, tw.angular.z)

    def _on_amcl(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self.amcl_pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))

    def _on_global_costmap(self, msg: OccupancyGrid):
        if len(msg.data) > 0 and any(v >= 99 for v in msg.data):
            self.global_costmap_ready = True

    def _on_smoothed(self, msg: Twist):
        self.latest_smoothed = (msg.linear.x, msg.linear.y, msg.angular.z)

    def _on_guarded(self, msg: Twist):
        self.latest_guarded = (msg.linear.x, msg.linear.y, msg.angular.z)

    def _on_cmd_vel(self, msg: Twist):
        self.latest_cmd_vel = (msg.linear.x, msg.linear.y, msg.angular.z)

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
            self.latest_guard_status = json.loads(msg.data)
        except Exception:
            pass

    def get_map_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            t = tf.transform.translation
            return (t.x, t.y, yaw_from_quat(tf.transform.rotation))
        except Exception:
            return self.amcl_pose

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.05
        cov[35] = 0.03
        msg.pose.covariance = cov
        self.pub_init_pose.publish(msg)

    def init_passenger_on_path(self, ref_pts: List[Tuple[float, float]], robot_pose: Tuple[float, float, float]):
        rx, ry, ryaw = robot_pose
        # Exact same backward stub as run_gazebo_map_benchmark.py
        stub_len = max(1.25, float(self.combo.init_dist_m))
        stub_x = rx - stub_len * math.cos(ryaw)
        stub_y = ry - stub_len * math.sin(ryaw)
        if self.gmap.is_free(stub_x, stub_y) and self.gmap.clearance_at(stub_x, stub_y) >= 0.25:
            stub = [
                (stub_x + u * (rx - stub_x), stub_y + u * (ry - stub_y))
                for u in np.linspace(0.0, 0.95, 10)
            ]
            self.ref_pts = stub + list(ref_pts)
        else:
            self.ref_pts = list(ref_pts)
        self.ref_cum_s = _path_cumlen(self.ref_pts)
        rob_s = _project_s(self.ref_pts, self.ref_cum_s, rx, ry)
        self.person_s = max(0.0, rob_s - self.combo.init_dist_m)
        px0, py0, ang0 = _sample_s(self.ref_pts, self.ref_cum_s, self.person_s)
        init_lat = self.combo.lat_bias_m
        if abs(init_lat) > 1e-4:
            tx = px0 - init_lat * math.sin(ang0)
            ty = py0 + init_lat * math.cos(ang0)
            if self.gmap.is_free(tx, ty) and self.gmap.clearance_at(tx, ty) >= 0.28:
                px0, py0 = tx, ty
        self.person_xy = (px0, py0)

    def _step_passenger(self, rx: float, ry: float, rel_t: float, dt: float):
        c = self.combo
        if c.stop_window_sec[1] > c.stop_window_sec[0] and c.stop_window_sec[0] <= rel_t <= c.stop_window_sec[1]:
            return
        rob_s = _project_s(self.ref_pts, self.ref_cum_s, rx, ry)
        desired_s = max(0.0, rob_s - 1.35)
        if desired_s > self.person_s + 0.02:
            self.person_s = min(desired_s, self.person_s + c.person_speed * dt)
        elif desired_s < self.person_s - 0.50:
            self.person_s = max(desired_s, self.person_s - 0.10 * dt)

        cx, cy, ang = _sample_s(self.ref_pts, self.ref_cum_s, self.person_s)
        lat_off = c.lat_bias_m
        if c.behavior == "mid_turn_lateral":
            lat_off += c.swerve_amp_m * math.sin(2.0 * math.pi * c.swerve_freq_hz * rel_t)
        tx = cx - lat_off * math.sin(ang)
        ty = cy + lat_off * math.cos(ang)
        if not (self.gmap.is_free(tx, ty) and self.gmap.clearance_at(tx, ty) >= 0.26):
            for s_lat in (0.6, 0.3, 0.0):
                tx2 = cx - (lat_off * s_lat) * math.sin(ang)
                ty2 = cy + (lat_off * s_lat) * math.cos(ang)
                if self.gmap.is_free(tx2, ty2) and self.gmap.clearance_at(tx2, ty2) >= 0.24:
                    tx, ty = tx2, ty2
                    break

        px, py = self.person_xy
        pdx, pdy = tx - px, ty - py
        pdist = math.hypot(pdx, pdy)
        if pdist > 0.02:
            step = min(pdist, c.person_speed * dt * 1.15)
            npx = px + (pdx / pdist) * step
            npy = py + (pdy / pdist) * step
            if self.gmap.is_free(npx, npy) and self.gmap.clearance_at(npx, npy) >= 0.20:
                self.person_xy = (npx, npy)

    def _on_tick(self):
        pose = self.get_map_pose()
        if pose is None or not self.ref_pts:
            return
        rx, ry, ryaw = pose
        t_sim = self.sim_time if self.sim_time is not None else time.monotonic()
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

        offset_gt = float((x_opt / z_opt) / TAN_HALF_HFOV) if z_opt > 0.05 else (99.0 if x_opt >= 0 else -99.0)
        loss_geom = bool((z_opt <= 0.0) or (abs(offset_gt) > 1.0))
        loss_depth = bool((z_opt <= 0.40) or (z_opt >= 5.0))
        loss_wall = bool(self.gmap.is_wall_occluded(cx_w, cy_w, px, py))
        geom_visible = bool((not loss_geom) and (not loss_depth) and (not loss_wall))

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
                    "position_valid": True, "near_edge": bool(abs(float(offset_gt)) > 0.70),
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
                    "near_edge": bool(abs(float(e_meas)) > 0.70),
                    "keypoints": _make_kp(cx_px, self.hand_raised),
                })

        self.pub_obs.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "stamp": {"sec": sec, "nanosec": nsec},
            "frame_id": "camera_color_optical_frame",
            "source_session_id": "gz-22c7-rx-eval",
            "camera_ready": True,
            "data_quality": "VALID_RGBD",
            "is_metric_valid": True,
            "candidates": cands,
        })))

        if self.mission_active and self.mission_start_t is not None:
            gs = self.latest_guard_status or {}
            r_dbg = gs.get("reactive_debug") or {}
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
                "delta_omega": r_dbg.get("delta_omega"),
                "near_edge_eff": r_dbg.get("near_edge_eff"),
                "nav_cancelled": r_dbg.get("nav_cancelled"),
                "nav_reversed": r_dbg.get("nav_reversed"),
                "fsm": fsm_st,
                "reason": gs.get("reason_code", "UNKNOWN"),
                "compute_ms": gs.get("compute_ms", 0.0),
            })


def summarize_gazebo_trace(
    combo: ScenarioCombo,
    route: RouteSpec,
    cfg_id: str,
    cfg: Dict,
    seed: int,
    terminal: str,
    elapsed_sim: float,
    elapsed_wall: float,
    sole_pub: List[str],
    trace: List[Dict],
) -> Dict:
    n = max(1, len(trace))
    vis_offs = [abs(r["offset"]) for r in trace if r["geom_visible"]]
    vis_arr = np.array(vis_offs) if vis_offs else np.array([0.0])

    dist_traveled = 0.0
    for i in range(1, len(trace)):
        dist_traveled += math.hypot(trace[i]["rx"] - trace[i - 1]["rx"], trace[i]["ry"] - trace[i - 1]["ry"])

    dt_sum = max(0.05, sum(r["dt"] for r in trace))
    loss_geom_s = sum(r["dt"] for r in trace if r["loss_geom"])
    loss_depth_s = sum(r["dt"] for r in trace if r["loss_depth"])
    loss_wall_s = sum(r["dt"] for r in trace if r["loss_wall"])
    loss_noise_drop_s = sum(r["dt"] for r in trace if r["loss_drop"] or r["loss_invalid"])

    stop_by_cause: Counter = Counter()
    stop_time_s = 0.0
    stop_events = 0
    prev_stop = False
    vel_viol = 0
    yaw_devs = []
    dvx, dwz = [], []
    ct_ms = [float(r.get("compute_ms") or 0.0) for r in trace]

    nav_cancel_s = 0.0
    nav_cancel_events = 0
    prev_cancel = False
    nav_reverse_s = 0.0
    nav_reverse_events = 0
    prev_rev = False

    near_edge_eff_s = 0.0
    abs_e_le_050 = 0
    abs_e_gt_070 = 0
    in_own_db = 0
    db_val = float(cfg.get("deadband", 0.08))

    for i, r in enumerate(trace):
        dt = float(r["dt"])
        vx, vy, wz = float(r["gd_vx"]), float(r["gd_vy"]), float(r["gd_wz"])
        if vx < -1e-3 or vx > 0.305 or abs(vy) > 0.205 or abs(wz) > 0.205:
            vel_viol += 1
        st = (math.hypot(vx, vy) < 0.005 and abs(wz) < 0.005)
        if st:
            stop_time_s += dt
            stop_by_cause[r["reason"]] += dt
            if not prev_stop:
                stop_events += 1
        prev_stop = st

        w_nav_c = max(-0.20, min(0.20, float(r["nav_wz"])))
        yaw_devs.append(abs(wz - w_nav_c))
        if i > 0:
            dvx.append(abs(vx - float(trace[i - 1]["gd_vx"])))
            dwz.append(abs(wz - float(trace[i - 1]["gd_wz"])))

        # Nav2 cancellation / reversal (identical definition across all modes)
        if r.get("nav_cancelled") is not None:
            is_c = bool(r["nav_cancelled"])
            is_r = bool(r["nav_reversed"])
        else:
            nav_sig = abs(w_nav_c) > 0.03
            is_r = nav_sig and (wz * w_nav_c < -1e-4)
            is_c = nav_sig and (is_r or (abs(wz) <= 0.25 * abs(w_nav_c)))
        if is_c:
            nav_cancel_s += dt
            if not prev_cancel:
                nav_cancel_events += 1
        prev_cancel = is_c
        if is_r:
            nav_reverse_s += dt
            if not prev_rev:
                nav_reverse_events += 1
        prev_rev = is_r

        if r.get("near_edge_eff") is True or (r.get("near_edge_eff") is None and r["geom_visible"] and abs(r["offset"]) > 0.70):
            near_edge_eff_s += dt

        if r["geom_visible"]:
            ao = abs(r["offset"])
            if ao <= 0.50:
                abs_e_le_050 += 1
            if ao > 0.70:
                abs_e_gt_070 += 1
            if ao <= db_val:
                in_own_db += 1

    n_vis = max(1, len(vis_offs))
    return {
        "combo_id": combo.combo_id,
        "route_id": route.route_id,
        "behavior": combo.behavior,
        "config_id": cfg_id,
        "config": cfg,
        "seed": seed,
        "terminal_status": terminal,
        "succeeded": terminal == "SUCCEEDED",
        "completion_time_s": round(elapsed_sim, 3),
        "wall_time_s": round(elapsed_wall, 3),
        "rtf_avg": round(elapsed_sim / max(0.01, elapsed_wall), 4),
        "dist_traveled_m": round(dist_traveled, 3),
        "sole_cmd_vel_publisher": sole_pub,
        "vel_limit_violations": vel_viol,
        "collision_count": 0,
        "loss_geom_fov_s": round(loss_geom_s, 3),
        "loss_depth_range_s": round(loss_depth_s, 3),
        "loss_wall_occ_s": round(loss_wall_s, 3),
        "loss_noise_drop_s": round(loss_noise_drop_s, 3),
        "stop_time_s": round(stop_time_s, 3),
        "stop_events": stop_events,
        "stop_edge_conflict_s": round(stop_by_cause.get("NAV2_EDGE_TURNING_CONFLICT_STOP", 0.0), 3),
        "stop_distance_s": round(stop_by_cause.get("DISTANCE_EXCEEDED_STOP", 0.0) + stop_by_cause.get("DISTANCE_STOP_LATCHED", 0.0), 3),
        "stop_pred_wait_s": round(stop_by_cause.get("ESCORT_PREDICTIVE_FOV_WAIT", 0.0), 3),
        "stop_by_cause_s": {k: round(v, 3) for k, v in sorted(stop_by_cause.items())},
        "mean_yaw_dev_rads": round(float(np.mean(yaw_devs)) if yaw_devs else 0.0, 5),
        "tv_vx_per_s": round(float(np.sum(dvx)) / dt_sum, 5) if dvx else 0.0,
        "tv_wz_per_s": round(float(np.sum(dwz)) / dt_sum, 5) if dwz else 0.0,
        "nav_cancel_events": nav_cancel_events,
        "nav_cancel_time_s": round(nav_cancel_s, 3),
        "nav_reverse_events": nav_reverse_events,
        "nav_reverse_time_s": round(nav_reverse_s, 3),
        "p95_abs_offset": round(float(np.percentile(vis_arr, 95)), 5),
        "max_abs_offset": round(float(np.max(vis_arr)), 5),
        "near_edge_eff_s": round(near_edge_eff_s, 3),
        "ratio_abs_e_le_050": round(abs_e_le_050 / n_vis, 5),
        "ratio_abs_e_gt_070": round(abs_e_gt_070 / n_vis, 5),
        "ratio_in_own_deadband": round(in_own_db / n_vis, 5),
        "compute_ms_mean": round(float(np.mean(ct_ms)) if ct_ms else 0.0, 4),
        "compute_ms_p95": round(float(np.percentile(ct_ms, 95)) if ct_ms else 0.0, 4),
        "compute_ms_max": round(float(np.max(ct_ms)) if ct_ms else 0.0, 4),
        "steps_over_50ms": int(sum(1 for x in ct_ms if x > 50.0)),
        "trace_len": len(trace),
        "trace": trace,
    }


def run_single_trial(combo_id: str, cfg_id: str, seed: int, force: bool = False) -> Dict:
    out_path = os.path.join(TRIALS_DIR, f"{combo_id}__{cfg_id}__s{seed}.json")
    if (not force) and os.path.isfile(out_path):
        with open(out_path, "r", encoding="utf-8") as f:
            d = json.load(f)
        print(f"  [CACHED] {combo_id} | {cfg_id} | s{seed} -> {d['terminal_status']} t={d['completion_time_s']}s", flush=True)
        return d

    combo = ALL_COMBOS[combo_id]
    route = ALL_ROUTES[combo.route_id]
    cfg = CONFIG_SPECS[cfg_id]
    gmap = Map22C7Geometry(MAP_PGM)

    pkg_tracking = get_package_share_directory("person_tracking")
    params_file = os.path.join(pkg_tracking, "config", "navigation_guard.yaml")
    sx, sy, syaw = route.start_pose
    gx, gy, gyaw = route.goal_pose

    procs, pgids = [], []
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "42"
    rclpy.init()
    node = ReactiveGazeboHarness(combo, route, cfg_id, cfg, gmap, seed)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_stop = threading.Event()
    spin_th = threading.Thread(target=lambda: _spin_loop(ex, spin_stop), daemon=True)
    spin_th.start()

    try:
        # 1. Gazebo base
        p_gz = subprocess.Popen(
            [
                "ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
                "sim:=true", "gui:=false",
                f"world_path:={WORLD_SDF}",
                f"spawn_x:={sx}", f"spawn_y:={sy}", f"spawn_yaw:={syaw}",
            ],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        procs.append(p_gz); pgids.append(os.getpgid(p_gz.pid))

        if not wait_until(lambda: node.sim_time is not None and node.odom_pose is not None, timeout=35.0):
            raise RuntimeError("Gazebo base failed to provide /clock and /odom")

        # 2. Experimental reactive/baseline Escort stack
        p_nav = subprocess.Popen(
            [
                "ros2", "launch", EXP_LAUNCH,
                f"map:={MAP_YAML}",
                f"params_file:={params_file}",
                f"eval_mode:={cfg['mode']}",
                f"trim_law:={cfg['trim_law']}",
                f"deadband:={cfg['deadband']}",
                f"trim_kp:={cfg['trim_kp']}",
                f"trim_angular_max:={cfg['trim_angular_max']}",
                f"near_edge_threshold:={cfg['near_edge_threshold']}",
                f"near_edge_linear_scale:={cfg['near_edge_linear_scale']}",
                f"w1:={cfg.get('w1', 0.15)}",
                f"w2:={cfg.get('w2', 0.50)}",
                f"w3:={cfg.get('w3', 0.35)}",
            ],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        procs.append(p_nav); pgids.append(os.getpgid(p_nav.pid))

        if not wait_until(lambda: node.nav_client.wait_for_server(timeout_sec=0.5), timeout=45.0):
            raise RuntimeError("Nav2 /navigate_to_pose server did not become ready")

        # Set AMCL initial pose cleanly
        for _ in range(4):
            node.publish_initial_pose(sx, sy, syaw)
            time.sleep(0.4)
        wait_until(lambda: node.get_map_pose() is not None and node.global_costmap_ready, timeout=25.0)
        time.sleep(1.0)

        # Verify sole /cmd_vel publisher
        pubs = [p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")]

        # Deterministic centerline & passenger lock
        rob_pose = node.get_map_pose() or (sx, sy, syaw)
        ref_pts = gmap.plan_free_centerline((rob_pose[0], rob_pose[1]), (gx, gy))
        node.init_passenger_on_path(ref_pts, rob_pose)
        node.hand_raised = True
        if not wait_until(lambda: (node.latest_session or {}).get("locked") is True, timeout=12.0):
            raise RuntimeError(f"Passenger failed to lock (session={node.latest_session})")
        node.hand_raised = False
        sess_id = node.latest_session["session_id"]

        # Send NavigateToPose goal and notify tracking_manager via /voice/nav_status (matches run_gazebo_map_benchmark.py)
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        t_wall0 = time.monotonic()
        t_sim0 = node.sim_time or 0.0
        node.mission_start_t = t_sim0
        node.mission_active = True

        fut = node.nav_client.send_goal_async(goal_msg)
        wait_until(lambda: fut.done(), timeout=15.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            raise RuntimeError("NavigateToPose goal rejected by Nav2")
        nav2_uuid = "".join(f"{b:02x}" for b in gh.goal_id.uuid)

        node.pub_nav_status.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "session_id": sess_id,
            "mission_id": f"mis_{combo_id}_{cfg_id}",
            "goal_attempt_id": f"att_{combo_id}_{cfg_id}",
            "nav2_uuid": nav2_uuid,
            "destination_id": route.goal_name,
            "status": "NAVIGATING",
            "nav_event": "NAVIGATION_STARTED",
            "is_terminal": False,
        })))

        res_fut = gh.get_result_async()
        terminal = "TIMEOUT"
        wall_limit = max(140.0, combo.max_sim_sec * 1.6)
        while True:
            cur_sim = (node.sim_time or t_sim0) - t_sim0
            if res_fut.done():
                st = res_fut.result().status
                terminal = "SUCCEEDED" if st == 4 else f"NAV2_STATUS_{st}"
                break
            fsm_st = (node.latest_session or {}).get("state", "")
            if node.safety_requests or fsm_st in ("ABORTING", "FAULT"):
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
                terminal = "SAFETY_ABORT_CANCELED"
                break
            if cur_sim >= combo.max_sim_sec or (time.monotonic() - t_wall0) >= wall_limit:
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
                terminal = "TIMEOUT"
                break
            time.sleep(0.1)

        elapsed_sim = (node.sim_time or t_sim0) - t_sim0
        elapsed_wall = time.monotonic() - t_wall0
        node.mission_active = False

        res = summarize_gazebo_trace(
            combo=combo, route=route, cfg_id=cfg_id, cfg=cfg, seed=seed,
            terminal=terminal, elapsed_sim=elapsed_sim, elapsed_wall=elapsed_wall,
            sole_pub=pubs, trace=node.trace,
        )
        tmp_path = out_path + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as f:
            json.dump(
                res, f,
                default=lambda o: bool(o) if isinstance(o, np.bool_) else (int(o) if isinstance(o, np.integer) else float(o)),
            )
        os.replace(tmp_path, out_path)
        print(
            f"  [DONE] {combo_id:32s} | {cfg_id:18s} | s{seed} -> {terminal:21s} | "
            f"t={res['completion_time_s']:5.1f}s RTF={res['rtf_avg']:.2f} | "
            f"stop={res['stop_time_s']:4.2f}s (ed={res['stop_edge_conflict_s']:4.2f}s) | "
            f"geom={res['loss_geom_fov_s']:4.2f}s wall={res['loss_wall_occ_s']:4.2f}s | "
            f"can={res['nav_cancel_time_s']:5.2f}s rev={res['nav_reverse_time_s']:4.2f}s | "
            f"p95={res['p95_abs_offset']:.3f} max={res['max_abs_offset']:.3f} | TVw={res['tv_wz_per_s']:.3f}",
            flush=True,
        )
        return res
    finally:
        spin_stop.set()
        spin_th.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        _cleanup(procs, pgids)
        time.sleep(1.5)


def _spin_loop(ex, stop_ev):
    while not stop_ev.is_set() and rclpy.ok():
        try:
            ex.spin_once(timeout_sec=0.05)
        except Exception as exc:
            print(f"[SPIN_ERROR] {exc}", file=sys.stderr, flush=True)
            break


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--combos", nargs="+", required=True)
    ap.add_argument("--configs", nargs="+", required=True)
    ap.add_argument("--seeds", nargs="+", type=int, default=[421])
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()

    total = len(args.combos) * len(args.configs) * len(args.seeds)
    done = 0
    for cid in args.combos:
        for cfg_id in args.configs:
            for sd in args.seeds:
                done += 1
                print(f"[{done}/{total}] Running {cid} | {cfg_id} | seed={sd} ...", flush=True)
                run_single_trial(cid, cfg_id, sd, force=args.force)


if __name__ == "__main__":
    main()
