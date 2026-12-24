#!/usr/bin/env python3
"""Section 9 Integration Ablation in real Gazebo + Nav2 MPPI Omni (ROS_DOMAIN_ID=42)
under exact real-robot speed limits (0.30 m/s, 0.20 rad/s, 0.20 m/s, allow_lateral_y=True).

Compares 4 modes on corridor_turns (left 90-deg turn, follow + mild lateral sway):
  1. GZ_PRED_OFF       : production escort_navigation_real.launch.py (predictive_fov_enabled=false)
  2. GZ_PRED_LEGACY    : production escort_navigation_real.launch.py (predictive_fov_enabled=true, J_old)
  3. GZ_NORM_15_50_35  : experimental wrapper with DEV balanced winner (0.15, 0.50, 0.35)
  4. GZ_NORM_25_40_35  : experimental wrapper with DEV FOV-first winner (0.25, 0.40, 0.35)

Zero modifications to production files. Cleans up only processes spawned by this script.
"""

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
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
import tf2_ros

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.path.join(THIS_DIR, "results")
os.makedirs(RESULTS_DIR, exist_ok=True)

# Reuse exact corridor_turns wall geometry from person_tracking/test/corridor_turn_benchmark.py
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
TAN_HALF_HFOV = math.tan(math.radians(HFOV_DEG / 2.0))
CAM_X_OFFSET = 0.20


def segment_intersects_aabb(x1, y1, x2, y2, cx, cy, sx, sy) -> bool:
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


def is_occluded_by_wall(x1, y1, x2, y2) -> bool:
    return any(segment_intersects_aabb(x1, y1, x2, y2, cx, cy, sx, sy) for _, cx, cy, sx, sy in WALLS)


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def point_at_s(pts, s: float) -> Tuple[float, float, float]:
    if s <= 0.0:
        dx, dy = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
        return pts[0][0], pts[0][1], math.atan2(dy, dx)
    acc = 0.0
    for i in range(len(pts) - 1):
        dx, dy = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
        seg = math.hypot(dx, dy)
        if acc + seg >= s and seg > 1e-9:
            u = (s - acc) / seg
            return pts[i][0] + u * dx, pts[i][1] + u * dy, math.atan2(dy, dx)
        acc += seg
    dx, dy = pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]
    return pts[-1][0], pts[-1][1], math.atan2(dy, dx)


def project_s(pts, x: float, y: float) -> float:
    best_s, best_d2, acc = 0.0, float("inf"), 0.0
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        seg = math.sqrt(seg2)
        u = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg2))
        d2 = (x - (ax + u * dx)) ** 2 + (y - (ay + u * dy)) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = acc + u * seg
        acc += seg
    return best_s


class GazeboAblationDriver(Node):
    def __init__(self, turn_dir: str = "left", person_speed: float = 0.28, sway_amp: float = 0.22):
        super().__init__(
            "gz_real_ablation_driver",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)],
        )
        self.turn_dir = turn_dir
        self.person_speed = person_speed
        self.sway_amp = sway_amp
        if turn_dir == "left":
            self.corridor_pts = [(-2.0, 0.0), (5.7, 0.0), (5.7, 4.8)]
            self.goal_xy = (5.7, 4.8, math.pi / 2.0)
        else:
            self.corridor_pts = [(-2.0, 0.0), (5.7, 0.0), (5.7, -4.8)]
            self.goal_xy = (5.7, -4.8, -math.pi / 2.0)

        qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_obs = self.create_publisher(String, "/tracking/observation", qos_rel)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_nav_status = self.create_publisher(String, "/voice/nav_status", qos_tl)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.clock_sec = 0.0
        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self.latest_session: Optional[dict] = None
        self.latest_smoothed: Optional[Twist] = None
        self.latest_guarded: Optional[Twist] = None
        self.latest_cmd_vel: Optional[Twist] = None
        self.latest_odom: Optional[Twist] = None
        self.latest_guard_reason = "INIT"
        self.safety_requests: List[dict] = []
        self.guard_reasons: Dict[str, int] = {}
        self.compute_ms_samples: List[float] = []

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 30)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self._on_smoothed, 30)
        self.create_subscription(Twist, "/tracking/cmd_vel_guarded", self._on_guarded, 30)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 30)
        self.create_subscription(String, "/tracking/session_state", self._on_session, qos_tl)
        self.create_subscription(String, "/tracking/safety_request", self._on_safety, qos_rel)
        self.create_subscription(String, "/tracking/guard_status", self._on_guard_status, 20)

        self.person_s = project_s(self.corridor_pts, -1.5, 0.0)
        px0, py0, _ = point_at_s(self.corridor_pts, self.person_s)
        self.person_xy = (px0, py0)
        self.person_enabled = False
        self.hand_raised = False
        self.mission_active = False
        self.mission_start_t: Optional[float] = None
        self.last_step_t: Optional[float] = None
        self._last_stamp = (0, 0)
        self.corner_passed_t: Optional[float] = None
        self.trace: List[dict] = []

        self.timer = self.create_timer(0.05, self._on_tick)

    def _on_clock(self, msg: Clock):
        self.clock_sec = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_odom(self, msg: Odometry):
        self.latest_odom = msg.twist.twist
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            t = tf.transform.translation
            self.robot_pose = (t.x, t.y, yaw_from_quat(tf.transform.rotation))
            return
        except Exception:
            pass
        p = msg.pose.pose.position
        self.robot_pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))

    def _on_smoothed(self, msg: Twist):
        self.latest_smoothed = msg

    def _on_guarded(self, msg: Twist):
        self.latest_guarded = msg

    def _on_cmd_vel(self, msg: Twist):
        self.latest_cmd_vel = msg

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
            r = d.get("reason_code", "UNKNOWN")
            if self.mission_active:
                self.guard_reasons[r] = self.guard_reasons.get(r, 0) + 1
                cm = d.get("compute_ms")
                if isinstance(cm, (int, float)):
                    self.compute_ms_samples.append(float(cm))
            self.latest_guard_reason = r
        except Exception:
            pass

    def publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = 0.0
        msg.pose.pose.position.y = 0.0
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.05
        self.pub_pose.publish(msg)

    def _on_tick(self):
        if not self.person_enabled or self.robot_pose is None:
            return
        rx, ry, ryaw = self.robot_pose
        t_sim = self.clock_sec
        dt = 0.05 if self.last_step_t is None else max(0.0, min(0.15, t_sim - self.last_step_t))
        self.last_step_t = t_sim

        if self.mission_active and self.mission_start_t is not None:
            rel_t = t_sim - self.mission_start_t
            if self.corner_passed_t is None and (
                (self.turn_dir == "left" and ry > 1.8) or (self.turn_dir == "right" and ry < -1.8)
            ):
                self.corner_passed_t = rel_t

            # Move passenger along corridor centerline ~1.45m behind robot + gentle lateral sway
            rob_s = project_s(self.corridor_pts, rx, ry)
            target_s = max(0.4, rob_s - 1.45)
            tx, ty, tang = point_at_s(self.corridor_pts, target_s)
            lat = self.sway_amp * math.sin(2.0 * math.pi * 0.14 * rel_t)
            tx -= lat * math.sin(tang)
            ty += lat * math.cos(tang)
            px, py = self.person_xy
            dx, dy = tx - px, ty - py
            dist_t = math.hypot(dx, dy)
            if dist_t > 0.03 and dt > 0.0:
                step = min(dist_t, self.person_speed * dt)
                self.person_xy = (px + dx / dist_t * step, py + dy / dist_t * step)

        px, py = self.person_xy
        dx, dy = px - rx, py - ry
        x_base = dx * math.cos(ryaw) + dy * math.sin(ryaw)
        y_base = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
        z_opt = CAM_X_OFFSET - x_base
        x_opt = y_base
        cx_w = rx + CAM_X_OFFSET * math.cos(ryaw)
        cy_w = ry + CAM_X_OFFSET * math.sin(ryaw)

        offset_norm = (x_opt / z_opt) / TAN_HALF_HFOV if z_opt > 0.05 else 99.0
        loss_geom = (z_opt <= 0.0) or (abs(offset_norm) > 1.0)
        loss_depth = (z_opt <= 0.40) or (z_opt >= 5.0)
        loss_wall = is_occluded_by_wall(cx_w, cy_w, px, py)
        visible = (not loss_geom) and (not loss_depth) and (not loss_wall)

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
        if visible:
            cx_px = 320.0 + offset_norm * 320.0
            kp = [[cx_px, 200.0, 0.9]] * 17
            kp[5] = [cx_px - 20.0, 180.0, 0.9]
            kp[6] = [cx_px + 20.0, 180.0, 0.9]
            kp[9] = [cx_px - 20.0, 120.0 if self.hand_raised else 240.0, 0.95]
            kp[10] = [cx_px + 20.0, 240.0, 0.9]
            cands.append({
                "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.95,
                "torso_depth_m": float(z_opt), "depth_valid": True, "depth_proven": True,
                "center_offset_x_norm": float(offset_norm), "position_valid": True,
                "near_edge": abs(offset_norm) > 0.70, "keypoints": kp,
            })

        self.pub_obs.publish(String(data=json.dumps({
            "schema_version": "1.0",
            "stamp": {"sec": sec, "nanosec": nsec},
            "frame_id": "camera_color_optical_frame",
            "source_session_id": "gz-real-ablation",
            "camera_ready": True,
            "data_quality": "VALID_RGBD",
            "is_metric_valid": True,
            "candidates": cands,
        })))

        if self.mission_active and self.mission_start_t is not None:
            sm = self.latest_smoothed
            gd = self.latest_guarded
            cv = self.latest_cmd_vel
            od = self.latest_odom
            self.trace.append({
                "t": round(t_sim - self.mission_start_t, 3),
                "dt": round(dt, 4),
                "rx": round(rx, 3), "ry": round(ry, 3), "ryaw": round(ryaw, 4),
                "px": round(px, 3), "py": round(py, 3),
                "visible": visible, "loss_geom": loss_geom, "loss_depth": loss_depth, "loss_wall": loss_wall,
                "dist": round(z_opt, 3), "offset": round(max(-2.0, min(2.0, offset_norm)), 4),
                "sm_vx": round(sm.linear.x, 4) if sm else 0.0,
                "sm_vy": round(sm.linear.y, 4) if sm else 0.0,
                "sm_wz": round(sm.angular.z, 4) if sm else 0.0,
                "gd_vx": round(gd.linear.x, 4) if gd else 0.0,
                "gd_vy": round(gd.linear.y, 4) if gd else 0.0,
                "gd_wz": round(gd.angular.z, 4) if gd else 0.0,
                "cv_vx": round(cv.linear.x, 4) if cv else 0.0,
                "cv_wz": round(cv.angular.z, 4) if cv else 0.0,
                "od_vx": round(od.linear.x, 4) if od else 0.0,
                "od_wz": round(od.angular.z, 4) if od else 0.0,
                "reason": self.latest_guard_reason,
            })


def wait_until(pred, timeout=45.0, step=0.1) -> bool:
    dl = time.time() + timeout
    while time.time() < dl:
        if pred():
            return True
        time.sleep(step)
    return False


def _cleanup_procs(procs: List[subprocess.Popen], pgids: List[int]):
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


def run_one_mode(mode_name: str, pred_enabled: bool, norm_weights: Optional[Tuple[float, float, float]]) -> Dict:
    print(f"\n--- Running Gazebo MPPI Omni Trial: {mode_name} (pred={pred_enabled}, weights={norm_weights}) ---", flush=True)
    pkg_tracking = get_package_share_directory("person_tracking")
    world_path = os.path.join(pkg_tracking, "worlds", "corridor_turns.sdf")
    map_path = os.path.join(pkg_tracking, "maps", "corridor_turns.yaml")
    params_path = os.path.join(pkg_tracking, "config", "navigation_guard_omni.yaml")

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "42"

    procs: List[subprocess.Popen] = []
    procs.append(subprocess.Popen(
        ["ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
         f"world_path:={world_path}", "spawn_x:=0.0", "spawn_y:=0.0", "spawn_yaw:=0.0", "gui:=false"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
    ))

    if norm_weights is None:
        # Production escort_navigation_real.launch.py (Modes 1 & 2)
        procs.append(subprocess.Popen(
            ["ros2", "launch", "person_tracking", "escort_navigation_real.launch.py",
             "use_sim_time:=true", f"map:={map_path}", f"params_file:={params_path}",
             "max_linear_x:=0.30", "max_linear_y:=0.20", "max_angular_z:=0.20",
             "allow_lateral_y:=true", f"predictive_fov_enabled:={'true' if pred_enabled else 'false'}",
             "camera_hfov_deg:=60.0", "camera_x_offset:=0.20"],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        ))
    else:
        # Mode 3/4: Identical stack via experimental_escort_sim.launch.py (0 edits to production)
        w1, w2, w3 = norm_weights
        exp_launch = os.path.join(THIS_DIR, "experimental_escort_sim.launch.py")
        procs.append(subprocess.Popen(
            ["ros2", "launch", exp_launch,
             f"map:={map_path}", f"params_file:={params_path}",
             f"w1:={w1}", f"w2:={w2}", f"w3:={w3}"],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        ))

    pgids = [os.getpgid(p.pid) for p in procs]
    rclpy.init()
    node = GazeboAblationDriver(turn_dir="left", person_speed=0.28, sway_amp=0.22)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    try:
        assert wait_until(lambda: node.clock_sec > 1.0 and node.robot_pose is not None, timeout=45.0), "Gazebo timeout"
        for _ in range(3):
            node.publish_initial_pose()
            time.sleep(0.4)
        assert node.nav_client.wait_for_server(timeout_sec=35.0), "Nav2 action server timeout"
        time.sleep(2.5)

        # Verify single publisher on /cmd_vel (collision_monitor)
        pubs = node.get_publishers_info_by_topic("/cmd_vel")
        cmd_vel_pubs = sorted({p.node_name for p in pubs})

        # Lock passenger
        node.person_enabled = True
        node.hand_raised = True
        assert wait_until(
            lambda: node.latest_session and node.latest_session.get("locked") is True
            and node.latest_session.get("state") == "LOCKED_WAIT_DESTINATION",
            timeout=15.0,
        ), f"Lock failed: {node.latest_session}"
        node.hand_raised = False

        sess_id = node.latest_session["session_id"]
        gx, gy, gyaw = node.goal_xy
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        node.mission_start_t = node.clock_sec
        node.mission_active = True
        sfut = node.nav_client.send_goal_async(goal)
        assert wait_until(lambda: sfut.done(), timeout=15.0), "send_goal timeout"
        gh = sfut.result()
        assert gh.accepted, "Nav2 goal rejected"
        nav2_uuid = "".join(f"{b:02x}" for b in gh.goal_id.uuid)

        node.pub_nav_status.publish(String(data=json.dumps({
            "schema_version": "1.0", "session_id": sess_id,
            "mission_id": f"mis_{mode_name}", "goal_attempt_id": f"att_{mode_name}",
            "nav2_uuid": nav2_uuid, "destination_id": "corridor_left",
            "status": "NAVIGATING", "nav_event": "NAVIGATION_STARTED", "is_terminal": False,
        })))

        rfut = gh.get_result_async()
        dl = time.time() + 110.0
        aborted_safety = False
        while time.time() < dl and not rfut.done():
            if node.safety_requests:
                gh.cancel_goal_async()
                aborted_safety = True
                break
            time.sleep(0.1)

        if not rfut.done() and not aborted_safety:
            gh.cancel_goal_async()
            status_str = "TIMEOUT"
        else:
            wait_until(lambda: rfut.done(), timeout=6.0)
            code = rfut.result().status if rfut.done() else -1
            status_str = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(code, f"STATUS_{code}")
            if aborted_safety:
                status_str = "SAFETY_ABORT_CANCELED"
        node.mission_active = False

        elapsed = node.clock_sec - (node.mission_start_t or node.clock_sec)
        tr = node.trace
        vis_offs = [abs(x["offset"]) for x in tr if x["visible"]]
        geom_loss_s = sum(x["dt"] for x in tr if x["loss_geom"])
        depth_loss_s = sum(x["dt"] for x in tr if x["loss_depth"])
        wall_loss_s = sum(x["dt"] for x in tr if x["loss_wall"])
        unobs_s = sum(x["dt"] for x in tr if not x["visible"])
        dvx = [abs(tr[i]["gd_vx"] - tr[i - 1]["gd_vx"]) for i in range(1, len(tr))]
        dwz = [abs(tr[i]["gd_wz"] - tr[i - 1]["gd_wz"]) for i in range(1, len(tr))]
        dur_tr = max(0.05, sum(x["dt"] for x in tr))

        summary = {
            "mode": mode_name,
            "pred_enabled": pred_enabled,
            "weights": list(norm_weights) if norm_weights else None,
            "status": status_str,
            "elapsed_sim_s": round(elapsed, 2),
            "corner_passed": node.corner_passed_t is not None,
            "time_to_corner_s": round(node.corner_passed_t, 2) if node.corner_passed_t is not None else None,
            "cmd_vel_publishers": cmd_vel_pubs,
            "samples": len(tr),
            "p95_abs_offset_visible": round(float(np.percentile(vis_offs, 95)), 4) if vis_offs else 0.0,
            "max_abs_offset_visible": round(float(np.max(vis_offs)), 4) if vis_offs else 0.0,
            "loss_geom_fov_s": round(geom_loss_s, 3),
            "loss_depth_s": round(depth_loss_s, 3),
            "loss_wall_occ_s": round(wall_loss_s, 3),
            "total_unobs_s": round(unobs_s, 3),
            "mean_dvx_step": round(float(np.mean(dvx)), 5) if dvx else 0.0,
            "mean_dwz_step": round(float(np.mean(dwz)), 5) if dwz else 0.0,
            "tv_vx_per_s": round(float(np.sum(dvx)) / dur_tr, 4) if dvx else 0.0,
            "tv_wz_per_s": round(float(np.sum(dwz)) / dur_tr, 4) if dwz else 0.0,
            "compute_ms_mean": round(float(np.mean(node.compute_ms_samples)), 4) if node.compute_ms_samples else None,
            "compute_ms_max": round(float(np.max(node.compute_ms_samples)), 4) if node.compute_ms_samples else None,
            "guard_reasons": node.guard_reasons,
            "trace_len": len(tr),
        }
        print(json.dumps(summary, indent=2), flush=True)
        return {"summary": summary, "trace": tr}
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        _cleanup_procs(procs, pgids)
        time.sleep(2.0)


def main():
    os.environ["ROS_DOMAIN_ID"] = "42"
    modes = [
        ("GZ_PRED_OFF", False, None),
        ("GZ_PRED_LEGACY", True, None),
        ("GZ_NORM_15_50_35", True, (0.15, 0.50, 0.35)),
        ("GZ_NORM_25_40_35", True, (0.25, 0.40, 0.35)),
    ]
    summaries = []
    traces = {}
    for name, pred_on, w in modes:
        res = run_one_mode(name, pred_on, w)
        summaries.append(res["summary"])
        traces[name] = res["trace"]

    with open(os.path.join(RESULTS_DIR, "phase5_gazebo_ablation.json"), "w", encoding="utf-8") as f:
        json.dump({"ros_domain_id": 42, "scenario": "corridor_turns_left_90_real_limits_0.30_0.20_0.20", "trials": summaries}, f, indent=2)
    with open(os.path.join(RESULTS_DIR, "phase5_gazebo_traces.json"), "w", encoding="utf-8") as f:
        json.dump(traces, f)
    print("\nGAZEBO ABLATION COMPLETED SUCCESSFULLY.", flush=True)


if __name__ == "__main__":
    main()
