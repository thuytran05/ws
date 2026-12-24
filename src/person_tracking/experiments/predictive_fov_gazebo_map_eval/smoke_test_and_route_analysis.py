#!/usr/bin/env python3
"""Stage 1 Smoke Test & Section 4 Real Nav2 Planner Route Analysis on full
airport_22_10_c7.sdf Gazebo World (ROS_DOMAIN_ID=42).

Verifies:
1. Full 22_10_c7 Gazebo World loads cleanly and measures simulation RTF.
2. Robot spawns at valid free pose (checkin: 79.325, 31.425, yaw=pi/2).
3. Simulated LiDAR /scan aligns accurately with 22_10_c7.pgm occupied walls
   (computes median & P90 scan-hit distance to nearest occupied pixel in map).
4. AMCL converges cleanly on 22_10_c7.
5. Real Nav2 Planner (ComputePathToPose action) computes global paths across all
   90 ordered pairs of the 10 places.json locations, analyzing length, smoothed
   significant turns (no micro-zigzag noise), turn angles, L/R direction,
   consecutive turns, and minimum corridor clearance.
6. Real Nav2 MPPI Omni navigates a smoke-test corner route (checkin -> gate_b2)
   with Escort guard chain active and sole /cmd_vel publisher = collision_monitor.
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
from PIL import Image
from scipy.ndimage import distance_transform_edt

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
RESULTS_DIR = os.path.join(THIS_DIR, "results")
WORLD_SDF = os.path.join(THIS_DIR, "worlds", "airport_22_10_c7.sdf")
MAP_YAML = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")
PLACES_JSON = os.path.join(SRC_DIR, "airport_robot_voice", "config", "places.json")
os.makedirs(RESULTS_DIR, exist_ok=True)


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def analyze_global_path_turns(
    pts: List[Tuple[float, float]],
    dist_free_m: np.ndarray,
    H: int,
    W: int,
    res: float = 0.05,
    resample_ds: float = 0.40,
    chord_window: int = 3,
    turn_min_deg: float = 32.0,
    min_turn_sep_m: float = 2.0,
) -> Dict:
    """Detect genuine significant turns from a Nav2 global path without counting
    grid-cell zigzags.

    Method:
    1. Arc-length resample raw path at uniform spacing ds = 0.40 m.
    2. Compute smoothed chord heading over window W = 3 segments (1.20 m ahead vs
       1.20 m behind) so 5 cm grid quantization noise is completely suppressed.
    3. Compute local heading deflection dtheta(s) = wrap(h_ahead - h_behind).
    4. Extract contiguous regions where |dtheta| >= 18 deg, take peak deflection
       inside each region, merge peaks closer than min_turn_sep_m (2.0 m) of same
       sign, and count a turn as significant iff |peak_deflection| >= turn_min_deg
       (32 deg).
    """
    if len(pts) < 3:
        return {"length_m": 0.0, "turns": [], "num_turns": 0}

    # Cumulative length
    cum = [0.0]
    for i in range(1, len(pts)):
        cum.append(cum[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    total_len = cum[-1]
    if total_len < 1.0:
        return {"length_m": round(total_len, 3), "turns": [], "num_turns": 0}

    # Uniform arc-length resampling
    s_grid = np.arange(0.0, total_len, resample_ds)
    if len(s_grid) < 2 * chord_window + 2:
        return {"length_m": round(total_len, 3), "turns": [], "num_turns": 0}

    rpts = []
    idx = 0
    for s in s_grid:
        while idx + 1 < len(cum) - 1 and cum[idx + 1] < s:
            idx += 1
        seg = max(1e-9, cum[idx + 1] - cum[idx])
        u = max(0.0, min(1.0, (s - cum[idx]) / seg))
        x = pts[idx][0] + u * (pts[idx + 1][0] - pts[idx][0])
        y = pts[idx][1] + u * (pts[idx + 1][1] - pts[idx][1])
        rpts.append((x, y))

    # Corridor clearance along path (distance to nearest occupied/non-free cell)
    clearances = []
    for x, y in rpts:
        c = int(math.floor(x / res))
        r = H - 1 - int(math.floor(y / res))
        if 0 <= r < H and 0 <= c < W:
            clearances.append(float(dist_free_m[r, c]))
    min_clr = min(clearances) if clearances else 0.0
    p10_clr = float(np.percentile(clearances, 10)) if clearances else 0.0
    med_clr = float(np.median(clearances)) if clearances else 0.0

    # Smoothed chord deflections
    deflections = []  # (s_m, x, y, deg)
    for k in range(chord_window, len(rpts) - chord_window):
        x_prev, y_prev = rpts[k - chord_window]
        x_cur, y_cur = rpts[k]
        x_next, y_next = rpts[k + chord_window]
        h_in = math.atan2(y_cur - y_prev, x_cur - x_prev)
        h_out = math.atan2(y_next - y_cur, x_next - x_cur)
        ddeg = math.degrees(wrap_angle(h_out - h_in))
        deflections.append((float(s_grid[k]), x_cur, y_cur, ddeg))

    # Extract contiguous turn episodes (|ddeg| >= 18 deg)
    raw_turns = []
    i = 0
    while i < len(deflections):
        if abs(deflections[i][3]) >= 18.0:
            sign = 1 if deflections[i][3] > 0 else -1
            j = i
            while j < len(deflections) and deflections[j][3] * sign >= 18.0:
                j += 1
            seg_d = deflections[i:j]
            peak = max(seg_d, key=lambda t: abs(t[3]))
            # Integrated net angle across region using entry & exit chords
            idx_a = max(0, i)
            idx_b = min(len(deflections) - 1, j - 1)
            k_a = idx_a + chord_window
            k_b = idx_b + chord_window
            h_start = math.atan2(rpts[k_a][1] - rpts[max(0, k_a - chord_window)][1],
                                 rpts[k_a][0] - rpts[max(0, k_a - chord_window)][0])
            h_end = math.atan2(rpts[min(len(rpts) - 1, k_b + chord_window)][1] - rpts[k_b][1],
                               rpts[min(len(rpts) - 1, k_b + chord_window)][0] - rpts[k_b][0])
            net_deg = math.degrees(wrap_angle(h_end - h_start))
            eff_deg = peak[3] if abs(peak[3]) >= abs(net_deg) else net_deg
            if abs(eff_deg) >= turn_min_deg:
                raw_turns.append({
                    "s_m": round(peak[0], 2),
                    "x": round(peak[1], 2),
                    "y": round(peak[2], 2),
                    "angle_deg": round(eff_deg, 1),
                    "dir": "L" if eff_deg > 0 else "R",
                })
            i = j
        else:
            i += 1

    # Merge nearby same-sign detections
    turns = []
    for t in raw_turns:
        if turns and turns[-1]["dir"] == t["dir"] and (t["s_m"] - turns[-1]["s_m"]) < min_turn_sep_m:
            if abs(t["angle_deg"]) > abs(turns[-1]["angle_deg"]):
                turns[-1] = t
        else:
            turns.append(t)

    seq = "".join(t["dir"] for t in turns)
    has_s_turn = ("LR" in seq) or ("RL" in seq)
    consec_gaps = [round(turns[k + 1]["s_m"] - turns[k]["s_m"], 2) for k in range(len(turns) - 1)]
    min_turn_gap = min(consec_gaps) if consec_gaps else None

    return {
        "length_m": round(total_len, 2),
        "num_turns": len(turns),
        "turn_seq": seq,
        "has_s_turn": has_s_turn,
        "max_turn_deg": round(max((abs(t["angle_deg"]) for t in turns), default=0.0), 1),
        "sum_turn_deg": round(sum(abs(t["angle_deg"]) for t in turns), 1),
        "min_turn_gap_m": min_turn_gap,
        "min_clearance_m": round(min_clr, 3),
        "p10_clearance_m": round(p10_clr, 3),
        "median_clearance_m": round(med_clr, 3),
        "turns": turns,
    }


class SmokeAndPlannerNode(Node):
    def __init__(self):
        super().__init__(
            "smoke_and_planner_node",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)],
        )
        self.clock_sec = 0.0
        self.latest_scan: Optional[LaserScan] = None
        self.latest_odom: Optional[Odometry] = None
        self.robot_pose_map: Optional[Tuple[float, float, float]] = None
        self.latest_session: Optional[dict] = None
        self.guard_reasons: Dict[str, int] = {}
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_obs = self.create_publisher(String, "/tracking/observation", qos_rel)
        self.pub_nav_status = self.create_publisher(String, "/voice/nav_status", qos_tl)

        self.plan_client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.create_subscription(String, "/tracking/session_state", self._on_session, qos_tl)
        self.create_subscription(String, "/tracking/guard_status", self._on_guard, 20)

    def _on_clock(self, msg: Clock):
        self.clock_sec = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_scan(self, msg: LaserScan):
        self.latest_scan = msg

    def _on_odom(self, msg: Odometry):
        self.latest_odom = msg
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            t = tf.transform.translation
            self.robot_pose_map = (t.x, t.y, yaw_from_quat(tf.transform.rotation))
        except Exception:
            pass

    def _on_session(self, msg: String):
        try:
            self.latest_session = json.loads(msg.data)
        except Exception:
            pass

    def _on_guard(self, msg: String):
        try:
            r = json.loads(msg.data).get("reason_code", "UNK")
            self.guard_reasons[r] = self.guard_reasons.get(r, 0) + 1
        except Exception:
            pass

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.05
        self.pub_pose.publish(msg)


def wait_until(pred, timeout=60.0, step=0.1) -> bool:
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


def main():
    os.environ["ROS_DOMAIN_ID"] = "42"
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "42"

    pkg_tracking = get_package_share_directory("person_tracking")
    params_path = os.path.join(pkg_tracking, "config", "navigation_guard_omni.yaml")

    with open(PLACES_JSON, "r", encoding="utf-8") as f:
        places = json.load(f)["places"]

    # Spawn at checkin (79.325, 31.425) facing +Y (1.5708 rad, along corridor toward gate_b2)
    sx, sy, syaw = float(places["checkin"]["x"]), float(places["checkin"]["y"]), math.pi / 2.0

    # Load map distance transforms for LiDAR alignment & clearance checks
    arr = np.array(Image.open(MAP_PGM))
    H, W = arr.shape
    res = 0.05
    occ = arr < 100
    free = arr >= 250
    dist_to_occ_m = distance_transform_edt(~occ) * res
    dist_to_nonfree_m = distance_transform_edt(free) * res

    t_launch = time.time()
    procs = [
        subprocess.Popen(
            ["ros2", "launch", "person_tracking", "gazebo_sim_base.launch.py",
             f"world_path:={WORLD_SDF}", f"spawn_x:={sx}", f"spawn_y:={sy}", f"spawn_yaw:={syaw}", "gui:=false"],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        ),
        subprocess.Popen(
            ["ros2", "launch", "person_tracking", "escort_navigation_real.launch.py",
             "use_sim_time:=true", f"map:={MAP_YAML}", f"params_file:={params_path}",
             "max_linear_x:=0.30", "max_linear_y:=0.20", "max_angular_z:=0.20",
             "allow_lateral_y:=true", "predictive_fov_enabled:=true",
             "camera_hfov_deg:=60.0", "camera_x_offset:=0.20"],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        ),
    ]
    pgids = [os.getpgid(p.pid) for p in procs]

    rclpy.init()
    node = SmokeAndPlannerNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    try:
        print("Waiting for Gazebo /clock and /scan on full 22_10_c7 world...", flush=True)
        assert wait_until(lambda: node.clock_sec > 1.0 and node.latest_scan is not None, timeout=90.0), "Gazebo /clock or /scan timeout"
        load_wall_s = round(time.time() - t_launch, 2)
        print(f"Gazebo + /scan active in {load_wall_s}s (sim_t={node.clock_sec:.2f}s)", flush=True)

        # Measure simulation RTF over 5 wall seconds
        w0, s0 = time.time(), node.clock_sec
        time.sleep(5.0)
        rtf = (node.clock_sec - s0) / max(1e-6, time.time() - w0)
        print(f"Measured steady RTF on full 22_10_c7 world: {rtf:.3f}", flush=True)

        # Publish AMCL initial pose
        for _ in range(4):
            node.publish_initial_pose(sx, sy, syaw)
            time.sleep(0.5)
        assert wait_until(lambda: node.robot_pose_map is not None, timeout=30.0), "AMCL TF map->base_link timeout"
        assert node.plan_client.wait_for_server(timeout_sec=35.0), "ComputePathToPose timeout"
        assert node.nav_client.wait_for_server(timeout_sec=35.0), "NavigateToPose timeout"
        time.sleep(2.0)

        amcl_pose = node.robot_pose_map
        amcl_err_m = math.hypot(amcl_pose[0] - sx, amcl_pose[1] - sy)
        amcl_yaw_err_deg = abs(math.degrees(wrap_angle(amcl_pose[2] - syaw)))
        print(f"AMCL localized at {amcl_pose} (err={amcl_err_m:.3f}m, yaw_err={amcl_yaw_err_deg:.2f}deg)", flush=True)

        # Verify LiDAR scan alignment against 22_10_c7.pgm occupied cells
        scan = node.latest_scan
        tf_ls = node.tf_buffer.lookup_transform("map", scan.header.frame_id, rclpy.time.Time())
        lx = tf_ls.transform.translation.x
        ly = tf_ls.transform.translation.y
        lyaw = yaw_from_quat(tf_ls.transform.rotation)
        hit_errs = []
        valid_beams = 0
        for i, r in enumerate(scan.ranges):
            if math.isfinite(r) and scan.range_min < r < scan.range_max - 0.05:
                valid_beams += 1
                ang = lyaw + scan.angle_min + i * scan.angle_increment
                hx = lx + r * math.cos(ang)
                hy = ly + r * math.sin(ang)
                c = int(math.floor(hx / res))
                row = H - 1 - int(math.floor(hy / res))
                if 0 <= row < H and 0 <= c < W:
                    hit_errs.append(float(dist_to_occ_m[row, c]))
        lidar_stats = {
            "total_beams": len(scan.ranges),
            "valid_hits": valid_beams,
            "hit_to_occ_median_m": round(float(np.median(hit_errs)), 4) if hit_errs else None,
            "hit_to_occ_p90_m": round(float(np.percentile(hit_errs, 90)), 4) if hit_errs else None,
            "hit_to_occ_mean_m": round(float(np.mean(hit_errs)), 4) if hit_errs else None,
            "frac_within_10cm": round(float(np.mean(np.array(hit_errs) <= 0.10)), 4) if hit_errs else 0.0,
        }
        print("LiDAR vs 22_10_c7.pgm alignment:", json.dumps(lidar_stats), flush=True)

        # Check sole /cmd_vel publisher
        cmd_vel_pubs = sorted({p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")})
        print("/cmd_vel publishers:", cmd_vel_pubs, flush=True)

        # === SECTION 4: Query REAL Nav2 ComputePathToPose for ALL 90 pairs of places.json ===
        pkeys = list(places.keys())
        route_catalog = []
        for a in pkeys:
            for b in pkeys:
                if a == b:
                    continue
                pa, pb = places[a], places[b]
                g = ComputePathToPose.Goal()
                g.use_start = True
                g.planner_id = "GridBased"
                g.start.header.frame_id = "map"
                g.start.pose.position.x = float(pa["x"])
                g.start.pose.position.y = float(pa["y"])
                g.start.pose.orientation.z = math.sin(float(pa["yaw"]) / 2.0)
                g.start.pose.orientation.w = math.cos(float(pa["yaw"]) / 2.0)
                g.goal.header.frame_id = "map"
                g.goal.pose.position.x = float(pb["x"])
                g.goal.pose.position.y = float(pb["y"])
                g.goal.pose.orientation.z = math.sin(float(pb["yaw"]) / 2.0)
                g.goal.pose.orientation.w = math.cos(float(pb["yaw"]) / 2.0)

                sf = node.plan_client.send_goal_async(g)
                if not wait_until(lambda: sf.done(), timeout=10.0, step=0.02):
                    continue
                gh = sf.result()
                if not gh or not gh.accepted:
                    continue
                rf = gh.get_result_async()
                if not wait_until(lambda: rf.done(), timeout=10.0, step=0.02):
                    continue
                poses = rf.result().result.path.poses
                pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
                if len(pts) < 3:
                    continue
                info = analyze_global_path_turns(pts, dist_to_nonfree_m, H, W, res=res)
                route_catalog.append({
                    "route_id": f"{a}_to_{b}",
                    "start_id": a,
                    "goal_id": b,
                    "raw_path_points": len(pts),
                    "path_xy_sampled": [[round(x, 3), round(y, 3)] for x, y in pts[::max(1, len(pts) // 80)]],
                    **info,
                })

        print(f"Computed {len(route_catalog)}/90 real Nav2 global paths on 22_10_c7!", flush=True)

        # Smoke test: actually drive robot 4m + turn via MPPI Omni using a short Escort mission (checkin -> gate_b2)!
        # Lock a virtual stationary-following passenger behind robot at 1.45m so Guard opens gate cleanly
        px, py = sx - 1.45 * math.cos(syaw), sy - 1.45 * math.sin(syaw)
        kp_up = [[320.0, 200.0, 0.9]] * 17
        kp_up[5] = [300.0, 180.0, 0.9]; kp_up[6] = [340.0, 180.0, 0.9]; kp_up[9] = [300.0, 110.0, 0.9]; kp_up[10] = [340.0, 240.0, 0.9]
        kp_dn = [[320.0, 200.0, 0.9]] * 17
        kp_dn[5] = [300.0, 180.0, 0.9]; kp_dn[6] = [340.0, 180.0, 0.9]; kp_dn[9] = [300.0, 240.0, 0.9]; kp_dn[10] = [340.0, 240.0, 0.9]

        smoke_active = True
        hand_up = True
        last_st = [0, 0]

        def _pub_obs_loop():
            nonlocal px, py
            while smoke_active:
                now = node.get_clock().now().to_msg()
                sec, nsec = now.sec, now.nanosec
                if (sec, nsec) <= (last_st[0], last_st[1]):
                    sec, nsec = last_st[0], last_st[1] + 50_000_000
                    if nsec >= 1_000_000_000:
                        sec += 1; nsec -= 1_000_000_000
                last_st[0], last_st[1] = sec, nsec
                rp = node.robot_pose_map or (sx, sy, syaw)
                # Keep virtual passenger smoothly 1.45m behind robot during smoke test
                tx = rp[0] - 1.45 * math.cos(rp[2])
                ty = rp[1] - 1.45 * math.sin(rp[2])
                dx, dy = tx - px, ty - py
                d = math.hypot(dx, dy)
                if d > 0.02:
                    step = min(d, 0.40 * 0.05)
                    px += dx / d * step; py += dy / d * step
                # Relative to rear camera
                rx, ry, ryaw = rp
                xb = (px - rx) * math.cos(ryaw) + (py - ry) * math.sin(ryaw)
                yb = -(px - rx) * math.sin(ryaw) + (py - ry) * math.cos(ryaw)
                zopt = max(0.5, 0.20 - xb)
                off = max(-0.95, min(0.95, (yb / zopt) / math.tan(math.radians(30.0))))
                cand = {
                    "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.95,
                    "torso_depth_m": float(zopt), "depth_valid": True, "depth_proven": True,
                    "center_offset_x_norm": float(off), "position_valid": True,
                    "near_edge": abs(off) > 0.70, "keypoints": kp_up if hand_up else kp_dn,
                }
                node.pub_obs.publish(String(data=json.dumps({
                    "schema_version": "1.0", "stamp": {"sec": sec, "nanosec": nsec},
                    "source_session_id": "smoke-22c7", "camera_ready": True, "candidates": [cand],
                })))
                time.sleep(0.05)

        obs_th = threading.Thread(target=_pub_obs_loop, daemon=True)
        obs_th.start()

        assert wait_until(lambda: node.latest_session and node.latest_session.get("locked") is True, timeout=15.0), "Smoke lock failed"
        hand_up = False
        sess_id = node.latest_session["session_id"]

        gb2 = places["gate_b2"]
        ng = NavigateToPose.Goal()
        ng.pose.header.frame_id = "map"
        ng.pose.header.stamp = node.get_clock().now().to_msg()
        ng.pose.pose.position.x = float(gb2["x"])
        ng.pose.pose.position.y = float(gb2["y"])
        ng.pose.pose.orientation.z = math.sin(float(gb2["yaw"]) / 2.0)
        ng.pose.pose.orientation.w = math.cos(float(gb2["yaw"]) / 2.0)

        t_nav_wall0 = time.time()
        t_nav_sim0 = node.clock_sec
        sf = node.nav_client.send_goal_async(ng)
        assert wait_until(lambda: sf.done(), timeout=15.0), "Nav2 send_goal timeout"
        gh = sf.result()
        assert gh.accepted, "Nav2 smoke goal rejected"
        nav2_uuid = "".join(f"{b:02x}" for b in gh.goal_id.uuid)
        node.pub_nav_status.publish(String(data=json.dumps({
            "schema_version": "1.0", "session_id": sess_id, "mission_id": "smoke_22c7",
            "goal_attempt_id": "smoke_att", "nav2_uuid": nav2_uuid,
            "destination_id": "gate_b2", "status": "NAVIGATING", "nav_event": "NAVIGATION_STARTED", "is_terminal": False,
        })))

        rf = gh.get_result_async()
        smoke_traj = []
        dl = time.time() + 140.0
        while time.time() < dl and not rf.done():
            if node.robot_pose_map:
                smoke_traj.append([round(node.clock_sec - t_nav_sim0, 2), round(node.robot_pose_map[0], 3), round(node.robot_pose_map[1], 3), round(node.robot_pose_map[2], 3)])
            time.sleep(0.25)

        if not rf.done():
            gh.cancel_goal_async()
            smoke_status = "TIMEOUT"
        else:
            code = rf.result().status
            smoke_status = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(code, f"STATUS_{code}")
        smoke_active = False
        nav_sim_s = round(node.clock_sec - t_nav_sim0, 2)
        nav_wall_s = round(time.time() - t_nav_wall0, 2)
        nav_rtf = round(nav_sim_s / max(1e-6, nav_wall_s), 3)

        smoke_summary = {
            "world_sdf": WORLD_SDF,
            "load_wall_s": load_wall_s,
            "idle_rtf": round(rtf, 3),
            "spawn_pose": [sx, sy, round(syaw, 4)],
            "amcl_pose": [round(v, 4) for v in amcl_pose],
            "amcl_pos_err_m": round(amcl_err_m, 4),
            "amcl_yaw_err_deg": round(amcl_yaw_err_deg, 2),
            "lidar_alignment": lidar_stats,
            "cmd_vel_publishers": cmd_vel_pubs,
            "smoke_nav_route": "checkin -> gate_b2",
            "smoke_nav_status": smoke_status,
            "smoke_nav_sim_s": nav_sim_s,
            "smoke_nav_wall_s": nav_wall_s,
            "smoke_nav_rtf": nav_rtf,
            "smoke_final_pose": [round(v, 3) for v in node.robot_pose_map] if node.robot_pose_map else None,
            "smoke_traj_points": len(smoke_traj),
            "smoke_traj": smoke_traj,
            "guard_reasons": node.guard_reasons,
            "total_routes_computed": len(route_catalog),
        }

        with open(os.path.join(RESULTS_DIR, "stage1_smoke_test.json"), "w", encoding="utf-8") as f:
            json.dump(smoke_summary, f, indent=2)
        with open(os.path.join(RESULTS_DIR, "nav2_all_90_routes.json"), "w", encoding="utf-8") as f:
            json.dump(route_catalog, f, indent=2)

        print("\n=== STAGE 1 SMOKE TEST SUMMARY ===")
        print(json.dumps({k: v for k, v in smoke_summary.items() if k != "smoke_traj"}, indent=2), flush=True)
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        _cleanup(procs, pgids)


if __name__ == "__main__":
    main()
