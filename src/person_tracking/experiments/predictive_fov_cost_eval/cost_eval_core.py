#!/usr/bin/env python3
"""Core mathematical evaluation and closed-loop 2D simulation harness for
predictive rear-camera FOV cost function weight survey.

IMPORTANT:
- Imports and uses production VelocityGuard, GuardLimits, and PassengerLockManager
  WITHOUT modifying production source code.
- Preserves ALL fixed algorithm parameters, candidate generation, 4-step rollout,
  FOV constraints (0.88 / 0.95 / 0.015), soft zone (0.55), camera geometry
  (camera_x_offset=+0.20m, HFOV=60 deg), distance scaling (2.0-2.5m, resume 2.2m),
  and safety gates.
"""

from dataclasses import dataclass, field
import heapq
import json
import math
import os
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState
from person_tracking.velocity_guard import GuardLimits, VelocityGuard

SOFT_ZONE = 0.55
RECOVERY_FOV_LIMIT = 0.95
J3_DENOM = RECOVERY_FOV_LIMIT - SOFT_ZONE  # 0.40


def compute_old_equivalent_weights(omega_max: float) -> Tuple[float, float, float]:
    """Convert legacy cost J_old = -2*r + 5*|w - w_n| + 1.5*max(0, E - 0.55)
    into equivalent normalized weights (w1, w2, w3) summing to 1."""
    if not isinstance(omega_max, (int, float)) or not math.isfinite(omega_max) or omega_max <= 0.0:
        raise ValueError(f"Invalid omega_max={omega_max}; must be finite and > 0.")
    a1 = 2.0
    a2 = 5.0 * (2.0 * float(omega_max))
    a3 = 1.5 * J3_DENOM  # 0.6
    total = a1 + a2 + a3
    return (a1 / total, a2 / total, a3 / total)


def generate_simplex_weights(n_steps: int = 10) -> List[Tuple[float, float, float]]:
    """Generate exact simplex grid w1=i/n, w2=j/n, w3=k/n with i+j+k=n (66 configs for n=10)."""
    out = []
    for i in range(n_steps + 1):
        for j in range(n_steps + 1 - i):
            k = n_steps - i - j
            out.append((round(i / n_steps, 6), round(j / n_steps, 6), round(k / n_steps, 6)))
    return out


class NormalizedCostVelocityGuard(VelocityGuard):
    """Experimental subclass of VelocityGuard using normalized multi-objective cost:
        J1 = 1 - r
        J2 = |omega - omega_n| / (2 * omega_max)
        J3 = max(0, E - 0.55) / (0.95 - 0.55)
        J  = w1 * J1 + w2 * J2 + w3 * J3
    All candidate generation, kinematics rollout, constraints, tie-breaking order,
    and safety gates remain 100% identical to production VelocityGuard.
    """

    def __init__(
        self,
        limits: Optional[GuardLimits] = None,
        weights: Tuple[float, float, float] = (0.4, 0.4, 0.2),
        use_legacy_cost: bool = False,
    ):
        super().__init__(limits=limits)
        if not math.isfinite(self.limits.max_angular_z) or self.limits.max_angular_z <= 0.0:
            raise ValueError(f"Invalid max_angular_z={self.limits.max_angular_z}; must be > 0.")
        w1, w2, w3 = weights
        if any((not math.isfinite(w)) or w < -1e-12 for w in (w1, w2, w3)):
            raise ValueError(f"Weights must be finite and >= 0, got {weights}")
        if abs((w1 + w2 + w3) - 1.0) > 1e-6:
            raise ValueError(f"Weights must sum to 1.0, got {weights} (sum={w1 + w2 + w3})")
        self.w1 = float(w1)
        self.w2 = float(w2)
        self.w3 = float(w3)
        self.use_legacy_cost = bool(use_legacy_cost)
        self.last_eval_debug: Dict = {}

    def _select_predictive_twist(
        self, v_x_allowed: float, angular_z_in: float, depth: float, offset: float, v_y_allowed: float = 0.0
    ) -> Tuple[float, float, float, float, str]:
        tan_half = math.tan(math.radians(self.limits.camera_hfov_deg / 2.0))
        x0 = self.limits.camera_x_offset - depth
        y0 = depth * offset * tan_half
        pvx, pvy = self._person_vel_base

        omega_max = self.limits.max_angular_z
        if not math.isfinite(omega_max) or omega_max <= 0.0:
            return 0.0, 0.0, 0.0, abs(offset), "INVALID_OMEGA_MAX"

        w_nav = max(-omega_max, min(omega_max, angular_z_in))
        w_trim = 0.0
        if abs(offset) > self.limits.deadband_offset:
            w_trim = max(-self.limits.trim_angular_max, min(self.limits.trim_angular_max, -self.limits.trim_kp * offset))
        w_assist = max(-omega_max, min(omega_max, w_nav + w_trim))

        w_options = [w_nav]
        if abs(w_nav) > 0.04:
            w_options.extend([0.5 * w_nav, 0.25 * w_nav, 0.0])
        if abs(w_nav) <= 0.12 or (w_assist * w_nav >= 0.0):
            if abs(w_assist - w_nav) > 0.01:
                w_options.append(w_assist)

        vy_options = [v_y_allowed, 0.0] if abs(v_y_allowed) > 1e-4 else [0.0]
        candidates = []
        for sv in (1.0, 0.65, 0.35, 0.15):
            vc = v_x_allowed * sv
            if vc > 1e-4:
                for vyc in vy_options:
                    for wc in w_options:
                        candidates.append((vc, vyc, wc))
        if abs(w_nav) > 0.02:
            candidates.append((0.0, 0.0, w_nav))
        candidates.append((0.0, 0.0, 0.0))

        steps = (0.2, 0.4, 0.6, 0.8)
        best_moving = None
        best_moving_cost = float("inf")
        best_any_offset = abs(offset)
        valid_records = []

        curr_abs_off = abs(offset)
        in_outer_band = curr_abs_off > self.limits.predictive_fov_limit
        denom_v = max(v_x_allowed, 1e-4)
        denom_w = 2.0 * omega_max

        for vc, vyc, wc in candidates:
            if vc == 0.0 and vyc == 0.0 and wc == 0.0:
                continue
            rx, ry, rth = 0.0, 0.0, 0.0
            max_off = 0.0
            last_off = curr_abs_off
            valid = True
            for t in steps:
                dt = 0.2
                rx += (vc * math.cos(rth) - vyc * math.sin(rth)) * dt
                ry += (vc * math.sin(rth) + vyc * math.cos(rth)) * dt
                rth += wc * dt
                px = x0 + pvx * t
                py = y0 + pvy * t
                dx, dy = px - rx, py - ry
                xb = dx * math.cos(rth) + dy * math.sin(rth)
                yb = -dx * math.sin(rth) + dy * math.cos(rth)
                z_pred = -(xb - self.limits.camera_x_offset)
                if z_pred <= 0.40:
                    valid = False
                    break
                off_pred = abs((yb / z_pred) / tan_half)
                if off_pred > max_off:
                    max_off = off_pred
                last_off = off_pred
                if in_outer_band:
                    if off_pred >= RECOVERY_FOV_LIMIT:
                        valid = False
                        break
                elif off_pred > self.limits.predictive_fov_limit:
                    valid = False
                    break
            if valid and in_outer_band and last_off >= curr_abs_off - 0.015:
                valid = False

            if valid:
                r_val = (vc / denom_v) if (vc > 0.0 and v_x_allowed > 1e-4) else 0.0
                j1 = 1.0 - r_val
                j2 = abs(wc - w_nav) / denom_w
                j3 = max(0.0, max_off - self.limits.predictive_fov_soft_zone) / J3_DENOM
                if self.use_legacy_cost:
                    cost = (
                        -2.0 * (vc / denom_v)
                        + 5.0 * abs(wc - w_nav)
                        + 1.5 * max(0.0, max_off - self.limits.predictive_fov_soft_zone)
                    )
                else:
                    cost = self.w1 * j1 + self.w2 * j2 + self.w3 * j3
                rec = {
                    "vc": vc, "vyc": vyc, "wc": wc, "max_off": max_off,
                    "j1": j1, "j2": j2, "j3": j3, "cost": cost,
                }
                valid_records.append(rec)
                if cost < best_moving_cost:
                    best_moving_cost = cost
                    best_moving = (vc, vyc, wc, max_off, j1, j2, j3, cost)
            best_any_offset = min(best_any_offset, max_off)

        self.last_eval_debug = {
            "num_candidates": len(candidates) - 1,
            "num_valid": len(valid_records),
            "valid_records": valid_records,
            "w_nav": w_nav,
            "v_x_allowed": v_x_allowed,
            "in_outer_band": in_outer_band,
        }

        if best_moving is not None:
            vc, vyc, wc, max_off, j1, j2, j3, cost = best_moving
            self.last_eval_debug["selected"] = {
                "vc": vc, "vyc": vyc, "wc": wc, "max_off": max_off,
                "j1": j1, "j2": j2, "j3": j3, "cost": cost,
            }
            reason = "ESCORT_PREDICTIVE_PASS" if abs(vc - v_x_allowed) < 1e-3 else "ESCORT_PREDICTIVE_SLOW"
            return vc, vyc, wc, max_off, reason

        self.last_eval_debug["selected"] = None
        return 0.0, 0.0, 0.0, best_any_offset, "ESCORT_PREDICTIVE_FOV_WAIT"


# ==============================================================================
# Occupancy Map Loader, A* Global Planner, LiDAR & Camera LOS Raycast
# ==============================================================================

class OccupancyGridMap:
    """2D occupancy grid loader supporting real facility map 22_10_c7.pgm and corridor_turns.pgm."""

    def __init__(self, yaml_path: str):
        self.yaml_path = yaml_path
        meta = {}
        with open(yaml_path, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#") or ":" not in line:
                    continue
                k, v = line.split(":", 1)
                meta[k.strip()] = v.strip()
        img_file = os.path.join(os.path.dirname(yaml_path), meta["image"])
        self.resolution = float(meta["resolution"])
        orig_str = meta["origin"].strip("[]")
        orig_vals = [float(x.strip()) for x in orig_str.split(",")]
        self.origin_x, self.origin_y = orig_vals[0], orig_vals[1]

        arr = np.array(Image.open(img_file))
        self.height, self.width = arr.shape
        self.free_mask = arr >= 250
        self.occ_mask = arr < 100
        self.dist_m = distance_transform_edt(self.free_mask) * self.resolution
        self._path_cache: Dict[Tuple, List[Tuple[float, float]]] = {}

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        gx = int(round((x - self.origin_x) / self.resolution))
        gy = self.height - 1 - int(round((y - self.origin_y) / self.resolution))
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        x = self.origin_x + gx * self.resolution
        y = self.origin_y + (self.height - 1 - gy) * self.resolution
        return x, y

    def clearance_at(self, x: float, y: float) -> float:
        gx, gy = self.world_to_grid(x, y)
        if 0 <= gx < self.width and 0 <= gy < self.height:
            return float(self.dist_m[gy, gx])
        return 0.0

    def is_wall_occluded(self, x1: float, y1: float, x2: float, y2: float) -> bool:
        """Raycast segment (x1,y1)->(x2,y2) against occupied cells."""
        dist = math.hypot(x2 - x1, y2 - y1)
        steps = max(2, int(math.ceil(dist / (self.resolution * 0.8))))
        for i in range(1, steps):
            u = i / steps
            x = x1 + u * (x2 - x1)
            y = y1 + u * (y2 - y1)
            gx, gy = self.world_to_grid(x, y)
            if not (0 <= gx < self.width and 0 <= gy < self.height):
                return True
            if self.occ_mask[gy, gx]:
                return True
        return False

    def scan_sector_mins(self, rx: float, ry: float, ryaw: float, max_range: float = 3.5) -> Tuple[float, float]:
        """Compute left ([0.60, 2.35] rad) and right ([-2.35, -0.60] rad) min wall distance
        matching VelocityGuardNode._on_scan() sectors (fast integer stepping)."""
        res = self.resolution
        ox, oy = self.origin_x, self.origin_y
        w, h = self.width, self.height
        occ = self.occ_mask
        step_r = res * 2.0  # 0.10m step
        left_min = float("inf")
        right_min = float("inf")
        for is_left, angles in (
            (True, (0.65, 0.95, 1.25, 1.57, 1.88, 2.20)),
            (False, (-2.20, -1.88, -1.57, -1.25, -0.95, -0.65)),
        ):
            best = float("inf")
            for rel_ang in angles:
                w_ang = ryaw + rel_ang
                ca, sa = math.cos(w_ang), math.sin(w_ang)
                r = 0.25
                while r <= max_range and r < best:
                    gx = int((rx + r * ca - ox) / res + 0.5)
                    gy = h - 1 - int((ry + r * sa - oy) / res + 0.5)
                    if gx < 0 or gx >= w or gy < 0 or gy >= h or occ[gy, gx]:
                        best = r
                        break
                    r += step_r
            if is_left:
                left_min = best
            else:
                right_min = best
        return left_min, right_min

    def plan_path(
        self, start_xy: Tuple[float, float], goal_xy: Tuple[float, float], min_clear: float = 0.30, ds: int = 4
    ) -> List[Tuple[float, float]]:
        """Centerline-preferring A* path on downsampled grid, smoothed to 0.15m spacing."""
        key = (round(start_xy[0], 2), round(start_xy[1], 2), round(goal_xy[0], 2), round(goal_xy[1], 2), ds)
        if key in self._path_cache:
            return self._path_cache[key]

        dist_ds = self.dist_m[::ds, ::ds]
        hd, wd = dist_ds.shape
        sx, sy = self.world_to_grid(*start_xy)
        gx, gy = self.world_to_grid(*goal_xy)
        s = (sx // ds, sy // ds)
        g = (gx // ds, gy // ds)

        pq = [(0.0, s)]
        g_cost = {s: 0.0}
        parent = {}
        nbrs = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (1, 1, 1.4142),
        ]
        cell_m = self.resolution * ds
        found = False
        while pq:
            _, cur = heapq.heappop(pq)
            if cur == g:
                found = True
                break
            for dx, dy, step in nbrs:
                nx, ny = cur[0] + dx, cur[1] + dy
                if 0 <= nx < wd and 0 <= ny < hd and dist_ds[ny, nx] >= min_clear:
                    pen = 0.35 / max(float(dist_ds[ny, nx]), 0.25)
                    nc = g_cost[cur] + step * cell_m + pen * cell_m
                    if nc < g_cost.get((nx, ny), 1e18):
                        g_cost[(nx, ny)] = nc
                        parent[(nx, ny)] = cur
                        h = math.hypot(nx - g[0], ny - g[1]) * cell_m
                        heapq.heappush(pq, (nc + h, (nx, ny)))
        if not found:
            raise RuntimeError(f"A* found no path from {start_xy} to {goal_xy} on {self.yaml_path}")

        cells = []
        cur = g
        while cur in parent:
            cells.append(cur)
            cur = parent[cur]
        cells.append(s)
        cells.reverse()
        raw = [self.grid_to_world(cx * ds, cy * ds) for cx, cy in cells]
        raw[0] = start_xy
        raw[-1] = goal_xy

        # Smooth with moving average (keeping endpoints fixed and safe)
        pts = [list(p) for p in raw]
        for _ in range(6):
            new_pts = [pts[0]]
            for i in range(1, len(pts) - 1):
                cx = 0.25 * pts[i - 1][0] + 0.50 * pts[i][0] + 0.25 * pts[i + 1][0]
                cy = 0.25 * pts[i - 1][1] + 0.50 * pts[i][1] + 0.25 * pts[i + 1][1]
                if self.clearance_at(cx, cy) >= min_clear:
                    new_pts.append([cx, cy])
                else:
                    new_pts.append(pts[i])
            new_pts.append(pts[-1])
            pts = new_pts

        # Resample uniformly at ~0.15m
        out = [(pts[0][0], pts[0][1])]
        acc = 0.0
        for i in range(1, len(pts)):
            x0, y0 = pts[i - 1]
            x1, y1 = pts[i]
            seg = math.hypot(x1 - x0, y1 - y0)
            if seg < 1e-6:
                continue
            d = 0.15 - acc
            while d <= seg:
                u = d / seg
                out.append((x0 + u * (x1 - x0), y0 + u * (y1 - y0)))
                d += 0.15
            acc = seg - (d - 0.15)
        if math.hypot(out[-1][0] - goal_xy[0], out[-1][1] - goal_xy[1]) > 0.05:
            out.append(goal_xy)

        self._path_cache[key] = out
        return out


# ==============================================================================
# Closed-Loop Escort Scenario Definition & Simulator (20 Hz)
# ==============================================================================

@dataclass
class ClosedLoopScenario:
    scenario_id: str
    split: str  # "dev" or "test"
    map_name: str  # "22_10_c7" or "corridor_turns"
    description: str
    start_xy: Tuple[float, float]
    goal_xy: Tuple[float, float]
    start_yaw: Optional[float] = None  # If None, aligned to initial path tangent
    passenger_behavior: str = "follow"
    # follow | slow | sudden_stop | lateral_swerve | near_edge | move_while_turn | zigzag
    passenger_speed: float = 0.42
    init_dist_m: float = 1.50
    init_offset_norm: float = 0.0
    stop_window_sec: Tuple[float, float] = (0.0, 0.0)
    swerve_amp_m: float = 0.0
    swerve_freq_hz: float = 0.25
    noise_depth_std: float = 0.0
    noise_offset_std: float = 0.0
    noise_odom_v_std: float = 0.0
    noise_odom_w_std: float = 0.0
    frame_drop_prob: float = 0.0
    max_time_sec: float = 110.0
    seed: int = 0
    enable_wall_occlusion: bool = True


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _path_cumlen(pts: List[Tuple[float, float]]) -> List[float]:
    s = [0.0]
    for i in range(1, len(pts)):
        s.append(s[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    return s


def _sample_path_at_s(pts: List[Tuple[float, float]], cum_s: List[float], target_s: float) -> Tuple[float, float, float]:
    if target_s <= 0.0:
        dx = pts[1][0] - pts[0][0]
        dy = pts[1][1] - pts[0][1]
        return pts[0][0], pts[0][1], math.atan2(dy, dx)
    if target_s >= cum_s[-1]:
        dx = pts[-1][0] - pts[-2][0]
        dy = pts[-1][1] - pts[-2][1]
        return pts[-1][0], pts[-1][1], math.atan2(dy, dx)
    lo, hi = 0, len(cum_s) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if cum_s[mid] <= target_s:
            lo = mid
        else:
            hi = mid
    seg = max(1e-6, cum_s[hi] - cum_s[lo])
    u = (target_s - cum_s[lo]) / seg
    x = pts[lo][0] + u * (pts[hi][0] - pts[lo][0])
    y = pts[lo][1] + u * (pts[hi][1] - pts[lo][1])
    ang = math.atan2(pts[hi][1] - pts[lo][1], pts[hi][0] - pts[lo][0])
    return x, y, ang


def _project_robot_s(pts: List[Tuple[float, float]], cum_s: List[float], rx: float, ry: float, hint_idx: int) -> Tuple[float, int]:
    lo = max(0, hint_idx - 15)
    hi = min(len(pts), hint_idx + 40)
    best_i = hint_idx
    best_d2 = float("inf")
    for i in range(lo, hi):
        d2 = (pts[i][0] - rx) ** 2 + (pts[i][1] - ry) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return cum_s[best_i], best_i


def _nav2_like_controller(
    rx: float,
    ry: float,
    ryaw: float,
    pts: List[Tuple[float, float]],
    cum_s: List[float],
    robot_s: float,
    allow_lateral_y: bool,
    vx_max: float = 0.45,
    vy_max: float = 0.20,
    wz_max: float = 1.0,
) -> Tuple[float, float, float]:
    """Deterministic Nav2 MPPI/Pure-Pursuit-like local tracker emitting (vx, vy, wz)
    within navigation_guard.yaml limits."""
    rem_dist = math.hypot(pts[-1][0] - rx, pts[-1][1] - ry)
    if rem_dist <= 0.12:
        return 0.0, 0.0, 0.0

    # Lookahead point 0.85m ahead along path
    la_s = min(cum_s[-1], robot_s + 0.85)
    tx, ty, _ = _sample_path_at_s(pts, cum_s, la_s)
    dx, dy = tx - rx, ty - ry
    # In robot base_link frame
    lx = dx * math.cos(ryaw) + dy * math.sin(ryaw)
    ly = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
    ang_err = math.atan2(ly, lx)

    # Curvature ahead
    wz_cmd = max(-wz_max, min(wz_max, 1.35 * ang_err))
    vx_scale = max(0.20, math.cos(min(math.pi / 2.0, abs(ang_err))))
    if rem_dist < 0.90:
        vx_scale = min(vx_scale, max(0.22, rem_dist / 0.90))
    vx_cmd = vx_max * vx_scale
    if abs(ang_err) > 0.95:
        vx_cmd = min(vx_cmd, 0.08)

    vy_cmd = 0.0
    if allow_lateral_y:
        # Cross-track error relative to nearest path point
        nx, ny, ntang = _sample_path_at_s(pts, cum_s, robot_s)
        ex, ey = nx - rx, ny - ry
        # lateral component in robot frame
        ey_base = -ex * math.sin(ryaw) + ey * math.cos(ryaw)
        vy_cmd = max(-vy_max, min(vy_max, 0.55 * ey_base))

    return vx_cmd, vy_cmd, wz_cmd


def run_closed_loop_episode(
    scenario: ClosedLoopScenario,
    grid_map: OccupancyGridMap,
    limits: GuardLimits,
    weights: Tuple[float, float, float],
    use_legacy_cost: bool = False,
    record_trace: bool = False,
) -> Dict:
    """Run one deterministic 20 Hz closed-loop escort mission using production
    VelocityGuard + PassengerLockManager logic on the given occupancy map."""
    rng = np.random.default_rng(scenario.seed)
    pts = grid_map.plan_path(scenario.start_xy, scenario.goal_xy)
    cum_s = _path_cumlen(pts)
    path_len = cum_s[-1]

    _, _, init_tang = _sample_path_at_s(pts, cum_s, 0.5)
    rx, ry = scenario.start_xy
    ryaw = init_tang if scenario.start_yaw is None else scenario.start_yaw

    tan_half = math.tan(math.radians(limits.camera_hfov_deg / 2.0))
    cam_x_off = limits.camera_x_offset

    # Initial passenger world position behind camera at (init_dist_m, init_offset_norm)
    x_base_0 = cam_x_off - scenario.init_dist_m
    y_base_0 = scenario.init_dist_m * scenario.init_offset_norm * tan_half
    px = rx + x_base_0 * math.cos(ryaw) - y_base_0 * math.sin(ryaw)
    py = ry + x_base_0 * math.sin(ryaw) + y_base_0 * math.cos(ryaw)
    if grid_map.clearance_at(px, py) < 0.28:
        # Find nearest free point behind camera along robot heading (keeping passenger inside corridor)
        best_p = None
        best_clr = grid_map.clearance_at(px, py)
        for d_try in (scenario.init_dist_m, 1.30, 1.10, 0.95, 1.65):
            for s_off in (1.0, 0.5, 0.0, -0.35, 0.35):
                off_t = scenario.init_offset_norm * s_off if abs(scenario.init_offset_norm) > 0.05 else s_off * 0.4
                xb_t = cam_x_off - d_try
                yb_t = d_try * off_t * tan_half
                px_t = rx + xb_t * math.cos(ryaw) - yb_t * math.sin(ryaw)
                py_t = ry + xb_t * math.sin(ryaw) + yb_t * math.cos(ryaw)
                clr = grid_map.clearance_at(px_t, py_t)
                if clr >= 0.28:
                    best_p = (px_t, py_t)
                    break
                if clr > best_clr:
                    best_clr = clr
                    best_p = (px_t, py_t)
            if best_p is not None and grid_map.clearance_at(*best_p) >= 0.28:
                break
        if best_p is not None:
            px, py = best_p

    # Guard and LockManager
    guard = NormalizedCostVelocityGuard(limits=limits, weights=weights, use_legacy_cost=use_legacy_cost)
    lock_mgr = PassengerLockManager(gesture_hold_time_sec=1.0)
    mono_t = 100.0
    dt = 0.05  # 20 Hz

    # Warm-up lock passenger (1.2s stationary hand-raise using COCO 17 keypoints)
    kp_hand_up = [[320.0, 200.0, 0.9]] * 17
    kp_hand_up[5] = [300.0, 180.0, 0.9]   # left shoulder
    kp_hand_up[6] = [340.0, 180.0, 0.9]   # right shoulder
    kp_hand_up[9] = [300.0, 110.0, 0.9]   # left wrist above shoulder
    kp_hand_down = [[320.0, 200.0, 0.9]] * 17
    kp_hand_down[5] = [300.0, 180.0, 0.9]
    kp_hand_down[6] = [340.0, 180.0, 0.9]
    kp_hand_down[9] = [300.0, 240.0, 0.9]
    kp_hand_down[10] = [340.0, 240.0, 0.9]

    for k in range(13):
        mono_t += 0.10
        t_sec = int(mono_t)
        t_nsec = int(round((mono_t - t_sec) * 1e9))
        obs = {
            "schema_version": "1.0",
            "stamp": {"sec": t_sec, "nanosec": t_nsec},
            "source_session_id": "sim-eval",
            "camera_ready": True,
            "candidates": [{
                "track_id": 1,
                "is_confirmed": True,
                "is_ambiguous": False,
                "confidence": 0.95,
                "torso_depth_m": scenario.init_dist_m,
                "depth_valid": True,
                "center_offset_x_norm": scenario.init_offset_norm,
                "position_valid": True,
                "near_edge": abs(scenario.init_offset_norm) > limits.near_edge_threshold,
                "keypoints": kp_hand_up,
            }],
        }
        lock_mgr.process_observation(obs, current_time_sec=mono_t)
        guard.update_observation(obs, now_mono=mono_t)

    assert lock_mgr.locked is True
    sess_id = lock_mgr.session_id
    ok_acc, r_acc = lock_mgr.on_destination_accepted(
        session_id=sess_id, mission_id="mis_eval", goal_attempt_id="att_eval", current_time_sec=mono_t
    )
    assert ok_acc, f"Failed to start mission: {r_acc}"

    # Track robot breadcrumb trail for passenger to follow realistically
    trail_pts = [(rx, ry)]
    trail_s = [0.0]
    person_s = 0.0
    robot_hint_idx = 0
    robot_odom_vx, robot_odom_vy, robot_odom_wz = 0.0, 0.0, 0.0
    prev_out_vx, prev_out_vy, prev_out_wz = 0.0, 0.0, 0.0

    # Metrics accumulators
    n_steps = int(round(scenario.max_time_sec / dt))
    total_steps = 0
    in_fov_steps = 0
    out_of_fov_events = 0
    prev_in_fov = True
    out_of_fov_time = 0.0
    recovery_times = []
    out_start_t = None
    gt_abs_offsets = []
    pred_abs_offsets = []
    stop_steps = 0
    stop_events = 0
    prev_stopped = False
    dist_traveled = 0.0
    vx_sum = 0.0
    yaw_dev_sum = 0.0
    vx_dev_sum = 0.0
    dv_sum = 0.0
    dw_sum = 0.0
    vel_limit_violations = 0
    fov_constraint_violations = 0
    collision_count = 0
    pred_invocations = 0
    compute_times_ms = []
    trace = []

    terminal_status = "TIMEOUT"
    completion_time = scenario.max_time_sec
    sim_t = 0.0

    for step_idx in range(n_steps):
        sim_t = (step_idx + 1) * dt
        mono_t += dt
        total_steps += 1

        # 1. Ground-truth relative geometry from rear camera (+0.20m) to passenger
        dx_w = px - rx
        dy_w = py - ry
        x_base_gt = dx_w * math.cos(ryaw) + dy_w * math.sin(ryaw)
        y_base_gt = -dx_w * math.sin(ryaw) + dy_w * math.cos(ryaw)
        z_opt_gt = cam_x_off - x_base_gt
        x_opt_gt = y_base_gt

        cx_w = rx + cam_x_off * math.cos(ryaw)
        cy_w = ry + cam_x_off * math.sin(ryaw)

        gt_in_range = (0.40 < z_opt_gt < 5.0)
        gt_offset = (x_opt_gt / z_opt_gt) / tan_half if z_opt_gt > 0.05 else (99.0 if x_opt_gt >= 0 else -99.0)
        gt_wall_occ = (
            scenario.enable_wall_occlusion
            and grid_map.is_wall_occluded(cx_w, cy_w, px, py)
        )
        gt_visible = gt_in_range and (abs(gt_offset) <= 1.0) and (not gt_wall_occ)

        if gt_visible:
            in_fov_steps += 1
            gt_abs_offsets.append(abs(gt_offset))
            if not prev_in_fov and out_start_t is not None:
                recovery_times.append(sim_t - out_start_t)
                out_start_t = None
        else:
            out_of_fov_time += dt
            gt_abs_offsets.append(min(2.0, abs(gt_offset)))
            if prev_in_fov:
                out_of_fov_events += 1
                out_start_t = sim_t
        prev_in_fov = gt_visible

        # 2. Construct observation (with optional sensor noise & frame drops)
        t_sec = int(mono_t)
        t_nsec = int(round((mono_t - t_sec) * 1e9))
        dropped = (scenario.frame_drop_prob > 0.0 and rng.random() < scenario.frame_drop_prob)
        cands = []
        if gt_visible and not dropped:
            d_meas = max(0.45, float(z_opt_gt + rng.normal(0.0, scenario.noise_depth_std)))
            e_meas = max(-0.99, min(0.99, float(gt_offset + rng.normal(0.0, scenario.noise_offset_std))))
            cands.append({
                "track_id": 1,
                "is_confirmed": True,
                "is_ambiguous": False,
                "confidence": 0.95,
                "torso_depth_m": d_meas,
                "depth_valid": True,
                "center_offset_x_norm": e_meas,
                "position_valid": True,
                "near_edge": abs(e_meas) > limits.near_edge_threshold,
                "keypoints": kp_hand_down,
            })
        obs = {
            "schema_version": "1.0",
            "stamp": {"sec": t_sec, "nanosec": t_nsec},
            "source_session_id": "sim-eval",
            "camera_ready": True,
            "candidates": cands,
        }
        snap = lock_mgr.process_observation(obs, current_time_sec=mono_t)
        sess_dict = lock_mgr.to_json_dict(snap)

        # Update Guard inputs: session, obs, odom, scan, cmd_vel
        guard.update_session_state(sess_dict, now_mono=mono_t)
        guard.update_observation(obs, now_mono=mono_t)
        odom_vx = robot_odom_vx + (float(rng.normal(0.0, scenario.noise_odom_v_std)) if scenario.noise_odom_v_std > 0 else 0.0)
        odom_vy = robot_odom_vy + (float(rng.normal(0.0, scenario.noise_odom_v_std)) if scenario.noise_odom_v_std > 0 else 0.0)
        odom_wz = robot_odom_wz + (float(rng.normal(0.0, scenario.noise_odom_w_std)) if scenario.noise_odom_w_std > 0 else 0.0)
        guard.update_odom(odom_vx, odom_vy, odom_wz, now_mono=mono_t)

        # Update LiDAR scan sectors at 10 Hz (every 2 control ticks, matching RPLiDAR A1 rate)
        if step_idx % 2 == 0:
            l_min, r_min = grid_map.scan_sector_mins(rx, ry, ryaw)
            guard.update_scan_sectors(l_min, r_min, now_mono=mono_t)

        # Check FSM abort
        if lock_mgr.state == TrackingState.ABORTING:
            terminal_status = f"ABORT_{lock_mgr.reason_code}"
            completion_time = sim_t
            break

        # 3. Nav2-like velocity command
        robot_s, robot_hint_idx = _project_robot_s(pts, cum_s, rx, ry, robot_hint_idx)
        rem_goal = math.hypot(scenario.goal_xy[0] - rx, scenario.goal_xy[1] - ry)
        if rem_goal <= 0.25:
            terminal_status = "SUCCEEDED"
            completion_time = sim_t
            break

        nav_vx, nav_vy, nav_wz = _nav2_like_controller(
            rx, ry, ryaw, pts, cum_s, robot_s, allow_lateral_y=limits.allow_lateral_y
        )
        guard.update_cmd_vel(nav_vx, nav_vy, nav_wz, now_mono=mono_t)

        # 4. Run VelocityGuard (timed)
        t_start = time.perf_counter()
        out_vx, out_vy, out_wz, g_reason = guard.process_velocity(now_mono=mono_t)
        t_ms = (time.perf_counter() - t_start) * 1000.0
        compute_times_ms.append(t_ms)

        # Safety invariant checks
        if (
            out_vx < -1e-6 or out_vx > limits.max_linear_x + 1e-6
            or abs(out_vy) > limits.max_linear_y + 1e-6
            or abs(out_wz) > limits.max_angular_z + 1e-6
        ):
            vel_limit_violations += 1
        if g_reason in ("ESCORT_PREDICTIVE_PASS", "ESCORT_PREDICTIVE_SLOW"):
            pred_invocations += 1
            pred_abs_offsets.append(guard.last_predicted_max_offset)
            in_outer = bool(guard.last_eval_debug.get("in_outer_band", False))
            lim_chk = RECOVERY_FOV_LIMIT if in_outer else limits.predictive_fov_limit
            if guard.last_predicted_max_offset > lim_chk + 1e-6:
                fov_constraint_violations += 1

        # Navigation & smoothness metrics
        w_n_clamped = max(-limits.max_angular_z, min(limits.max_angular_z, nav_wz))
        v_cap_eff = guard.last_eval_debug.get("v_x_allowed", min(limits.max_linear_x, max(0.0, nav_vx)))
        if g_reason in ("ESCORT_PREDICTIVE_PASS", "ESCORT_PREDICTIVE_SLOW", "ESCORT_PREDICTIVE_FOV_WAIT"):
            yaw_dev_sum += abs(out_wz - w_n_clamped)
            vx_dev_sum += abs(out_vx - v_cap_eff)
        else:
            yaw_dev_sum += abs(out_wz - w_n_clamped)
            vx_dev_sum += abs(out_vx - min(limits.max_linear_x, max(0.0, nav_vx)))
        dv_sum += abs(out_vx - prev_out_vx)
        dw_sum += abs(out_wz - prev_out_wz)
        prev_out_vx, prev_out_vy, prev_out_wz = out_vx, out_vy, out_wz

        is_stopped = (math.hypot(out_vx, out_vy) < 1e-3 and abs(out_wz) < 1e-3)
        if is_stopped:
            stop_steps += 1
            if not prev_stopped:
                stop_events += 1
        prev_stopped = is_stopped

        # 5. Simple collision monitor safeguard + robot kinematics integration (first-order lag)
        tau = 0.08
        alpha_dyn = dt / (tau + dt)
        robot_odom_vx += alpha_dyn * (out_vx - robot_odom_vx)
        robot_odom_vy += alpha_dyn * (out_vy - robot_odom_vy)
        robot_odom_wz += alpha_dyn * (out_wz - robot_odom_wz)

        nrx = rx + (robot_odom_vx * math.cos(ryaw) - robot_odom_vy * math.sin(ryaw)) * dt
        nry = ry + (robot_odom_vx * math.sin(ryaw) + robot_odom_vy * math.cos(ryaw)) * dt
        nryaw = _wrap_angle(ryaw + robot_odom_wz * dt)

        if grid_map.clearance_at(nrx, nry) < 0.22:
            collision_count += 1
            robot_odom_vx = 0.0
            robot_odom_vy = 0.0
        else:
            step_dist = math.hypot(nrx - rx, nry - ry)
            dist_traveled += step_dist
            rx, ry, ryaw = nrx, nry, nryaw
            seg_from_last = math.hypot(rx - trail_pts[-1][0], ry - trail_pts[-1][1])
            if seg_from_last >= 0.05:
                trail_pts.append((rx, ry))
                trail_s.append(trail_s[-1] + seg_from_last)
        vx_sum += robot_odom_vx

        # 6. Step simulated passenger along robot breadcrumb trail / scenario behavior
        p_stopped = (
            scenario.passenger_behavior == "sudden_stop"
            and scenario.stop_window_sec[0] <= sim_t <= scenario.stop_window_sec[1]
        )
        if not p_stopped:
            # Target point on robot breadcrumb trail keeping ~1.25m behind base_link (~1.45m behind camera)
            desired_s = max(0.0, trail_s[-1] - 1.25)
            if trail_s[-1] < 1.25:
                tgt_x = rx + (cam_x_off - 1.45) * math.cos(ryaw)
                tgt_y = ry + (cam_x_off - 1.45) * math.sin(ryaw)
                tgt_ang = ryaw
            else:
                tgt_x, tgt_y, tgt_ang = _sample_path_at_s(trail_pts, trail_s, desired_s)

            # Lateral offset perturbations for swerve / zigzag / move_while_turn
            lat_off = 0.0
            if scenario.passenger_behavior in ("lateral_swerve", "zigzag"):
                lat_off = scenario.swerve_amp_m * math.sin(2.0 * math.pi * scenario.swerve_freq_hz * sim_t)
            elif scenario.passenger_behavior == "move_while_turn":
                lat_off = 0.30 * math.sin(2.0 * math.pi * 0.18 * sim_t)

            tgt_x_eff = tgt_x - lat_off * math.sin(tgt_ang)
            tgt_y_eff = tgt_y + lat_off * math.cos(tgt_ang)
            if grid_map.clearance_at(tgt_x_eff, tgt_y_eff) >= 0.22:
                tgt_x, tgt_y = tgt_x_eff, tgt_y_eff

            pdx, pdy = tgt_x - px, tgt_y - py
            pdist = math.hypot(pdx, pdy)
            if pdist > 0.04:
                step_p = min(pdist, scenario.passenger_speed * dt)
                npx = px + (pdx / pdist) * step_p
                npy = py + (pdy / pdist) * step_p
                gx_p, gy_p = grid_map.world_to_grid(npx, npy)
                in_bounds = (0 <= gx_p < grid_map.width and 0 <= gy_p < grid_map.height)
                if in_bounds and not grid_map.occ_mask[gy_p, gx_p]:
                    px, py = npx, npy

        if record_trace:
            trace.append({
                "t": round(sim_t, 3),
                "rx": round(rx, 3), "ry": round(ry, 3), "ryaw": round(ryaw, 4),
                "px": round(px, 3), "py": round(py, 3),
                "gt_visible": gt_visible,
                "gt_dist": round(z_opt_gt, 3),
                "gt_offset": round(max(-2.0, min(2.0, gt_offset)), 4),
                "nav_vx": round(nav_vx, 4),
                "nav_wz": round(nav_wz, 4),
                "out_vx": round(out_vx, 4),
                "out_vy": round(out_vy, 4),
                "out_wz": round(out_wz, 4),
                "pred_max_off": round(guard.last_predicted_max_offset, 4),
                "reason": g_reason,
                "fsm_state": lock_mgr.state.value,
            })

    if not prev_in_fov and out_start_t is not None:
        recovery_times.append(completion_time - out_start_t)

    gt_arr = np.array(gt_abs_offsets) if gt_abs_offsets else np.array([0.0])
    ct_arr = np.array(compute_times_ms) if compute_times_ms else np.array([0.0])

    result = {
        "scenario_id": scenario.scenario_id,
        "split": scenario.split,
        "map_name": scenario.map_name,
        "seed": scenario.seed,
        "terminal_status": terminal_status,
        "succeeded": terminal_status == "SUCCEEDED",
        "completion_time_s": round(completion_time, 3),
        "path_len_m": round(path_len, 3),
        "dist_traveled_m": round(dist_traveled, 3),
        "in_fov_ratio": round(in_fov_steps / max(1, total_steps), 6),
        "out_of_fov_events": out_of_fov_events,
        "out_of_fov_time_s": round(out_of_fov_time, 3),
        "mean_abs_offset": round(float(np.mean(gt_arr)), 5),
        "max_abs_offset": round(float(np.max(gt_arr)), 5),
        "p95_abs_offset": round(float(np.percentile(gt_arr, 95)), 5),
        "mean_recovery_time_s": round(float(np.mean(recovery_times)), 4) if recovery_times else 0.0,
        "mean_vx_mps": round(vx_sum / max(1, total_steps), 5),
        "stop_events": stop_events,
        "stop_time_s": round(stop_steps * dt, 3),
        "mean_yaw_dev_rads": round(yaw_dev_sum / max(1, total_steps), 5),
        "mean_vx_dev_mps": round(vx_dev_sum / max(1, total_steps), 5),
        "mean_dv_step": round(dv_sum / max(1, total_steps), 5),
        "mean_dw_step": round(dw_sum / max(1, total_steps), 5),
        "pred_invocations": pred_invocations,
        "vel_limit_violations": vel_limit_violations,
        "fov_constraint_violations": fov_constraint_violations,
        "collision_count": collision_count,
        "compute_ms_mean": round(float(np.mean(ct_arr)), 4),
        "compute_ms_p95": round(float(np.percentile(ct_arr, 95)), 4),
        "compute_ms_max": round(float(np.max(ct_arr)), 4),
        "steps_over_50ms": int(np.sum(ct_arr > 50.0)),
    }
    if record_trace:
        result["trace"] = trace
    return result
