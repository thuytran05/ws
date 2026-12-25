#!/usr/bin/env python3
"""Fast 2D DEV_REAL screening of Section 5 corner-pacing grid:
  d_start   in {1.50, 1.65, 1.80}
  w_thresh  in {0.05, 0.10, 0.15}
  min_scale in {0.30, 0.50, 0.70}
(27 continuous bilinear configs + rx_b40_orig + cp_existing = 29 configs on DEV_REAL).
Clearly labeled 2D screening (NOT Gazebo)."""

from concurrent.futures import ProcessPoolExecutor
import csv
import json
import math
import os
import sys
import time
from typing import Dict, List

import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RX_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "reactive_fov_deadband_eval"))
REAL_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_real_profile_eval"))
COST_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_cost_eval"))
for _d in (THIS_DIR, RX_EVAL_DIR, REAL_EVAL_DIR, COST_EVAL_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

import run_2d_stage_screening as s2d  # noqa: E402
from reactive_corner_pacing_guard import ReactiveCornerPacingGuard, make_rx_b40_limits  # noqa: E402

RES_DIR = os.path.join(THIS_DIR, "results")
os.makedirs(RES_DIR, exist_ok=True)

_WMAPS = None
_WSC = None


def _init_w():
    global _WMAPS, _WSC
    _WMAPS = s2d.load_maps_portable()
    _WSC = {sc.scenario_id: sc for sc in s2d.build_dev_real_scenarios(s2d.load_places_portable())}


def _sim_one(args):
    cfg, sc_ids = args
    eps = []
    for sid in sc_ids:
        sc = _WSC[sid]
        gmap = _WMAPS[sc.map_name]
        lim = make_rx_b40_limits()
        guard = ReactiveCornerPacingGuard(
            limits=lim,
            pacing_mode=cfg["pacing_mode"],
            d_start=cfg["d_start"],
            d_ramp_span=cfg["d_ramp_span"],
            w_thresh=cfg["w_thresh"],
            w_ramp_span=cfg["w_ramp_span"],
            min_scale=cfg["min_scale"],
        )
        # Monkey-patch ReactiveVelocityGuard constructor inside s2d cleanly via direct simulation loop reuse
        # Actually run a lightweight copy calling our guard directly:
        eps.append(_run_ep_with_guard(sc, gmap, guard))
    return cfg["config_id"], eps


def _run_ep_with_guard(sc, grid_map, guard: ReactiveCornerPacingGuard) -> Dict:
    from collections import Counter
    from cost_eval_core import _path_cumlen, _project_robot_s, _sample_path_at_s, _wrap_angle
    import real_eval_core as rcore
    from person_tracking.passenger_lock_manager import PassengerLockManager, TrackingState

    lim = guard.limits
    rng = np.random.default_rng(sc.seed)
    pts = grid_map.plan_path(sc.start_xy, sc.goal_xy)
    cum_s = _path_cumlen(pts)
    rx, ry = pts[0]
    ryaw = sc.start_yaw if sc.start_yaw is not None else math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    cam_x = lim.camera_x_offset
    tan_h = math.tan(math.radians(lim.camera_hfov_deg / 2.0))
    px = rx + (cam_x - sc.init_dist_m) * math.cos(ryaw) - (sc.init_dist_m * sc.init_offset_norm * tan_h) * math.sin(ryaw)
    py = ry + (cam_x - sc.init_dist_m) * math.sin(ryaw) + (sc.init_dist_m * sc.init_offset_norm * tan_h) * math.cos(ryaw)
    if grid_map.clearance_at(px, py) < 0.18:
        px = rx + (cam_x - sc.init_dist_m) * math.cos(ryaw)
        py = ry + (cam_x - sc.init_dist_m) * math.sin(ryaw)

    lock_mgr = PassengerLockManager(gesture_hold_time_sec=1.0)
    dt, mono_t = 0.05, 100.0
    for _ in range(13):
        mono_t += 0.10
        obs = {
            "schema_version": "1.0", "stamp": {"sec": int(mono_t), "nanosec": int(round((mono_t - int(mono_t)) * 1e9))},
            "source_session_id": "cp-2d", "camera_ready": True,
            "candidates": [{
                "track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.95,
                "torso_depth_m": sc.init_dist_m, "depth_valid": True,
                "center_offset_x_norm": max(-0.95, min(0.95, sc.init_offset_norm)),
                "position_valid": True, "near_edge": abs(sc.init_offset_norm) > 0.70, "keypoints": rcore._KP_HAND_UP,
            }],
        }
        lock_mgr.process_observation(obs, current_time_sec=mono_t)
        guard.update_observation(obs, now_mono=mono_t)
    ok_a, _ = lock_mgr.on_destination_accepted(lock_mgr.session_id, "m", "a", current_time_sec=mono_t)
    assert ok_a

    trail_pts, trail_s, hint = [(rx, ry)], [0.0], 0
    ovx = ovy = owz = pv = pw = 0.0
    n_steps = int(round(sc.max_time_sec / dt))
    vis_offs, dvx, dwz = [], [], []
    wall_t = geom_t = stop_t = can_t = cp_t = yd_sum = 0.0
    col = viol = steps = 0
    term, comp_t = "TIMEOUT", sc.max_time_sec

    for k in range(n_steps):
        sim_t = (k + 1) * dt
        mono_t += dt
        steps += 1
        dx, dy = px - rx, py - ry
        xb = dx * math.cos(ryaw) + dy * math.sin(ryaw)
        yb = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
        z = cam_x - xb
        gt_off = (yb / z) / tan_h if z > 0.05 else (99.0 if yb >= 0 else -99.0)
        is_geom = (z <= 0.0) or (abs(gt_off) > 1.0)
        is_dep = (z <= 0.40) or (z >= 5.0)
        is_wall = bool(sc.enable_wall_occlusion and grid_map.is_wall_occluded(rx + cam_x * math.cos(ryaw), ry + cam_x * math.sin(ryaw), px, py))
        is_drop = bool(sc.frame_drop_prob > 0 and rng.random() < sc.frame_drop_prob)
        is_inv = bool((not is_drop) and sc.invalid_obs_prob > 0 and rng.random() < sc.invalid_obs_prob)
        gv = (not is_geom) and (not is_dep) and (not is_wall)
        if is_geom:
            geom_t += dt
        if is_wall:
            wall_t += dt
        if gv:
            vis_offs.append(abs(gt_off))
        cands = []
        if gv and not is_drop:
            if is_inv:
                cands.append({"track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.9, "torso_depth_m": None, "depth_valid": False, "center_offset_x_norm": max(-0.99, min(0.99, float(gt_off))), "position_valid": True, "near_edge": abs(gt_off) > 0.70, "keypoints": rcore._KP_HAND_DOWN})
            else:
                dm = max(0.45, float(z + rng.normal(0.0, sc.noise_depth_std)))
                em = max(-0.99, min(0.99, float(gt_off + rng.normal(0.0, sc.noise_offset_std))))
                cands.append({"track_id": 1, "is_confirmed": True, "is_ambiguous": False, "confidence": 0.95, "torso_depth_m": dm, "depth_valid": True, "center_offset_x_norm": em, "position_valid": True, "near_edge": abs(em) > 0.70, "keypoints": rcore._KP_HAND_DOWN})
        obs = {"schema_version": "1.0", "stamp": {"sec": int(mono_t), "nanosec": int(round((mono_t - int(mono_t)) * 1e9))}, "source_session_id": "cp-2d", "camera_ready": True, "candidates": cands}
        snap = lock_mgr.process_observation(obs, current_time_sec=mono_t)
        guard.update_session_state(lock_mgr.to_json_dict(snap), now_mono=mono_t)
        guard.update_observation(obs, now_mono=mono_t)
        guard.update_odom(ovx, ovy, owz, now_mono=mono_t)
        if k % 2 == 0:
            guard.update_scan_sectors(*grid_map.scan_sector_mins(rx, ry, ryaw), now_mono=mono_t)
        if lock_mgr.state == TrackingState.ABORTING:
            term, comp_t = f"ABORT_{lock_mgr.reason_code}", sim_t
            break
        rs, hint = _project_robot_s(pts, cum_s, rx, ry, hint)
        if math.hypot(sc.goal_xy[0] - rx, sc.goal_xy[1] - ry) <= 0.25:
            term, comp_t = "SUCCEEDED", sim_t
            break
        nvx, nvy, nwz = rcore._nav2_controller_with_inflation(rx, ry, ryaw, pts, cum_s, rs, grid_map, allow_lateral_y=True)
        guard.update_cmd_vel(nvx, nvy, nwz, now_mono=mono_t)
        vx, vy, wz, _ = guard.process_velocity(now_mono=mono_t)
        if vx < -1e-6 or vx > 0.3001 or abs(vy) > 0.2001 or abs(wz) > 0.2001:
            viol += 1
        rdbg = guard.last_reactive_debug
        if rdbg.get("cp_active"):
            cp_t += dt
        if rdbg.get("nav_cancelled"):
            can_t += dt
        yd_sum += abs(wz - max(-0.20, min(0.20, nwz)))
        if k > 0:
            dvx.append(abs(vx - pv))
            dwz.append(abs(wz - pw))
        pv, pw = vx, wz
        if math.hypot(vx, vy) < 1e-3 and abs(wz) < 1e-3:
            stop_t += dt
        a = dt / (0.08 + dt)
        ovx += a * (vx - ovx); ovy += a * (vy - ovy); owz += a * (wz - owz)
        nrx = rx + (ovx * math.cos(ryaw) - ovy * math.sin(ryaw)) * dt
        nry = ry + (ovx * math.sin(ryaw) + ovy * math.cos(ryaw)) * dt
        nryaw = _wrap_angle(ryaw + owz * dt)
        if grid_map.clearance_at(nrx, nry) < 0.22:
            col += 1; ovx = ovy = 0.0; ryaw = nryaw
        else:
            rx, ry, ryaw = nrx, nry, nryaw
            if math.hypot(rx - trail_pts[-1][0], ry - trail_pts[-1][1]) >= 0.05:
                trail_pts.append((rx, ry)); trail_s.append(trail_s[-1] + math.hypot(rx - trail_pts[-2][0], ry - trail_pts[-2][1]))
        p_st = (sc.stop_window_sec[1] > sc.stop_window_sec[0] and sc.stop_window_sec[0] <= sim_t <= sc.stop_window_sec[1])
        if not p_st:
            ds = max(0.0, trail_s[-1] - 1.25)
            tx, ty, tang = (rx + (cam_x - 1.45) * math.cos(ryaw), ry + (cam_x - 1.45) * math.sin(ryaw), ryaw) if trail_s[-1] < 1.25 else _sample_path_at_s(trail_pts, trail_s, ds)
            lo = sc.lat_bias_m + (sc.swerve_amp_m * math.sin(2 * math.pi * sc.swerve_freq_hz * sim_t) if sc.passenger_behavior in ("lateral_swerve", "combo_swerve_var") else 0.0)
            txe, tye = tx - lo * math.sin(tang), ty + lo * math.cos(tang)
            if grid_map.clearance_at(txe, tye) >= 0.22:
                tx, ty = txe, tye
            ps = sc.passenger_speed
            if sc.passenger_behavior in ("var_speed", "combo_swerve_var"):
                ps = 0.5 * (sc.passenger_speed_min + sc.passenger_speed_max) + 0.5 * (sc.passenger_speed_max - sc.passenger_speed_min) * math.sin(2 * math.pi * sc.speed_mod_freq_hz * sim_t)
            pd = math.hypot(tx - px, ty - py)
            if pd > 0.04:
                stp = min(pd, ps * dt)
                npx, npy = px + (tx - px) / pd * stp, py + (ty - py) / pd * stp
                gx, gy = grid_map.world_to_grid(npx, npy)
                if 0 <= gx < grid_map.width and 0 <= gy < grid_map.height and not grid_map.occ_mask[gy, gx]:
                    px, py = npx, npy

    dur = max(dt, steps * dt)
    va = np.array(vis_offs) if vis_offs else np.array([0.0])
    return {
        "scenario_id": sc.scenario_id, "succeeded": term == "SUCCEEDED", "completion_time_s": comp_t,
        "col": col, "viol": viol, "geom_s": geom_t, "wall_s": wall_t, "stop_s": stop_t,
        "can_s": can_t, "cp_s": cp_t, "yd": yd_sum / max(1, steps),
        "tvv": float(np.sum(dvx)) / dur if dvx else 0.0, "tvw": float(np.sum(dwz)) / dur if dwz else 0.0,
        "p95": float(np.percentile(va, 95)), "max_e": float(np.max(va)),
    }


def main():
    t0 = time.perf_counter()
    dev = s2d.build_dev_real_scenarios(s2d.load_places_portable())
    sc_ids = [sc.scenario_id for sc in dev]
    cfgs: List[Dict] = [
        {"config_id": "RX_B40_ORIG", "pacing_mode": "none", "d_start": 1.65, "d_ramp_span": 0.60, "w_thresh": 0.10, "w_ramp_span": 0.10, "min_scale": 0.25},
        {"config_id": "CP_EXISTING", "pacing_mode": "existing", "d_start": 1.65, "d_ramp_span": 0.60, "w_thresh": 0.10, "w_ramp_span": 0.10, "min_scale": 0.25},
    ]
    for d_s, d_sp in ((1.50, 0.50), (1.65, 0.45), (1.80, 0.40)):
        for w_t in (0.05, 0.10, 0.15):
            for m_s in (0.30, 0.50, 0.70):
                cfgs.append({
                    "config_id": f"CP_C_d{int(round(d_s*100))}_w{int(round(w_t*100)):02d}_m{int(round(m_s*100))}",
                    "pacing_mode": "continuous", "d_start": d_s, "d_ramp_span": d_sp,
                    "w_thresh": w_t, "w_ramp_span": 0.10, "min_scale": m_s,
                })
    rows = []
    with ProcessPoolExecutor(max_workers=8, initializer=_init_w) as ex:
        for cfg, (cid, eps) in zip(cfgs, ex.map(_sim_one, [(c, sc_ids) for c in cfgs])):
            succ = [e for e in eps if e["succeeded"]]
            rows.append({
                "config_id": cid, "pacing_mode": cfg["pacing_mode"],
                "d_start": cfg["d_start"], "w_thresh": cfg["w_thresh"], "min_scale": cfg["min_scale"],
                "n_succ": len(succ), "n_tot": len(eps),
                "col": sum(e["col"] for e in eps), "viol": sum(e["viol"] for e in eps),
                "sum_geom_s": round(sum(e["geom_s"] for e in eps), 3),
                "sum_wall_s": round(sum(e["wall_s"] for e in eps), 3),
                "mean_stop_s": round(float(np.mean([e["stop_s"] for e in eps])), 3),
                "mean_time_succ_s": round(float(np.mean([e["completion_time_s"] for e in succ])), 2),
                "mean_cp_s": round(float(np.mean([e["cp_s"] for e in eps])), 2),
                "mean_tv_vx": round(float(np.mean([e["tvv"] for e in eps])), 4),
                "mean_tv_wz": round(float(np.mean([e["tvw"] for e in eps])), 4),
                "mean_can_s": round(float(np.mean([e["can_s"] for e in eps])), 3),
                "mean_yd": round(float(np.mean([e["yd"] for e in eps])), 4),
                "mean_p95": round(float(np.mean([e["p95"] for e in eps])), 4),
                "max_e": round(max(e["max_e"] for e in eps), 4),
            })
    out_csv = os.path.join(RES_DIR, "screening_2d_corner_pacing_dev_real.csv")
    with open(out_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"2D corner-pacing screening ({len(rows)} configs on DEV_REAL) done in {time.perf_counter()-t0:.1f}s:")
    for r in rows[:12]:
        print(f"  {r['config_id']:20s} | {r['n_succ']}/{r['n_tot']} | g={r['sum_geom_s']:.2f} w={r['sum_wall_s']:.2f} | t_s={r['mean_time_succ_s']:.2f}s cp={r['mean_cp_s']:4.1f}s | TVv={r['mean_tv_vx']:.4f} TVw={r['mean_tv_wz']:.4f} | p95={r['mean_p95']:.3f} mx={r['max_e']:.3f}")


if __name__ == "__main__":
    main()
