#!/usr/bin/env python3
"""Aggregate all 46 real-Gazebo trials on full 22_10_c7 World, extract Section-9
comparative events, and generate 8 publication-quality PDF vector + PNG figures."""

import csv
import json
import math
import os
import sys
from typing import Dict, List

import numpy as np
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from map_to_gazebo_world import (  # noqa: E402
    classify_occupancy,
    decompose_mask_to_rects,
    parse_map_yaml,
    rects_to_world_boxes,
)
from scenarios_22c7 import COMBOS, ROUTES  # noqa: E402

RES_DIR = os.path.join(THIS_DIR, "results")
TRIALS_DIR = os.path.join(RES_DIR, "trials")
FIG_DIR = os.path.join(THIS_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
MAP_YAML = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.yaml")
MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")
PLACES_JSON = os.path.join(SRC_DIR, "airport_robot_voice", "config", "places.json")

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.2,
    "axes.titlesize": 10.2,
    "axes.labelsize": 9.2,
    "legend.fontsize": 7.8,
    "xtick.labelsize": 8.2,
    "ytick.labelsize": 8.2,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "axes.grid": True,
    "grid.alpha": 0.25,
})


def save_fig(fig, name: str):
    fig.savefig(os.path.join(FIG_DIR, f"{name}.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, f"{name}.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def load_trial(combo_id: str, mode: str, seed: int = 421) -> Dict:
    p = os.path.join(TRIALS_DIR, f"{combo_id}__{mode}__s{seed}.json")
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def write_csv(path: str, rows: List[Dict]):
    if not rows:
        return
    keys = [k for k in rows[0].keys() if not isinstance(rows[0][k], (dict, list))]
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in keys})


def aggregate_all():
    main_rows = []
    for c in COMBOS:
        for mode in ("pred_off", "pred_legacy", "pred_new"):
            d = load_trial(c.combo_id, mode, 421)
            main_rows.append(d["metrics"])
    write_csv(os.path.join(RES_DIR, "summary_36_main_trials.csv"), main_rows)

    # Mode-level summaries (all 12 combos + common-succeeded subset)
    common_succ_combos = [
        c.combo_id for c in COMBOS
        if all(load_trial(c.combo_id, m, 421)["metrics"]["succeeded"] for m in ("pred_off", "pred_legacy", "pred_new"))
    ]

    by_mode = {}
    for mode in ("pred_off", "pred_legacy", "pred_new"):
        ms = [r for r in main_rows if r["mode"] == mode]
        ms_succ = [r for r in ms if r["succeeded"]]
        ms_comm = [r for r in ms if r["combo_id"] in common_succ_combos]

        def _agg(sub):
            if not sub:
                return {}
            return {
                "n": len(sub),
                "completion_rate": round(sum(1 for r in sub if r["succeeded"]) / len(sub), 4),
                "mean_time_s": round(float(np.mean([r["completion_time_sim_s"] for r in sub])), 2),
                "mean_dist_m": round(float(np.mean([r["robot_dist_m"] for r in sub])), 2),
                "mean_stop_all_s": round(float(np.mean([r["stop_all_time_s"] for r in sub])), 3),
                "total_stop_fov_s": round(float(np.sum([r["stop_fov_time_s"] for r in sub])), 3),
                "total_stop_dist_s": round(float(np.sum([r["stop_dist_time_s"] for r in sub])), 3),
                "total_geom_loss_s": round(float(np.sum([r["loss_geom_fov_time_s"] for r in sub])), 3),
                "total_wall_occ_s": round(float(np.sum([r["loss_wall_occ_time_s"] for r in sub])), 3),
                "mean_p95_offset": round(float(np.mean([r["p95_abs_offset_visible"] for r in sub])), 4),
                "max_offset": round(float(np.max([r["max_abs_offset_visible"] for r in sub])), 4),
                "mean_yaw_dev": round(float(np.mean([r["mean_yaw_dev_rads"] for r in sub])), 5),
                "mean_vx_dev": round(float(np.mean([r["mean_vx_dev_mps"] for r in sub])), 5),
                "mean_tv_vx_per_s": round(float(np.mean([r["tv_vx_per_s"] for r in sub])), 4),
                "mean_tv_wz_per_s": round(float(np.mean([r["tv_wz_per_s"] for r in sub])), 4),
                "mean_switches_per_min": round(float(np.mean([r["cand_switches_per_min"] for r in sub])), 2),
                "compute_ms_mean": round(float(np.mean([r["compute_ms_mean"] for r in sub])), 4),
                "compute_ms_p95_max": round(float(np.max([r["compute_ms_p95"] for r in sub])), 4),
                "compute_ms_max": round(float(np.max([r["compute_ms_max"] for r in sub])), 4),
                "total_over_50ms": int(sum(r["steps_over_50ms"] for r in sub)),
                "total_vel_violations": int(sum(r["vel_limit_violations"] for r in sub)),
                "total_collision_ticks": int(sum(r["collision_ticks"] for r in sub)),
            }

        by_mode[mode] = {
            "all_12_combos": _agg(ms),
            "succeeded_only": _agg(ms_succ),
            "common_succeeded_9_combos": _agg(ms_comm),
            "failed_combos": [r["combo_id"] + ":" + r["status"] for r in ms if not r["succeeded"]],
        }

    # Section 9 current-state ablation table
    abl_combos = ["C03_R2_left_pre_offset", "C06_R3_right_pre_offset", "C10_R5_multi_alcove_slower", "C11_R6_narrow_pre_offset"]
    abl_rows = []
    for cid in abl_combos:
        for mode in ("pred_off", "pred_current_only", "pred_legacy", "pred_new"):
            abl_rows.append(load_trial(cid, mode, 421)["metrics"])
    write_csv(os.path.join(RES_DIR, "section9_current_only_ablation.csv"), abl_rows)

    # C12 3-seed summary
    c12_3seed = {}
    for mode in ("pred_off", "pred_legacy", "pred_new"):
        ms = [load_trial("C12_R6_narrow_noisy_drop", mode, s)["metrics"] for s in (421, 422, 423)]
        c12_3seed[mode] = {
            "seeds": [421, 422, 423],
            "succeeded": sum(1 for r in ms if r["succeeded"]),
            "time_mean_s": round(float(np.mean([r["completion_time_sim_s"] for r in ms])), 2),
            "stop_all_mean_s": round(float(np.mean([r["stop_all_time_s"] for r in ms])), 3),
            "drop_inv_mean_s": round(float(np.mean([r["loss_drop_or_invalid_time_s"] for r in ms])), 3),
            "p95_mean": round(float(np.mean([r["p95_abs_offset_visible"] for r in ms])), 4),
            "max_mean": round(float(np.mean([r["max_abs_offset_visible"] for r in ms])), 4),
            "yaw_dev_mean": round(float(np.mean([r["mean_yaw_dev_rads"] for r in ms])), 5),
            "tv_wz_mean": round(float(np.mean([r["tv_wz_per_s"] for r in ms])), 4),
            "switches_per_min_mean": round(float(np.mean([r["cand_switches_per_min"] for r in ms])), 2),
        }

    # Extract Section 9 concrete event snapshots
    key_events = {}
    # Event 1: C03 corner (t=42..47s) comparing pred_current_only (geom FOV abort) vs pred_new (0.8s lookahead)
    # and goal yaw deadlock (t=70..75s) for pred_off
    tr_c03_cur = load_trial("C03_R2_left_pre_offset", "pred_current_only", 421)["trace"]
    tr_c03_new = load_trial("C03_R2_left_pre_offset", "pred_new", 421)["trace"]
    tr_c03_off = load_trial("C03_R2_left_pre_offset", "pred_off", 421)["trace"]
    cur_first_loss = next((x for x in tr_c03_cur if x["loss_geom"]), tr_c03_cur[-1])
    new_peak_off = max(tr_c03_new, key=lambda x: abs(x["offset"]) if x["geom_visible"] else 0.0)
    off_deadlock = next((x for x in tr_c03_off if x["t"] >= 72.0), tr_c03_off[-1])
    key_events["C03_left_pre_offset"] = {
        "pred_current_only_first_geom_fov_loss": cur_first_loss,
        "pred_new_peak_visible_offset": new_peak_off,
        "pred_off_goal_yaw_deadlock_sample": off_deadlock,
    }

    # Event 2: C11 narrow left turn (pred_off deadlock vs pred_new)
    tr_c11_off = load_trial("C11_R6_narrow_pre_offset", "pred_off", 421)["trace"]
    tr_c11_new = load_trial("C11_R6_narrow_pre_offset", "pred_new", 421)["trace"]
    key_events["C11_narrow_pre_offset"] = {
        "pred_off_goal_yaw_deadlock_sample": next((x for x in tr_c11_off if x["t"] >= 55.0), tr_c11_off[-1]),
        "pred_new_near_goal_sample": next((x for x in tr_c11_new if x["t"] >= 40.0), tr_c11_new[-1]),
    }

    # Event 3: C10 alcove turn (pred_new wall occlusion vs pred_off survival)
    tr_c10_new = load_trial("C10_R5_multi_alcove_slower", "pred_new", 421)["trace"]
    tr_c10_off = load_trial("C10_R5_multi_alcove_slower", "pred_off", 421)["trace"]
    key_events["C10_alcove_wall_occlusion"] = {
        "pred_new_first_wall_occ": next((x for x in tr_c10_new if x["loss_wall"]), tr_c10_new[-1]),
        "pred_off_same_time_sample": next((x for x in tr_c10_off if x["t"] >= 32.5), tr_c10_off[-1]),
    }

    summary = {
        "common_succeeded_combos": common_succ_combos,
        "by_mode": by_mode,
        "c12_3seed": c12_3seed,
        "key_events": key_events,
    }
    with open(os.path.join(RES_DIR, "summary_by_mode.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    print("=== MODE SUMMARY (ALL 12 COMBOS, SEED 421) ===")
    for mode, v in by_mode.items():
        a = v["all_12_combos"]
        print(f"  {mode:12s}: comp={100*a['completion_rate']:5.1f}% ({v['failed_combos']}), "
              f"stop_all={a['mean_stop_all_s']:.2f}s, geom={a['total_geom_loss_s']:.2f}s, wall={a['total_wall_occ_s']:.2f}s, "
              f"p95={a['mean_p95_offset']:.3f}, max={a['max_offset']:.3f}, ydev={a['mean_yaw_dev']:.4f}, "
              f"tvw={a['mean_tv_wz_per_s']:.3f}, sw/m={a['mean_switches_per_min']:.1f}, ct_max={a['compute_ms_max']:.2f}ms")
    return main_rows, abl_rows, summary


def regenerate_polished_world_figs():
    """Regenerate fig01 (staggered clean labels) and fig02 (2-panel vivid 3D overview + intersection zoom)."""
    meta = parse_map_yaml(MAP_YAML)
    arr = np.array(Image.open(MAP_PGM))
    H, W = arr.shape
    res = meta["resolution"]
    ox, oy = meta["origin"][0], meta["origin"][1]
    occ, free, unk = classify_occupancy(arr, meta)
    from scipy.ndimage import binary_dilation
    unk_b = unk & binary_dilation(free, structure=np.ones((3, 3), dtype=bool))
    occ_boxes = rects_to_world_boxes(decompose_mask_to_rects(occ), H, res, ox, oy, 2.20)
    unk_boxes = rects_to_world_boxes(decompose_mask_to_rects(unk_b), H, res, ox, oy, 0.14)
    with open(PLACES_JSON) as f:
        places = json.load(f)["places"]

    extent = [ox, ox + W * res, oy, oy + H * res]
    label_offsets = {
        "baggage": (0, -14), "food_court": (0, 12), "toilet_2": (0, -14), "info_desk": (0, -14),
        "toilet_1": (0, -14), "gate_b1": (0, 12), "gate_b2": (-6, -15), "gate_b3": (0, -15),
        "security": (6, 12), "checkin": (0, -14),
    }

    # --- Fig 01: Full occupancy grid vs Gazebo SDF overlay ---
    fig, axes = plt.subplots(2, 1, figsize=(13.5, 9.0), gridspec_kw={"height_ratios": [1.0, 1.05]})
    ax0 = axes[0]
    ax0.imshow(arr, cmap="gray", origin="upper", extent=extent, interpolation="nearest")
    for pid, p in places.items():
        ax0.scatter([p["x"]], [p["y"]], s=44, c="#d62728", edgecolors="white", lw=0.8, zorder=5)
        ox_t, oy_t = label_offsets.get(pid, (0, 11))
        ax0.annotate(pid, (p["x"], p["y"]), xytext=(ox_t, oy_t), textcoords="offset points",
                     ha="center", fontsize=7.5, fontweight="bold", color="#990000",
                     bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="#d62728", alpha=0.90, lw=0.6))
    ax0.set_xlim(extent[0], extent[1]); ax0.set_ylim(extent[2], extent[3]); ax0.set_aspect("equal")
    ax0.set_xlabel("X trong hệ map (m)"); ax0.set_ylabel("Y trong hệ map (m)")
    ax0.set_title("(a) Bản đồ Occupancy Grid gốc 22_10_c7 đầy đủ (97.90 m × 74.75 m, res = 0.05 m) và 10 địa điểm")

    ax1 = axes[1]
    ax1.set_facecolor("#ecece8")
    ax1.imshow(arr, cmap="gray", origin="upper", extent=extent, alpha=0.35, interpolation="nearest")
    for b in unk_boxes:
        ax1.add_patch(Rectangle((b["cx"] - b["sx"] / 2, b["cy"] - b["sy"] / 2), b["sx"], b["sy"], facecolor="#d9a84e", edgecolor="none", alpha=0.82, zorder=2))
    for b in occ_boxes:
        ax1.add_patch(Rectangle((b["cx"] - b["sx"] / 2, b["cy"] - b["sy"] / 2), b["sx"], b["sy"], facecolor="#1f4e79", edgecolor="none", alpha=0.96, zorder=3))
    ax1.add_patch(Rectangle((-10, -10), 0.1, 0.1, facecolor="#1f4e79", label=f"Tường occupied SDF/STL (cao 2.20 m, {len(occ_boxes):,} khối, 0 pixel sai lệch)"))
    ax1.add_patch(Rectangle((-10, -10), 0.1, 0.1, facecolor="#d9a84e", label=f"Gờ chặn biên unknown SDF/STL (cao 0.14 m, {len(unk_boxes):,} khối, dưới LiDAR 0.275 m)"))
    for pid, p in places.items():
        ax1.scatter([p["x"]], [p["y"]], s=48, c="#d62728", edgecolors="white", lw=0.8, zorder=6)
        ox_t, oy_t = label_offsets.get(pid, (0, 11))
        ax1.annotate(pid, (p["x"], p["y"]), xytext=(ox_t, oy_t), textcoords="offset points",
                     ha="center", fontsize=7.6, fontweight="bold", color="#7f0000",
                     bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="#d62728", alpha=0.92, lw=0.6))
    ax1.set_xlim(0.0, extent[1]); ax1.set_ylim(21.0, 58.5); ax1.set_aspect("equal")
    ax1.set_xlabel("X trong hệ map / Gazebo World (m)"); ax1.set_ylabel("Y trong hệ map / Gazebo World (m)")
    ax1.set_title("(b) Đối chiếu Gazebo World 22_10_c7 nhìn từ trên xuống (RTF = 1.00, LiDAR khớp 100% trong 10 cm)")
    ax1.legend(loc="lower left", fontsize=8.3, framealpha=0.95)
    fig.tight_layout()
    save_fig(fig, "fig01_map_vs_gazebo_world")

    # --- Fig 02: 2-panel 3D Perspective Render (Full World + Multi-Corridor Intersection Zoom) ---
    def _faces(b):
        x0, x1 = b["cx"] - b["sx"] / 2, b["cx"] + b["sx"] / 2
        y0, y1 = b["cy"] - b["sy"] / 2, b["cy"] + b["sy"] / 2
        z0, z1 = 0.0, b["sz"]
        return [
            [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],
            [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)],
            [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)],
            [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],
            [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],
        ]

    fig = plt.figure(figsize=(13.6, 5.6))
    ax_a = fig.add_subplot(121, projection="3d")
    ax_a.xaxis.set_pane_color((0.97, 0.97, 0.96, 1.0))
    ax_a.yaxis.set_pane_color((0.97, 0.97, 0.96, 1.0))
    ax_a.zaxis.set_pane_color((0.92, 0.92, 0.88, 1.0))
    all_f = []
    for b in occ_boxes:
        all_f.extend(_faces(b))
    ax_a.add_collection3d(Poly3DCollection(all_f, facecolors="#3b6ea5", edgecolors="#1c3b5e", lw=0.08, zsort="average"))
    unk_f = [[(b["cx"] - b["sx"]/2, b["cy"] - b["sy"]/2, b["sz"]), (b["cx"] + b["sx"]/2, b["cy"] - b["sy"]/2, b["sz"]),
              (b["cx"] + b["sx"]/2, b["cy"] + b["sy"]/2, b["sz"]), (b["cx"] - b["sx"]/2, b["cy"] + b["sy"]/2, b["sz"])] for b in unk_boxes]
    ax_a.add_collection3d(Poly3DCollection(unk_f, facecolors="#d9a84e", edgecolors="none", zsort="min"))
    ax_a.set_xlim(0, 94); ax_a.set_ylim(22, 58); ax_a.set_zlim(0, 5.0)
    ax_a.set_box_aspect((94, 36, 12))
    ax_a.view_init(elev=40, azim=-72)
    ax_a.set_xlabel("X (m)"); ax_a.set_ylabel("Y (m)"); ax_a.set_zlabel("Z (m)")
    ax_a.set_title("(a) Phối cảnh 3D toàn bộ bản đồ 22_10_c7 (97.9 m × 74.8 m)")

    # Panel B: Zoomed 3D view of gate_b1 / gate_b2 / checkin / gate_b3 / security (X=[62,92], Y=[27,57])
    ax_b = fig.add_subplot(122, projection="3d")
    ax_b.xaxis.set_pane_color((0.97, 0.97, 0.96, 1.0))
    ax_b.yaxis.set_pane_color((0.97, 0.97, 0.96, 1.0))
    ax_b.zaxis.set_pane_color((0.92, 0.92, 0.88, 1.0))
    zoom_f = []
    for b in occ_boxes:
        if 62 <= b["cx"] <= 92 and 27 <= b["cy"] <= 57:
            zoom_f.extend(_faces(b))
    ax_b.add_collection3d(Poly3DCollection(zoom_f, facecolors="#3b6ea5", edgecolors="#1c3b5e", lw=0.14, zsort="average"))
    zoom_u = [[(b["cx"] - b["sx"]/2, b["cy"] - b["sy"]/2, b["sz"]), (b["cx"] + b["sx"]/2, b["cy"] - b["sy"]/2, b["sz"]),
               (b["cx"] + b["sx"]/2, b["cy"] + b["sy"]/2, b["sz"]), (b["cx"] - b["sx"]/2, b["cy"] + b["sy"]/2, b["sz"])]
              for b in unk_boxes if 62 <= b["cx"] <= 92 and 27 <= b["cy"] <= 57]
    ax_b.add_collection3d(Poly3DCollection(zoom_u, facecolors="#d9a84e", edgecolors="none", zsort="min"))
    for pid in ("gate_b1", "gate_b2", "gate_b3", "security", "checkin"):
        p = places[pid]
        ax_b.scatter([p["x"]], [p["y"]], [2.8], color="#d62728", s=42, depthshade=False)
        ax_b.text(p["x"], p["y"], 3.3, pid, fontsize=7.8, fontweight="bold", color="#990000", ha="center")
    ax_b.set_xlim(62, 92); ax_b.set_ylim(27, 57); ax_b.set_zlim(0, 5.0)
    ax_b.set_box_aspect((30, 30, 8))
    ax_b.view_init(elev=38, azim=-62)
    ax_b.set_xlabel("X (m)"); ax_b.set_ylabel("Y (m)"); ax_b.set_zlabel("Z (m)")
    ax_b.set_title("(b) Phóng to 3D khu vực ngã rẽ gate_b1 – gate_b2 – checkin – security")

    fig.tight_layout()
    save_fig(fig, "fig02_gazebo_world_3d_perspective")


def plot_fig03_selected_routes():
    arr = np.array(Image.open(MAP_PGM))
    H, W = arr.shape
    extent = [0.0, W * 0.05, 0.0, H * 0.05]
    with open(PLACES_JSON) as f:
        places = json.load(f)["places"]
    with open(os.path.join(RES_DIR, "nav2_all_90_routes.json")) as f:
        nav2_routes = {r["route_id"]: r for r in json.load(f)}
    with open(os.path.join(RES_DIR, "stage1_smoke_test.json")) as f:
        smoke = json.load(f)

    fig, ax = plt.subplots(figsize=(13.5, 5.6))
    ax.imshow(arr, cmap="gray", origin="upper", extent=extent, interpolation="nearest")

    route_styles = [
        ("R1_straight", "gate_b2_to_gate_b3", "R1 Thẳng: gate_b2→gate_b3 (9.5m)", "#1f77b4", "-", 2.3),
        ("R2_left_turn", "checkin_to_gate_b2", "R2 Ngoặt trái: checkin→gate_b2 (17.0m, L+75°)", "#2ca02c", "-", 2.3),
        ("R3_right_turn", "gate_b2_to_checkin", "R3 Ngoặt phải: gate_b2→checkin (16.9m, R-75°)", "#ff7f0e", "--", 2.1),
        ("R4_s_turn_lr", "checkin_to_gate_b1", "R4 Chữ S (LR): checkin→gate_b1 (25.1m)", "#9467bd", "-.", 2.2),
        ("R5_multi_turn_alcove", None, "R5 2 cua ~90° (waypoint khảo sát): hốc B1→checkin", "#d62728", "-", 2.4),
        ("R6_narrow_turn", "baggage_to_food_court", "R6 Hành lang hẹp: baggage→food_court (11.9m, L+52°)", "#17becf", "-", 2.4),
    ]
    for rid, nav2_key, lbl, col, ls, lw in route_styles:
        if nav2_key and nav2_key in nav2_routes:
            pts = nav2_routes[nav2_key]["path_xy_sampled"]
        else:
            # Use recorded path from C10 trial
            d = load_trial("C10_R5_multi_alcove_slower", "pred_off", 421)
            pts = d["ref_path_sampled"]
        xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
        ax.plot(xs, ys, color=col, ls=ls, lw=lw, label=lbl, zorder=4)

    # Also overlay Stage 1 live MPPI smoke trajectory
    st = smoke["smoke_traj"]
    ax.plot([p[1] for p in st], [p[2] for p in st], color="black", ls=":", lw=1.6, label="Quỹ đạo MPPI Omni smoke test (checkin→gate_b2)", zorder=5)

    label_offsets = {
        "baggage": (0, -14), "food_court": (0, 11), "toilet_2": (0, -14), "info_desk": (0, -14),
        "toilet_1": (0, -14), "gate_b1": (-16, 11), "gate_b2": (-12, -15), "gate_b3": (0, -15),
        "security": (8, 11), "checkin": (0, -14),
    }
    for pid, p in places.items():
        ax.scatter([p["x"]], [p["y"]], s=45, c="#d62728", edgecolors="white", lw=0.8, zorder=6)
        ox_t, oy_t = label_offsets.get(pid, (0, 11))
        ax.annotate(pid, (p["x"], p["y"]), xytext=(ox_t, oy_t), textcoords="offset points",
                    ha="center", fontsize=7.5, fontweight="bold", color="#7f0000",
                    bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="#d62728", alpha=0.88, lw=0.5))
    # Mark survey waypoints
    for wlbl, (wx, wy) in (("wp_alcove_b1", (68.80, 53.50)), ("wp_checkin_mid", (79.35, 38.00))):
        ax.scatter([wx], [wy], marker="^", s=58, c="#d62728", edgecolors="black", lw=0.7, zorder=7)
        ax.annotate(wlbl, (wx, wy), xytext=(18, 2), textcoords="offset points", fontsize=7.2, fontweight="bold", color="#990000")

    ax.set_xlim(5.0, 94.0); ax.set_ylim(26.0, 58.0); ax.set_aspect("equal")
    ax.set_xlabel("X trong hệ map (m)"); ax.set_ylabel("Y trong hệ map (m)")
    ax.set_title("10 địa điểm thực nghiệm và 6 tuyến đường khảo sát từ Nav2 Planner trên bản đồ 22_10_c7 đầy đủ")
    ax.legend(loc="lower left", ncol=2, fontsize=7.7, framealpha=0.95)
    fig.tight_layout()
    save_fig(fig, "fig03_selected_routes_on_map")


def plot_fig04_stops_and_losses(main_rows: List[Dict]):
    cids = [c.combo_id for c in COMBOS]
    short = [c.combo_id.split("_")[0] + "\n" + c.behavior[:6] for c in COMBOS]
    modes = [("pred_off", "PRED_OFF", "#7f7f7f"), ("pred_legacy", "PRED_LEGACY", "#d62728"), ("pred_new", "PRED_NEW (0.15/0.50/0.35)", "#2ca02c")]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12.6, 6.8), sharex=True)
    x = np.arange(len(cids))
    w = 0.26

    # Panel A: Total stop time per combo across 3 modes (marking failed runs)
    for k, (m, lbl, col) in enumerate(modes):
        vals = []
        fails = []
        for cid in cids:
            r = next(x for x in main_rows if x["combo_id"] == cid and x["mode"] == m)
            vals.append(r["stop_all_time_s"])
            fails.append(not r["succeeded"])
        bars = ax1.bar(x + (k - 1) * w, vals, w, color=col, edgecolor="black", lw=0.4, label=lbl)
        for b, fl in zip(bars, fails):
            if fl:
                ax1.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.08, "FAIL", ha="center", va="bottom",
                         fontsize=6.8, fontweight="bold", color="#b30000", rotation=90)
    ax1.set_ylabel("Tổng thời gian dừng (s)")
    ax1.set_title("(a) Thời gian dừng toàn phần giữa 3 chế độ trên 12 tổ hợp (FAIL = TIMEOUT / SAFETY_ABORT)")
    ax1.set_ylim(0, 3.6)
    ax1.legend(loc="upper left", ncol=3)

    # Panel B: Separated observation-loss time (wall_occ vs drop/invalid; geom_fov=0 across all 36 main trials)
    for k, (m, lbl, col) in enumerate(modes):
        wall_v = [next(x for x in main_rows if x["combo_id"] == cid and x["mode"] == m)["loss_wall_occ_time_s"] for cid in cids]
        drop_v = [next(x for x in main_rows if x["combo_id"] == cid and x["mode"] == m)["loss_drop_or_invalid_time_s"] for cid in cids]
        xpos = x + (k - 1) * w
        ax2.bar(xpos, wall_v, w, color=col, edgecolor="black", lw=0.4, label=f"{lbl}: khuất tường" if k < 3 else None)
        ax2.bar(xpos, drop_v, w, bottom=wall_v, color=col, alpha=0.45, hatch="//", edgecolor="black", lw=0.35,
                label=f"{lbl}: rơi khung/depth lỗi" if k == 2 else None)
    ax2.set_xticks(x)
    ax2.set_xticklabels(short, fontsize=7.6)
    ax2.set_ylabel("Thời gian mất quan sát theo nguyên nhân (s)")
    ax2.set_title("(b) Phân tách nguyên nhân mất quan sát trên 36 lượt chính (geom_fov = 0.00 s trên cả 36 lượt)")
    ax2.set_ylim(0, 2.8)
    ax2.legend(loc="upper left", ncol=2, fontsize=7.5)

    fig.tight_layout()
    save_fig(fig, "fig04_stop_and_loss_comparison")


def plot_fig05_time_yaw_offset(main_rows: List[Dict]):
    cids = [c.combo_id for c in COMBOS]
    short = [c.combo_id.split("_")[0] for c in COMBOS]
    modes = [("pred_off", "PRED_OFF", "#7f7f7f"), ("pred_legacy", "PRED_LEGACY", "#d62728"), ("pred_new", "PRED_NEW (0.15/0.50/0.35)", "#2ca02c")]

    fig, axes = plt.subplots(2, 2, figsize=(12.6, 6.8))
    x = np.arange(len(cids))
    w = 0.26

    specs = [
        (axes[0, 0], "completion_time_sim_s", "Thời gian mô phỏng (s)", "(a) Thời gian chạy / hoàn thành trên 12 tổ hợp"),
        (axes[0, 1], "p95_abs_offset_visible", "P95 |e| (visible)", "(b) Độ lệch ngang P95 |e| (visible)"),
        (axes[1, 0], "mean_yaw_dev_rads", "Sai lệch góc TB (rad/s)", "(c) Sai lệch vận tốc góc |ω_guard - ω_nav_clamped|"),
        (axes[1, 1], "tv_wz_per_s", "TV(ωz)/s (rad/s²)", "(d) Tổng biến thiên vận tốc góc TV(ωz)/s"),
    ]
    for ax, key, ylabel, title in specs:
        for k, (m, lbl, col) in enumerate(modes):
            vals = [next(r for r in main_rows if r["combo_id"] == cid and r["mode"] == m)[key] for cid in cids]
            ax.bar(x + (k - 1) * w, vals, w, color=col, edgecolor="black", lw=0.35, label=lbl)
        ax.set_xticks(x)
        ax.set_xticklabels(short, fontsize=7.8)
        ax.set_ylabel(ylabel)
        ax.set_title(title)
    axes[0, 0].legend(loc="upper left", ncol=3, fontsize=7.6)
    axes[0, 1].axhline(0.55, color="#ff7f0e", ls=":", lw=1.0)
    axes[0, 1].axhline(0.88, color="black", ls="--", lw=1.0)
    fig.tight_layout()
    save_fig(fig, "fig05_time_yaw_and_offset_comparison")


def plot_fig06_section9_ablation(abl_rows: List[Dict]):
    cids = ["C03_R2_left_pre_offset", "C06_R3_right_pre_offset", "C10_R5_multi_alcove_slower", "C11_R6_narrow_pre_offset"]
    short = ["C03\nNgoặt trái lệch", "C06\nNgoặt phải lệch", "C10\nHốc 2 cua chậm", "C11\nHẹp lệch"]
    modes = [
        ("pred_off", "PRED_OFF", "#7f7f7f"),
        ("pred_current_only", "PRED_CURRENT_ONLY (0.05s, không dự báo)", "#ff7f0e"),
        ("pred_legacy", "PRED_LEGACY (0.8s, hàm cũ)", "#d62728"),
        ("pred_new", "PRED_NEW (0.8s, 0.15/0.50/0.35)", "#2ca02c"),
    ]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.4))
    x = np.arange(len(cids))
    w = 0.19

    for k, (m, lbl, col) in enumerate(modes):
        maxv = [next(r for r in abl_rows if r["combo_id"] == cid and r["mode"] == m)["max_abs_offset_visible"] for cid in cids]
        st_lbls = [next(r for r in abl_rows if r["combo_id"] == cid and r["mode"] == m)["status"] for cid in cids]
        bars = ax1.bar(x + (k - 1.5) * w, maxv, w, color=col, edgecolor="black", lw=0.4, label=lbl)
        for b, st in zip(bars, st_lbls):
            if st != "SUCCEEDED":
                tag = "TO" if st == "TIMEOUT" else "ABT"
                ax1.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.015, tag, ha="center", va="bottom",
                         fontsize=6.8, fontweight="bold", color="#990000")
    ax1.axhline(0.88, color="black", ls="--", lw=1.1, label="Ngưỡng FOV dự báo 0.88")
    ax1.axhline(1.00, color="#b30000", ls=":", lw=1.1, label="Biên FOV hình học 1.00")
    ax1.set_xticks(x); ax1.set_xticklabels(short, fontsize=8.0)
    ax1.set_ylabel("Độ lệch ngang cực đại Max |e|")
    ax1.set_ylim(0, 1.16)
    ax1.set_title("(a) Tách biệt dự báo 0.8s vs chọn ứng viên hiện tại (Max |e|)")
    ax1.legend(loc="lower right", fontsize=7.0, framealpha=0.95)

    # Panel B: Geometric FOV loss + P95 |e|
    for k, (m, lbl, col) in enumerate(modes):
        p95v = [next(r for r in abl_rows if r["combo_id"] == cid and r["mode"] == m)["p95_abs_offset_visible"] for cid in cids]
        gloss = [next(r for r in abl_rows if r["combo_id"] == cid and r["mode"] == m)["loss_geom_fov_time_s"] for cid in cids]
        bars = ax2.bar(x + (k - 1.5) * w, p95v, w, color=col, edgecolor="black", lw=0.4, label=lbl)
        for b, gl in zip(bars, gloss):
            if gl > 0.01:
                ax2.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.02, f"FOV mất\n{gl:.2f}s!", ha="center", va="bottom",
                         fontsize=7.0, fontweight="bold", color="#b30000")
    ax2.axhline(0.55, color="#ff7f0e", ls=":", lw=1.0)
    ax2.axhline(0.88, color="black", ls="--", lw=1.0)
    ax2.set_xticks(x); ax2.set_xticklabels(short, fontsize=8.0)
    ax2.set_ylabel("Độ lệch ngang P95 |e| (visible)")
    ax2.set_ylim(0, 1.08)
    ax2.set_title("(b) P95 |e| và sự cố mất FOV hình học ở C03 (PRED_CURRENT_ONLY)")

    fig.tight_layout()
    save_fig(fig, "fig06_section9_lookahead_ablation")


def plot_fig07_timeseries_c03():
    d_off = load_trial("C03_R2_left_pre_offset", "pred_off", 421)["trace"]
    d_cur = load_trial("C03_R2_left_pre_offset", "pred_current_only", 421)["trace"]
    d_leg = load_trial("C03_R2_left_pre_offset", "pred_legacy", 421)["trace"]
    d_new = load_trial("C03_R2_left_pre_offset", "pred_new", 421)["trace"]

    fig, axes = plt.subplots(3, 1, figsize=(12.0, 8.2), sharex=True)
    series = [
        (d_off, "PRED_OFF (TIMEOUT 100.1s)", "#7f7f7f", ":", 1.5),
        (d_cur, "PRED_CURRENT_ONLY (ABORT mất FOV 46.2s)", "#ff7f0e", "-.", 1.5),
        (d_leg, "PRED_LEGACY (SUCCEEDED 59.7s)", "#d62728", "--", 1.4),
        (d_new, "PRED_NEW 0.15/0.50/0.35 (SUCCEEDED 59.4s)", "#2ca02c", "-", 1.7),
    ]

    # Panel 1: |offset(t)|
    ax = axes[0]
    for tr, lbl, col, ls, lw in series:
        ax.plot([p["t"] for p in tr], [abs(p["offset"]) for p in tr], color=col, ls=ls, lw=lw, label=lbl)
    ax.axhline(0.55, color="#ff7f0e", ls=":", lw=1.0, alpha=0.8)
    ax.axhline(0.88, color="black", ls="--", lw=1.0)
    ax.axhline(1.00, color="#b30000", ls="-", lw=0.9, alpha=0.7)
    ax.set_ylabel("|e(t)| (camera sau)")
    ax.set_ylim(0, 1.15)
    ax.set_title("(a) Độ lệch ngang |e(t)| trên C03_R2_left_pre_offset (checkin → gate_b2, lệch +0.52 m)")
    ax.legend(loc="upper right", ncol=2, fontsize=7.6)

    # Panel 2: Forward velocity vx (Nav2 clamped vs Guard out)
    ax = axes[1]
    ax.plot([p["t"] for p in d_new], [max(0.0, min(0.30, p["nav_vx"])) for p in d_new], color="black", ls=":", lw=1.2, label="Nav2 kẹp $v_x$ (PRED_NEW)")
    for tr, lbl, col, ls, lw in series:
        ax.plot([p["t"] for p in tr], [p["gd_vx"] for p in tr], color=col, ls=ls, lw=lw * 0.9, label=lbl.split(" ")[0])
    ax.set_ylabel("Vận tốc tiến $v_x$ (m/s)")
    ax.set_ylim(-0.02, 0.34)
    ax.set_title("(b) Vận tốc tiến $v_x$ đầu vào Nav2 và sau VelocityGuard")
    ax.legend(loc="lower right", ncol=5, fontsize=7.4)

    # Panel 3: Angular velocity wz (showing PRED_OFF cancellation at t=70..100s!)
    ax = axes[2]
    ax.plot([p["t"] for p in d_off], [max(-0.20, min(0.20, p["nav_wz"])) for p in d_off], color="#1f77b4", ls=":", lw=1.3, label="Nav2 kẹp $\\omega_z$ (PRED_OFF)")
    for tr, lbl, col, ls, lw in series:
        ax.plot([p["t"] for p in tr], [p["gd_wz"] for p in tr], color=col, ls=ls, lw=lw * 0.9, label=lbl.split(" ")[0])
    ax.axvspan(68.0, 100.1, color="#ffe6e6", alpha=0.5, label="PRED_OFF triệt tiêu $\\omega_z$ tại đích (+0.07 - 0.07 ≈ 0)")
    ax.set_ylabel("Vận tốc góc $\\omega_z$ (rad/s)")
    ax.set_xlabel("Thời gian mô phỏng Gazebo (s)")
    ax.set_ylim(-0.23, 0.23)
    ax.set_title("(c) Vận tốc góc $\\omega_z$: PRED_OFF triệt tiêu lệnh quay đích, còn PRED_NEW giữ quyền quay của Nav2")
    ax.legend(loc="lower left", ncol=3, fontsize=7.4)

    fig.tight_layout()
    save_fig(fig, "fig07_timeseries_offset_and_vel_c03")


def plot_fig08_trajectories_c09_c10():
    arr = np.array(Image.open(MAP_PGM))
    H, W = arr.shape
    extent = [0.0, W * 0.05, 0.0, H * 0.05]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 5.4))

    # Left: C09 S-turn (checkin -> gate_b1)
    for ax, cid, xlim, ylim, title in (
        (ax1, "C09_R4_sturn_mid_lateral", (65.5, 82.0), (29.5, 51.0), "(a) Quỹ đạo chữ S (C09: checkin → gate_b1, cả 3 SUCCEEDED)"),
        (ax2, "C10_R5_multi_alcove_slower", (65.5, 82.0), (36.5, 56.5), "(b) 2 góc cua liên tiếp (C10: hốc B1 → checkin, khuất tường góc trong)"),
    ):
        ax.imshow(arr, cmap="gray", origin="upper", extent=extent, interpolation="nearest")
        for m, lbl, col, ls in (
            ("pred_off", "Robot PRED_OFF", "#1f77b4", "-"),
            ("pred_legacy", "Robot PRED_LEGACY", "#d62728", "--"),
            ("pred_new", "Robot PRED_NEW", "#2ca02c", "-"),
        ):
            tr = load_trial(cid, m, 421)["trace"]
            ax.plot([p["rx"] for p in tr], [p["ry"] for p in tr], color=col, ls=ls, lw=2.0, label=lbl)
            if m == "pred_new":
                ax.plot([p["px"] for p in tr], [p["py"] for p in tr], color="#ff7f0e", ls=":", lw=1.6, label="Hành khách (PRED_NEW)")
                # Mark first wall occlusion point if any
                wpt = next((p for p in tr if p["loss_wall"]), None)
                if wpt:
                    ax.plot([wpt["rx"], wpt["px"]], [wpt["ry"], wpt["py"]], "r-", lw=1.8, label="Tia nhìn bị tường góc cắt")
                    ax.scatter([wpt["rx"]], [wpt["ry"]], c="red", s=55, zorder=7)
                    ax.scatter([wpt["px"]], [wpt["py"]], c="#ff7f0e", marker="s", s=50, zorder=7)
        ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal")
        ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)")
        ax.set_title(title)
        ax.legend(loc="lower left", fontsize=7.5, framealpha=0.92)

    fig.tight_layout()
    save_fig(fig, "fig08_trajectories_multiturn_c09_c10")


def main():
    main_rows, abl_rows, summary = aggregate_all()
    regenerate_polished_world_figs()
    plot_fig03_selected_routes()
    plot_fig04_stops_and_losses(main_rows)
    plot_fig05_time_yaw_offset(main_rows)
    plot_fig06_section9_ablation(abl_rows)
    plot_fig07_timeseries_c03()
    plot_fig08_trajectories_c09_c10()
    print("All 8 PDF+PNG figures and summary CSV/JSON files generated cleanly!")


if __name__ == "__main__":
    main()
