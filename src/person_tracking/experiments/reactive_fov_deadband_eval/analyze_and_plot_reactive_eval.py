#!/usr/bin/env python3
"""Aggregate 2D screening + Real Gazebo (12 standard + 3-seed C12 + 4 independent holdout)
results with identical Section-9 metrics across PRED_OFF, PRED_LEGACY, PRED_NEW,
RX_B40_KP050_TM15, RX_B50_KP075_TM15 (and diagnostic RX_B30_KP100_TM15), and generate
all 7 publication-quality PDF vector + 300 DPI PNG figures."""

from collections import Counter
import csv
import json
import math
import os
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
GZ_PREV_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_gazebo_map_eval"))
for _d in (THIS_DIR, GZ_PREV_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from reactive_guard_core import compute_reactive_trim  # noqa: E402
from scenarios_22c7 import COMBOS, ROUTES  # noqa: E402
from independent_holdout_scenarios import HOLDOUT_COMBOS, HOLDOUT_ROUTES  # noqa: E402

RES_DIR = os.path.join(THIS_DIR, "results")
GZ_TRIALS_DIR = os.path.join(RES_DIR, "gazebo_trials")
PREV_GZ_TRIALS_DIR = os.path.join(GZ_PREV_DIR, "results", "trials")
FIG_DIR = os.path.join(THIS_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.0,
    "axes.titlesize": 10.0,
    "axes.labelsize": 9.0,
    "legend.fontsize": 7.8,
    "xtick.labelsize": 8.2,
    "ytick.labelsize": 8.2,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "axes.grid": True,
    "grid.alpha": 0.25,
})


def compute_unified_metrics_from_trace(trial_json: Dict, cfg_id: str, deadband_val: float = 0.08, fallback_combo_id: str = "") -> Dict:
    """Compute identical Section-9 metrics from ANY Gazebo trial JSON (whether from
    predictive_fov_gazebo_map_eval or reactive_fov_deadband_eval) so baseline and
    new numbers are 100% identically defined."""
    meta = trial_json.get("metrics", trial_json)
    tr = trial_json.get("trace", [])
    dt_sum = max(0.05, sum(float(r.get("dt", 0.05)) for r in tr))
    vis_offs = [abs(float(r["offset"])) for r in tr if r.get("geom_visible")]
    vis_arr = np.array(vis_offs) if vis_offs else np.array([0.0])

    dist_m = 0.0
    for i in range(1, len(tr)):
        dist_m += math.hypot(float(tr[i]["rx"]) - float(tr[i - 1]["rx"]), float(tr[i]["ry"]) - float(tr[i - 1]["ry"]))

    loss_geom_s = sum(float(r.get("dt", 0.05)) for r in tr if r.get("loss_geom"))
    loss_depth_s = sum(float(r.get("dt", 0.05)) for r in tr if r.get("loss_depth"))
    loss_wall_s = sum(float(r.get("dt", 0.05)) for r in tr if r.get("loss_wall"))
    loss_noise_drop_s = sum(float(r.get("dt", 0.05)) for r in tr if r.get("loss_drop") or r.get("loss_invalid"))

    stop_by_cause: Counter = Counter()
    stop_time_s = 0.0
    stop_events = 0
    prev_stop = False
    vel_viol = 0
    yaw_devs, dvx, dwz = [], [], []
    ct_ms = [float(r.get("compute_ms") or 0.0) for r in tr]

    nav_cancel_s = 0.0
    nav_cancel_events = 0
    prev_cancel = False
    nav_reverse_s = 0.0
    nav_reverse_events = 0
    prev_rev = False

    near_edge_s = 0.0
    le050 = 0
    gt070 = 0
    in_db = 0

    for i, r in enumerate(tr):
        dt = float(r.get("dt", 0.05))
        vx, vy, wz = float(r.get("gd_vx", 0.0)), float(r.get("gd_vy", 0.0)), float(r.get("gd_wz", 0.0))
        if vx < -1e-3 or vx > 0.305 or abs(vy) > 0.205 or abs(wz) > 0.205:
            vel_viol += 1
        cm_vx, cm_vy, cm_wz = float(r.get("cm_vx", vx)), float(r.get("cm_vy", vy)), float(r.get("cm_wz", wz))
        st = (math.hypot(cm_vx, cm_vy) < 0.005 and abs(cm_wz) < 0.005)
        if st:
            stop_time_s += dt
            stop_by_cause[str(r.get("reason", "UNKNOWN"))] += dt
            if not prev_stop:
                stop_events += 1
        prev_stop = st

        w_nav_c = max(-0.20, min(0.20, float(r.get("nav_wz", 0.0))))
        yaw_devs.append(abs(wz - w_nav_c))
        if i > 0:
            dvx.append(abs(vx - float(tr[i - 1].get("gd_vx", 0.0))))
            dwz.append(abs(wz - float(tr[i - 1].get("gd_wz", 0.0))))

        # Identical Nav2 cancellation / reversal definition across ALL modes
        nav_sig = abs(w_nav_c) > 0.03
        is_rev = nav_sig and (wz * w_nav_c < -1e-4)
        is_can = nav_sig and (is_rev or (abs(wz) <= 0.25 * abs(w_nav_c)))
        if is_can:
            nav_cancel_s += dt
            if not prev_cancel:
                nav_cancel_events += 1
        prev_cancel = is_can
        if is_rev:
            nav_reverse_s += dt
            if not prev_rev:
                nav_reverse_events += 1
        prev_rev = is_rev

        if r.get("geom_visible"):
            ao = abs(float(r["offset"]))
            if ao > 0.70:
                near_edge_s += dt
                gt070 += 1
            if ao <= 0.50:
                le050 += 1
            if ao <= deadband_val:
                in_db += 1

    n_vis = max(1, len(vis_offs))
    term = meta.get("terminal_status") or meta.get("status") or "UNKNOWN"
    comp_t = float(meta.get("completion_time_s") or meta.get("completion_time_sim_s") or dt_sum)
    return {
        "combo_id": meta.get("combo_id", fallback_combo_id),
        "config_id": cfg_id,
        "seed": int(meta.get("seed", 421)),
        "terminal_status": term,
        "succeeded": term == "SUCCEEDED",
        "completion_time_s": round(comp_t, 3),
        "rtf_avg": round(float(meta.get("rtf_avg") or meta.get("rtf") or 1.0), 4),
        "dist_traveled_m": round(dist_m, 3),
        "vel_limit_violations": vel_viol,
        "collision_count": int(meta.get("collision_count", meta.get("collision_ticks", 0))),
        "loss_geom_fov_s": round(loss_geom_s, 3),
        "loss_wall_occ_s": round(loss_wall_s, 3),
        "loss_depth_range_s": round(loss_depth_s, 3),
        "loss_noise_drop_s": round(loss_noise_drop_s, 3),
        "stop_time_s": round(stop_time_s, 3),
        "stop_events": stop_events,
        "stop_edge_conflict_s": round(stop_by_cause.get("NAV2_EDGE_TURNING_CONFLICT_STOP", 0.0), 3),
        "stop_distance_s": round(stop_by_cause.get("DISTANCE_EXCEEDED_STOP", 0.0) + stop_by_cause.get("DISTANCE_STOP_LATCHED", 0.0), 3),
        "stop_pred_wait_s": round(stop_by_cause.get("ESCORT_PREDICTIVE_FOV_WAIT", 0.0), 3),
        "mean_yaw_dev_rads": round(float(np.mean(yaw_devs)) if yaw_devs else 0.0, 5),
        "tv_vx_per_s": round(float(np.sum(dvx)) / dt_sum, 5) if dvx else 0.0,
        "tv_wz_per_s": round(float(np.sum(dwz)) / dt_sum, 5) if dwz else 0.0,
        "nav_cancel_events": nav_cancel_events,
        "nav_cancel_time_s": round(nav_cancel_s, 3),
        "nav_reverse_events": nav_reverse_events,
        "nav_reverse_time_s": round(nav_reverse_s, 3),
        "p95_abs_offset": round(float(np.percentile(vis_arr, 95)), 5),
        "max_abs_offset": round(float(np.max(vis_arr)), 5),
        "near_edge_time_s": round(near_edge_s, 3),
        "ratio_abs_e_le_050": round(le050 / n_vis, 5),
        "ratio_abs_e_gt_070": round(gt070 / n_vis, 5),
        "ratio_in_own_deadband": round(in_db / n_vis, 5),
        "compute_ms_mean": round(float(np.mean(ct_ms)) if ct_ms else 0.0, 4),
        "compute_ms_max": round(float(np.max(ct_ms)) if ct_ms else 0.0, 4),
    }


def load_trial(combo_id: str, cfg_id: str, seed: int = 421) -> Optional[Dict]:
    p1 = os.path.join(GZ_TRIALS_DIR, f"{combo_id}__{cfg_id}__s{seed}.json")
    if os.path.isfile(p1):
        with open(p1, "r", encoding="utf-8") as f:
            return json.load(f)
    p2 = os.path.join(PREV_GZ_TRIALS_DIR, f"{combo_id}__{cfg_id}__s{seed}.json")
    if os.path.isfile(p2):
        with open(p2, "r", encoding="utf-8") as f:
            return json.load(f)
    return None


def aggregate_gazebo_rows(rows: List[Dict], common_ids: set) -> List[Dict]:
    by_cfg: Dict[str, List[Dict]] = {}
    for r in rows:
        by_cfg.setdefault(r["config_id"], []).append(r)
    out = []
    for cid, grp in by_cfg.items():
        succ = [x for x in grp if x["succeeded"]]
        com = [x for x in grp if x["combo_id"] in common_ids]
        out.append({
            "config_id": cid,
            "n_trials": len(grp),
            "n_succeeded": len(succ),
            "completion_rate_pct": round(100.0 * len(succ) / max(1, len(grp)), 2),
            "failed": "; ".join(f"{x['combo_id']}:{x['terminal_status']}" for x in grp if not x["succeeded"]) or "None",
            "collisions": sum(x["collision_count"] for x in grp),
            "vel_violations": sum(x["vel_limit_violations"] for x in grp),
            "sum_loss_geom_s": round(sum(x["loss_geom_fov_s"] for x in grp), 3),
            "sum_loss_wall_s": round(sum(x["loss_wall_occ_s"] for x in grp), 3),
            "sum_loss_noise_drop_s": round(sum(x["loss_noise_drop_s"] for x in grp), 3),
            "mean_stop_s": round(float(np.mean([x["stop_time_s"] for x in grp])), 3),
            "sum_stop_edge_s": round(sum(x["stop_edge_conflict_s"] for x in grp), 3),
            "mean_time_common_s": round(float(np.mean([x["completion_time_s"] for x in com])), 2) if com else None,
            "mean_yaw_dev_rads": round(float(np.mean([x["mean_yaw_dev_rads"] for x in grp])), 5),
            "mean_tv_vx_per_s": round(float(np.mean([x["tv_vx_per_s"] for x in grp])), 4),
            "mean_tv_wz_per_s": round(float(np.mean([x["tv_wz_per_s"] for x in grp])), 4),
            "sum_nav_cancel_ev": sum(x["nav_cancel_events"] for x in grp),
            "mean_nav_cancel_s": round(float(np.mean([x["nav_cancel_time_s"] for x in grp])), 3),
            "sum_nav_reverse_ev": sum(x["nav_reverse_events"] for x in grp),
            "mean_nav_reverse_s": round(float(np.mean([x["nav_reverse_time_s"] for x in grp])), 3),
            "mean_p95_e": round(float(np.mean([x["p95_abs_offset"] for x in grp])), 4),
            "max_e": round(max(x["max_abs_offset"] for x in grp), 4),
            "mean_near_edge_s": round(float(np.mean([x["near_edge_time_s"] for x in grp])), 3),
            "mean_pct_le_050": round(100.0 * float(np.mean([x["ratio_abs_e_le_050"] for x in grp])), 2),
            "mean_pct_gt_070": round(100.0 * float(np.mean([x["ratio_abs_e_gt_070"] for x in grp])), 2),
            "mean_pct_own_db": round(100.0 * float(np.mean([x["ratio_in_own_deadband"] for x in grp])), 2),
            "compute_ms_mean": round(float(np.mean([x["compute_ms_mean"] for x in grp])), 4),
            "compute_ms_max": round(max(x["compute_ms_max"] for x in grp), 4),
        })
    return out


def save_csv(path: str, rows: List[Dict]):
    if not rows:
        return
    keys = list(rows[0].keys())
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


# === FIGURE 1: Rule A (step) vs Rule B (continuous deadband) ===
def plot_fig01_trim_laws():
    es = np.linspace(-1.0, 1.0, 2001)
    fig, axes = plt.subplots(1, 2, figsize=(11.2, 4.2), sharey=True)

    # Panel A: Step law (Rule A)
    ax = axes[0]
    curves_a = [
        ("PRED_OFF gốc (b=0.08, Kp=0.35, max=0.20)", 0.08, 0.35, 0.20, "#64748b", "-"),
        ("Quy luật A (b=0.30, Kp=0.35, max=0.20)", 0.30, 0.35, 0.20, "#ea580c", "--"),
        ("Quy luật A (b=0.50, Kp=0.35, max=0.20)", 0.50, 0.35, 0.20, "#dc2626", ":"),
    ]
    for lbl, b, kp, wm, col, ls in curves_a:
        y = [compute_reactive_trim(e, b, kp, wm, "step") for e in es]
        ax.plot(es, y, label=lbl, color=col, linestyle=ls, linewidth=2.0)
    ax.axvline(0.70, color="#991b1b", linestyle="-.", linewidth=1.0, alpha=0.7)
    ax.axvline(-0.70, color="#991b1b", linestyle="-.", linewidth=1.0, alpha=0.7, label="Ngưỡng gần biên |e|=0.70")
    ax.annotate("Bước nhảy gián đoạn\nΔω = -Kp·b = -0.175 rad/s", xy=(0.50, -0.175), xytext=(-0.88, -0.185),
                fontsize=7.8, color="#b91c1c", arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.0))
    ax.set_title("(a) Quy luật A hiện tại (bước nhảy tại |e| = b)")
    ax.set_xlabel("Độ lệch ngang chuẩn hóa e (camera sau)")
    ax.set_ylabel("Lượng hiệu chỉnh Δω (rad/s)")
    ax.set_ylim(-0.23, 0.23)
    ax.legend(loc="upper right", fontsize=7.4)

    # Panel B: Continuous deadband law (Rule B)
    ax = axes[1]
    curves_b = [
        ("RX_B30 (b=0.30, Kp=1.00, max=0.15)", 0.30, 1.00, 0.15, "#7c3aed", "--"),
        ("RX_B40 (b=0.40, Kp=0.50, max=0.15) [Đề xuất]", 0.40, 0.50, 0.15, "#16a34a", "-"),
        ("RX_B50 (b=0.50, Kp=0.75, max=0.15)", 0.50, 0.75, 0.15, "#2563eb", "-."),
    ]
    for lbl, b, kp, wm, col, ls in curves_b:
        y = [compute_reactive_trim(e, b, kp, wm, "continuous") for e in es]
        ax.plot(es, y, label=lbl, color=col, linestyle=ls, linewidth=2.2 if "Đề xuất" in lbl else 1.8)
    ax.axvspan(-0.40, 0.40, color="#22c55e", alpha=0.10, label="Vùng chết liên tục RX_B40 (Δω = 0)")
    ax.axvline(0.70, color="#991b1b", linestyle="-.", linewidth=1.0, alpha=0.7)
    ax.axvline(-0.70, color="#991b1b", linestyle="-.", linewidth=1.0, alpha=0.7)
    ax.annotate("Liên tục 0 → -0.15 rad/s\ntại |e| = 0.70 (không bước nhảy)", xy=(0.70, -0.15), xytext=(0.05, -0.205),
                fontsize=7.8, color="#15803d", arrowprops=dict(arrowstyle="->", color="#15803d", lw=1.0))
    ax.set_title("(b) Quy luật B vùng chết liên tục: Δω = -Kp·sign(e)·max(0, |e|-b)")
    ax.set_xlabel("Độ lệch ngang chuẩn hóa e (camera sau)")
    ax.legend(loc="upper right", fontsize=7.4)

    fig.suptitle("So sánh hai quy luật hiệu chỉnh góc quay theo độ lệch ngang e (quy ước camera sau)", fontsize=10.5, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig01_trim_laws_comparison.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig01_trim_laws_comparison.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 2: Stage 1 (b x Kp) 4-panel heatmap (2D DEV_REAL) ===
def plot_fig02_stage1_heatmap():
    with open(os.path.join(RES_DIR, "stage1_2d_dev_real.csv"), "r", encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r["group"] == "stage1_continuous"]
    bs = [0.08, 0.20, 0.30, 0.40, 0.50, 0.60]
    kps = [0.20, 0.35, 0.50, 0.75, 1.00]
    lookup = {(round(float(r["deadband_offset"]), 2), round(float(r["trim_kp"]), 2)): r for r in rows}

    metrics = [
        ("mean_tv_wz_per_s", "Dao động góc TV(ωz)/s (thấp tốt)", "YlGnBu_r", "{:.3f}"),
        ("mean_nav_cancel_time_s", "Thời gian triệt tiêu Nav2 TB (s, thấp tốt)", "YlOrRd", "{:.2f}"),
        ("max_abs_offset", "Độ lệch ngang cực đại Max |e| (≤0.85 tốt)", "RdYlGn_r", "{:.3f}"),
        ("mean_yaw_dev_rads", "Sai lệch góc so với Nav2 (rad/s, thấp tốt)", "PuBu", "{:.4f}"),
    ]
    selected_pts = [(0.30, 1.00), (0.40, 0.50), (0.50, 0.75)]

    fig, axes = plt.subplots(2, 2, figsize=(11.2, 7.6))
    for ax, (mkey, title, cmap, fmt) in zip(axes.flat, metrics):
        mat = np.zeros((len(bs), len(kps)))
        for i, b in enumerate(bs):
            for j, kp in enumerate(kps):
                mat[i, j] = float(lookup[(b, kp)][mkey])
        im = ax.imshow(mat, aspect="auto", cmap=cmap)
        ax.set_xticks(range(len(kps)))
        ax.set_xticklabels([f"{k:.2f}" for k in kps])
        ax.set_yticks(range(len(bs)))
        ax.set_yticklabels([f"{b:.2f}" for b in bs])
        ax.set_xlabel("Hệ số tỷ lệ Kp")
        ax.set_ylabel("Vùng chết b")
        ax.set_title(title)
        vmin, vmax = float(np.min(mat)), float(np.max(mat))
        mid = 0.5 * (vmin + vmax)
        for i, b in enumerate(bs):
            for j, kp in enumerate(kps):
                val = mat[i, j]
                is_sel = (b, kp) in selected_pts
                # Choose readable text color
                norm_v = (val - vmin) / max(1e-9, vmax - vmin)
                dark_bg = (norm_v > 0.62) if (not cmap.endswith("_r")) else (norm_v < 0.38)
                tcol = "white" if dark_bg else "#111827"
                ax.text(j, i, fmt.format(val) + ("★" if is_sel else ""), ha="center", va="center",
                        fontsize=8.0, fontweight="bold" if is_sel else "normal", color=tcol)
                if is_sel:
                    rect = plt.Rectangle((j - 0.48, i - 0.48), 0.96, 0.96, fill=False, edgecolor="#111827", linewidth=1.8)
                    ax.add_patch(rect)
        fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)

    fig.suptitle("Giai đoạn 1 (Mô phỏng 2D DEV_REAL, không phải Gazebo): Khảo sát 30 tổ hợp (b × Kp) vùng chết liên tục\n(★ = 3 cấu hình Pareto chọn sang Giai đoạn 2: b=0.30/Kp=1.00, b=0.40/Kp=0.50, b=0.50/Kp=0.75)", fontsize=10.2, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig02_stage1_heatmap_b_kp.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig02_stage1_heatmap_b_kp.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 3: Stage 2 trim_angular_max sweep (2D DEV_REAL) ===
def plot_fig03_stage2_trim_max():
    with open(os.path.join(RES_DIR, "stage2_2d_dev_real.csv"), "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    series = [
        ("b=0.30, Kp=1.00", 0.30, "#7c3aed", "o"),
        ("b=0.40, Kp=0.50", 0.40, "#16a34a", "s"),
        ("b=0.50, Kp=0.75", 0.50, "#2563eb", "^"),
    ]
    tvals = [0.05, 0.10, 0.15, 0.20]
    fig, axes = plt.subplots(1, 3, figsize=(12.0, 3.8))

    for lbl, b, col, mk in series:
        sub = {round(float(r["trim_angular_max"]), 2): r for r in rows if round(float(r["deadband_offset"]), 2) == b}
        geom = [float(sub[t]["sum_loss_geom_fov_s"]) + float(sub[t]["sum_loss_wall_occ_s"]) for t in tvals]
        mx = [float(sub[t]["max_abs_offset"]) for t in tvals]
        tvw = [float(sub[t]["mean_tv_wz_per_s"]) for t in tvals]
        axes[0].plot(tvals, geom, label=lbl, color=col, marker=mk, lw=2.0)
        axes[1].plot(tvals, mx, label=lbl, color=col, marker=mk, lw=2.0)
        axes[2].plot(tvals, tvw, label=lbl, color=col, marker=mk, lw=2.0)

    axes[0].set_title("(a) Tổng mất FOV + khuất tường (s)")
    axes[0].set_ylabel("Thời gian mất quan sát (s)")
    axes[0].annotate("0.05 rad/s quá yếu &\nvô hiệu hóa edge stop!", xy=(0.05, 5.05), xytext=(0.075, 4.1),
                     fontsize=7.6, color="#b91c1c", arrowprops=dict(arrowstyle="->", color="#b91c1c"))
    axes[1].set_title("(b) Độ lệch cực đại Max |e|")
    axes[1].axhline(0.85, color="#dc2626", ls="--", lw=1.0, label="Biên an toàn 0.85")
    axes[1].axvline(0.15, color="#15803d", ls=":", lw=1.3, label="Chọn 0.15 rad/s")
    axes[1].set_ylabel("Max |e|")
    axes[2].set_title("(c) Dao động vận tốc góc TV(ωz)/s")
    axes[2].axvline(0.15, color="#15803d", ls=":", lw=1.3)
    axes[2].set_ylabel("TV(ωz)/s (rad/s²)")

    for ax in axes:
        ax.set_xlabel("Giới hạn hiệu chỉnh trim_angular_max (rad/s)")
        ax.set_xticks(tvals)
        ax.legend(fontsize=7.3)
    fig.suptitle("Giai đoạn 2 (Mô phỏng 2D DEV_REAL): Ảnh hưởng của giới hạn hiệu chỉnh trim_angular_max", fontsize=10.3, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig03_stage2_trim_angular_max.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig03_stage2_trim_angular_max.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 4: Stage 3 near_edge_threshold & perception coupling ===
def plot_fig04_stage3_near_edge():
    with open(os.path.join(RES_DIR, "stage3_2d_dev_real.csv"), "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    b40_sync = [r for r in rows if r["group"] == "stage3_synced" and round(float(r["deadband_offset"]), 2) == 0.40 and round(float(r["near_edge_linear_scale"]), 2) == 0.50]
    b40_mask = [r for r in rows if r["group"] == "stage3_guard_only_masked" and round(float(r["deadband_offset"]), 2) == 0.40]
    b50_sync = [r for r in rows if r["group"] == "stage3_synced" and round(float(r["deadband_offset"]), 2) == 0.50 and round(float(r["near_edge_linear_scale"]), 2) == 0.50]

    ths = [0.70, 0.75, 0.80]
    s40 = {round(float(r["near_edge_threshold"]), 2): r for r in b40_sync}
    s50 = {round(float(r["near_edge_threshold"]), 2): r for r in b50_sync}
    m40 = {0.70: s40[0.70], **{round(float(r["near_edge_threshold"]), 2): r for r in b40_mask}}

    fig, axes = plt.subplots(1, 2, figsize=(10.8, 4.0))
    ax = axes[0]
    ax.plot(ths, [float(s40[t]["sum_loss_wall_occ_s"]) for t in ths], "s-", color="#16a34a", lw=2.0, label="b=0.40 (Đồng bộ perception+guard)")
    ax.plot(ths, [float(s50[t]["sum_loss_wall_occ_s"]) for t in ths], "^-", color="#2563eb", lw=2.0, label="b=0.50 (Đồng bộ perception+guard)")
    ax.plot(ths, [float(m40[t]["sum_loss_wall_occ_s"]) for t in ths], "o--", color="#dc2626", lw=2.0, label="b=0.40 (Chỉ sửa Guard — bị perception 0.70 che)")
    ax.set_title("(a) Tổng thời gian khuất tường theo ngưỡng gần biên")
    ax.set_xlabel("near_edge_threshold")
    ax.set_ylabel("Tổng thời gian khuất tường (s)")
    ax.set_xticks(ths)
    ax.legend(fontsize=7.4)

    ax = axes[1]
    ax.plot(ths, [float(s40[t]["mean_near_edge_eff_s"]) for t in ths], "s-", color="#16a34a", lw=2.0, label="b=0.40 (Đồng bộ)")
    ax.plot(ths, [float(s50[t]["mean_near_edge_eff_s"]) for t in ths], "^-", color="#2563eb", lw=2.0, label="b=0.50 (Đồng bộ)")
    ax.plot(ths, [float(m40[t]["mean_near_edge_eff_s"]) for t in ths], "o--", color="#dc2626", lw=2.0, label="b=0.40 (Chỉ sửa Guard — không đổi!)")
    ax.annotate("Bằng phẳng tuyệt đối vì\nobs['near_edge'] cố định 0.70!", xy=(0.78, float(m40[0.75]["mean_near_edge_eff_s"])),
                xytext=(0.742, 1.48), fontsize=7.6, color="#b91c1c", arrowprops=dict(arrowstyle="->", color="#b91c1c"))
    ax.set_title("(b) Thời gian kích hoạt gần biên thực tế TB (s)")
    ax.set_xlabel("near_edge_threshold")
    ax.set_ylabel("Thời gian near_edge hiệu lực TB (s)")
    ax.set_xticks(ths)
    ax.legend(fontsize=7.4)

    fig.suptitle("Giai đoạn 3 (2D DEV_REAL): Tác động của near_edge_threshold & chứng minh khớp nối Perception–Guard", fontsize=10.2, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig04_stage3_near_edge_coupling.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig04_stage3_near_edge_coupling.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 5: Gazebo comparison across all 5 methods (12 standard + 4 holdout) ===
def plot_fig05_gazebo_comparison(std_agg: List[Dict], hold_agg: List[Dict]):
    order = ["pred_off", "pred_legacy", "pred_new", "rx_b40_kp050_tm15", "rx_b50_kp075_tm15"]
    labels = ["PRED_OFF\n(0.08,step)", "PRED_LEG", "PRED_NEW\n(15/50/35)", "RX_B40\n(0.40,0.50)", "RX_B50\n(0.50,0.75)"]
    colors = ["#64748b", "#f59e0b", "#2563eb", "#16a34a", "#0d9488"]
    s_map = {r["config_id"]: r for r in std_agg}
    h_map = {r["config_id"]: r for r in hold_agg}

    fig, axes = plt.subplots(2, 3, figsize=(12.6, 7.2))
    x = np.arange(len(order))
    w = 0.36

    panels = [
        (axes[0, 0], "completion_rate_pct", "Tỷ lệ hoàn thành (%)", (0, 112), "{:.0f}%"),
        (axes[0, 1], "mean_tv_wz_per_s", "Dao động góc TV(ωz)/s (thấp tốt)", None, "{:.3f}"),
        (axes[0, 2], "mean_nav_cancel_s", "Triệt tiêu lệnh quay Nav2 TB (s)", None, "{:.1f}"),
        (axes[1, 0], "mean_p95_e", "P95 |e| khi còn quan sát", None, "{:.2f}"),
        (axes[1, 1], "mean_pct_le_050", "Tỷ lệ |e| ≤ 0.50 (ngưỡng chung, %)", (0, 110), "{:.0f}%"),
        (axes[1, 2], "sum_loss_wall_s", "Tổng thời gian khuất tường (s)", None, "{:.1f}"),
    ]

    for ax, key, title, ylim, fmt in panels:
        sv = [float(s_map[c][key]) for c in order]
        hv = [float(h_map[c][key]) for c in order]
        b1 = ax.bar(x - w / 2, sv, width=w, color=colors, edgecolor="#1f2937", lw=0.7, label="12 kịch bản chuẩn (C01..C12)")
        b2 = ax.bar(x + w / 2, hv, width=w, color=colors, edgecolor="#1f2937", lw=0.7, alpha=0.48, hatch="//", label="4 kịch bản holdout độc lập (H01..H04)")
        for bar, v in zip(b1, sv):
            ax.text(bar.get_x() + bar.get_width() / 2, v + (max(sv + hv) * 0.02 + 0.005), fmt.format(v), ha="center", va="bottom", fontsize=6.8)
        for bar, v in zip(b2, hv):
            ax.text(bar.get_x() + bar.get_width() / 2, v + (max(sv + hv) * 0.02 + 0.005), fmt.format(v), ha="center", va="bottom", fontsize=6.8, color="#374151")
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=7.6)
        ax.set_title(title)
        if ylim:
            ax.set_ylim(*ylim)
        else:
            ax.set_ylim(0, max(0.05, max(sv + hv) * 1.24))

    axes[0, 0].legend(loc="lower right", fontsize=7.2)
    fig.suptitle("Kiểm chứng Gazebo Harmonic + Nav2 MPPI Omni trên toàn bộ bản đồ 22_10_c7 (cột đặc = C01..C12; cột gạch = Holdout H01..H04)", fontsize=10.3, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig05_gazebo_methods_comparison.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig05_gazebo_methods_comparison.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 6: Synchronized Time Series at C03, C10, C11 ===
def plot_fig06_timeseries():
    combos = [
        ("C03_R2_left_pre_offset", "C03: Rẽ trái lệch ngang (+0.52m)"),
        ("C10_R5_multi_alcove_slower", "C10: Rẽ khỏi hốc B1 (khách chậm 0.22 m/s)"),
        ("C11_R6_narrow_pre_offset", "C11: Rẽ hành lang hẹp lệch ngang"),
    ]
    methods = [
        ("pred_off", "PRED_OFF (gốc)", "#64748b", "--"),
        ("pred_new", "PRED_NEW (15/50/35)", "#2563eb", ":"),
        ("rx_b40_kp050_tm15", "RX_B40 (b=0.40, Kp=0.50)", "#16a34a", "-"),
    ]

    fig, axes = plt.subplots(3, 3, figsize=(13.2, 8.8), sharex="col")
    for col_i, (cid, ctitle) in enumerate(combos):
        for mid, mlbl, mcol, mls in methods:
            d = load_trial(cid, mid, 421)
            if not d:
                continue
            meta = d.get("metrics", d)
            tr = d["trace"]
            ts = [r["t"] for r in tr]
            offs = [r["offset"] if r["geom_visible"] else np.nan for r in tr]
            w_nav = [max(-0.20, min(0.20, r["nav_wz"])) for r in tr]
            w_out = [r["gd_wz"] for r in tr]
            dw = [r["delta_omega"] if r.get("delta_omega") is not None else (wo - wn) for r, wo, wn in zip(tr, w_out, w_nav)]

            st_lbl = (meta.get("terminal_status") or meta.get("status") or "UNK")[:4]
            ct_lbl = float(meta.get("completion_time_s") or meta.get("completion_time_sim_s") or 0.0)
            axes[0, col_i].plot(ts, offs, label=f"{mlbl} ({st_lbl} {ct_lbl:.0f}s)", color=mcol, ls=mls, lw=1.6)
            axes[1, col_i].plot(ts, dw, label=mlbl, color=mcol, ls=mls, lw=1.4)
            axes[2, col_i].plot(ts, w_out, label=mlbl, color=mcol, ls=mls, lw=1.5)
            if mid == "rx_b40_kp050_tm15":
                axes[2, col_i].plot(ts, w_nav, label="ω_nav (Nav2)", color="#111827", ls="-.", lw=1.0, alpha=0.65)

        axes[0, col_i].set_title(ctitle, fontweight="bold")
        axes[0, col_i].axhspan(-0.40, 0.40, color="#22c55e", alpha=0.08)
        axes[0, col_i].axhline(0.70, color="#dc2626", ls=":", lw=0.9)
        axes[0, col_i].axhline(-0.70, color="#dc2626", ls=":", lw=0.9)
        axes[0, col_i].set_ylim(-1.05, 1.05)
        axes[1, col_i].set_ylim(-0.22, 0.22)
        axes[2, col_i].set_ylim(-0.23, 0.23)
        axes[2, col_i].set_xlabel("Thời gian mô phỏng (s)")
        axes[0, col_i].legend(loc="best", fontsize=6.8)

    axes[0, 0].set_ylabel("Độ lệch ngang e(t)")
    axes[1, 0].set_ylabel("Hiệu chỉnh Δω(t) (rad/s)")
    axes[2, 0].set_ylabel("Vận tốc góc ω_out & ω_nav (rad/s)")
    axes[2, 0].legend(loc="best", fontsize=6.8)

    fig.suptitle("Diễn biến đồng bộ theo thời gian (Gazebo MPPI Omni) tại C03, C10 và C11: e(t), Δω(t) và ω_out(t)", fontsize=10.5, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig06_timeseries_c03_c10_c11.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig06_timeseries_c03_c10_c11.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 7: Full map + zoomed trajectories (C03, C10, H01) ===
def plot_fig07_trajectories():
    arr = np.array(Image.open(MAP_PGM))
    H, W = arr.shape
    res = 0.05
    occ = arr < 100
    free = arr >= 250
    bg = np.full((H, W, 3), 0.88, dtype=np.float32)
    bg[free] = [0.98, 0.98, 0.98]
    bg[occ] = [0.22, 0.26, 0.32]
    extent = [0.0, W * res, 0.0, H * res]

    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.4))
    panels = [
        (axes[0], "C03_R2_left_pre_offset", (72.5, 82.0), (29.5, 48.0), "(a) C03: Rẽ trái checkin→gate_b2"),
        (axes[1], "C10_R5_multi_alcove_slower", (66.5, 81.5), (36.5, 55.0), "(b) C10: Hốc B1 (khách chậm 0.22 m/s)"),
        (axes[2], "H01_HR1_narrow_right_pre_offset", (10.5, 26.0), (42.5, 50.0), "(c) Holdout H01: food_court→baggage"),
    ]
    styles = [
        ("pred_off", "PRED_OFF", "#64748b", "--", 1.7),
        ("pred_new", "PRED_NEW", "#2563eb", ":", 1.9),
        ("rx_b40_kp050_tm15", "RX_B40 (0.40/0.50)", "#16a34a", "-", 2.1),
    ]
    for ax, cid, xlim, ylim, title in panels:
        ax.imshow(bg, origin="upper", extent=extent, aspect="equal")
        for mid, lbl, col, ls, lw in styles:
            d = load_trial(cid, mid, 421)
            if not d:
                continue
            meta = d.get("metrics", d)
            st_lbl = (meta.get("terminal_status") or meta.get("status") or "UNK")[:4]
            rx = [r["rx"] for r in d["trace"]]
            ry = [r["ry"] for r in d["trace"]]
            ax.plot(rx, ry, label=f"{lbl} ({st_lbl})", color=col, ls=ls, lw=lw)
            if mid == "rx_b40_kp050_tm15":
                px = [r["px"] for r in d["trace"]]
                py = [r["py"] for r in d["trace"]]
                ax.plot(px, py, label="Hành khách (RX_B40)", color="#f97316", ls="-.", lw=1.2, alpha=0.85)
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        ax.set_title(title)
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.legend(loc="best", fontsize=7.0)

    fig.suptitle("Quỹ đạo robot và hành khách trên bản đồ thật 22_10_c7 (Gazebo MPPI Omni)", fontsize=10.5, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig07_trajectories_22c7_map.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig07_trajectories_22c7_map.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def main():
    db_map = {"pred_off": 0.08, "pred_legacy": 0.08, "pred_new": 0.08, "rx_b30_kp100_tm15": 0.30, "rx_b40_kp050_tm15": 0.40, "rx_b50_kp075_tm15": 0.50}

    # 1. Aggregate 12 Standard Scenarios (seed 421) across 5 full methods
    std_methods = ["pred_off", "pred_legacy", "pred_new", "rx_b40_kp050_tm15", "rx_b50_kp075_tm15"]
    std_rows = []
    for c in COMBOS:
        for m in std_methods:
            d = load_trial(c.combo_id, m, 421)
            if d is None:
                print(f"[WARN] Missing standard trial {c.combo_id} / {m} / s421", file=sys.stderr)
                continue
            std_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m]))
    save_csv(os.path.join(RES_DIR, "gazebo_12_standard_trials.csv"), std_rows)

    # Common succeeded combos across all 5 methods on 12 standard scenarios
    common_std = set(c.combo_id for c in COMBOS)
    for m in std_methods:
        sids = {r["combo_id"] for r in std_rows if r["config_id"] == m and r["succeeded"]}
        common_std &= sids
    std_agg = aggregate_gazebo_rows(std_rows, common_std)
    save_csv(os.path.join(RES_DIR, "gazebo_12_standard_summary.csv"), std_agg)

    # 2. Aggregate 3-seed C12 comparison
    c12_rows = []
    for m in std_methods:
        for sd in (421, 422, 423):
            d = load_trial("C12_R6_narrow_noisy_drop", m, sd)
            if d is not None:
                c12_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m]))
    save_csv(os.path.join(RES_DIR, "gazebo_c12_3seed_trials.csv"), c12_rows)
    c12_agg = aggregate_gazebo_rows(c12_rows, {"C12_R6_narrow_noisy_drop"})
    save_csv(os.path.join(RES_DIR, "gazebo_c12_3seed_summary.csv"), c12_agg)

    # 3. Diagnostic rx_b30_kp100_tm15 on C03/C10/C11
    diag_rows = []
    for cid in ("C03_R2_left_pre_offset", "C10_R5_multi_alcove_slower", "C11_R6_narrow_pre_offset"):
        for m in ("pred_off", "pred_new", "rx_b30_kp100_tm15", "rx_b40_kp050_tm15", "rx_b50_kp075_tm15"):
            d = load_trial(cid, m, 421)
            if d is not None:
                diag_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m]))
    save_csv(os.path.join(RES_DIR, "gazebo_diagnostic_c03_c10_c11.csv"), diag_rows)

    # 4. Aggregate 4 Independent Unseen Holdout Scenarios (seed 421)
    hold_rows = []
    for c in HOLDOUT_COMBOS:
        for m in std_methods:
            d = load_trial(c.combo_id, m, 421)
            if d is None:
                print(f"[WARN] Missing holdout trial {c.combo_id} / {m} / s421", file=sys.stderr)
                continue
            hold_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m]))
    save_csv(os.path.join(RES_DIR, "gazebo_4_holdout_trials.csv"), hold_rows)

    common_hold = set(c.combo_id for c in HOLDOUT_COMBOS)
    for m in std_methods:
        sids = {r["combo_id"] for r in hold_rows if r["config_id"] == m and r["succeeded"]}
        common_hold &= sids
    hold_agg = aggregate_gazebo_rows(hold_rows, common_hold)
    save_csv(os.path.join(RES_DIR, "gazebo_4_holdout_summary.csv"), hold_agg)

    # Save master JSON summary
    master = {
        "common_standard_succeeded": sorted(common_std),
        "common_holdout_succeeded": sorted(common_hold),
        "standard_12_summary": std_agg,
        "c12_3seed_summary": c12_agg,
        "holdout_4_summary": hold_agg,
    }
    with open(os.path.join(RES_DIR, "gazebo_master_summary.json"), "w", encoding="utf-8") as f:
        json.dump(master, f, indent=2)

    print("\n=== GAZEBO 12 STANDARD SCENARIOS SUMMARY ===")
    for r in std_agg:
        print(
            f"  {r['config_id']:18s} | {r['n_succeeded']:2d}/{r['n_trials']} ({r['completion_rate_pct']:5.1f}%) | "
            f"geom={r['sum_loss_geom_s']:.2f}s wall={r['sum_loss_wall_s']:.2f}s | stop={r['mean_stop_s']:.2f}s (ed={r['sum_stop_edge_s']:.2f}s) | "
            f"TVw={r['mean_tv_wz_per_s']:.3f} TVv={r['mean_tv_vx_per_s']:.3f} | can={r['mean_nav_cancel_s']:.2f}s rev={r['mean_nav_reverse_s']:.2f}s | "
            f"yd={r['mean_yaw_dev_rads']:.4f} | p95={r['mean_p95_e']:.3f} max={r['max_e']:.3f} | <=0.5:{r['mean_pct_le_050']:.1f}% >0.7:{r['mean_pct_gt_070']:.1f}% | fail={r['failed']}"
        )

    print("\n=== GAZEBO 3-SEED C12 SUMMARY ===")
    for r in c12_agg:
        print(
            f"  {r['config_id']:18s} | {r['n_succeeded']}/{r['n_trials']} | t={r['mean_time_common_s']}s | "
            f"stop={r['mean_stop_s']:.2f}s | TVw={r['mean_tv_wz_per_s']:.3f} | can={r['mean_nav_cancel_s']:.2f}s | p95={r['mean_p95_e']:.3f} max={r['max_e']:.3f}"
        )

    print("\n=== GAZEBO 4 INDEPENDENT HOLDOUT SCENARIOS SUMMARY ===")
    for r in hold_agg:
        print(
            f"  {r['config_id']:18s} | {r['n_succeeded']}/{r['n_trials']} ({r['completion_rate_pct']:5.1f}%) | "
            f"geom={r['sum_loss_geom_s']:.2f}s wall={r['sum_loss_wall_s']:.2f}s | stop={r['mean_stop_s']:.2f}s (ed={r['sum_stop_edge_s']:.2f}s) | "
            f"TVw={r['mean_tv_wz_per_s']:.3f} | can={r['mean_nav_cancel_s']:.2f}s rev={r['mean_nav_reverse_s']:.2f}s | "
            f"yd={r['mean_yaw_dev_rads']:.4f} | p95={r['mean_p95_e']:.3f} max={r['max_e']:.3f} | <=0.5:{r['mean_pct_le_050']:.1f}% >0.7:{r['mean_pct_gt_070']:.1f}% | fail={r['failed']}"
        )

    # Generate all 7 figures
    plot_fig01_trim_laws()
    plot_fig02_stage1_heatmap()
    plot_fig03_stage2_trim_max()
    plot_fig04_stage3_near_edge()
    if std_agg and hold_agg:
        plot_fig05_gazebo_comparison(std_agg, hold_agg)
    plot_fig06_timeseries()
    plot_fig07_trajectories()
    print("\nGenerated all 7 PDF + PNG figures in:", FIG_DIR, flush=True)


if __name__ == "__main__":
    main()
