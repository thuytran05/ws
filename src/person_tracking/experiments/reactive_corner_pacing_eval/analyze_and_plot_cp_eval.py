#!/usr/bin/env python3
"""Unified Section-7 aggregation & 5 publication-ready PDF vector + 300 DPI PNG
figures for reactive_corner_pacing_eval (RX_B40_KP050_TM15 + Corner Pacing vs
RX_B40_ORIG, CP_EXISTING, PRED_OFF, PRED_LEGACY, and PRED_NEW)."""

import csv
import json
import math
import os
import sys
from typing import Dict, List, Optional

import numpy as np
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", ".."))
GZ_PREV_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "predictive_fov_gazebo_map_eval"))
RX_EVAL_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "reactive_fov_deadband_eval"))
for _d in (THIS_DIR, RX_EVAL_DIR, GZ_PREV_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from analyze_and_plot_reactive_eval import (  # noqa: E402
    aggregate_gazebo_rows,
    compute_unified_metrics_from_trace,
    save_csv,
)
from reactive_corner_pacing_guard import compute_corner_pace_scale  # noqa: E402
from scenarios_22c7 import COMBOS, ROUTES  # noqa: E402
from independent_holdout_scenarios import HOLDOUT_COMBOS, HOLDOUT_ROUTES  # noqa: E402
from new_slow_turn_scenarios import NEW_SLOW_COMBOS  # noqa: E402

RES_DIR = os.path.join(THIS_DIR, "results")
CP_TRIALS_DIR = os.path.join(RES_DIR, "gazebo_trials")
RX_TRIALS_DIR = os.path.join(RX_EVAL_DIR, "results", "gazebo_trials")
PREV_TRIALS_DIR = os.path.join(GZ_PREV_DIR, "results", "trials")
FIG_DIR = os.path.join(THIS_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

MAP_PGM = os.path.join(SRC_DIR, "linorobot2", "linorobot2_navigation", "maps", "22_10_c7.pgm")

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.0,
    "axes.titlesize": 10.0,
    "axes.labelsize": 9.0,
    "legend.fontsize": 7.6,
    "xtick.labelsize": 8.1,
    "ytick.labelsize": 8.1,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "axes.grid": True,
    "grid.alpha": 0.25,
})


def load_any_trial(combo_id: str, cfg_id: str, seed: int = 421) -> Optional[Dict]:
    aliases = [cfg_id]
    if cfg_id == "rx_b40_orig":
        aliases.append("rx_b40_kp050_tm15")
    for name in aliases:
        for d_dir in (CP_TRIALS_DIR, RX_TRIALS_DIR, PREV_TRIALS_DIR):
            p = os.path.join(d_dir, f"{combo_id}__{name}__s{seed}.json")
            if os.path.isfile(p):
                with open(p, "r", encoding="utf-8") as f:
                    return json.load(f)
    return None


# === FIGURE 1: Existing vs Continuous Corner Pacing Laws ===
def plot_fig01_laws():
    ds = np.linspace(1.2, 2.2, 200)
    ws = np.linspace(0.0, 0.22, 200)
    D, W = np.meshgrid(ds, ws)
    Z_ex = np.vectorize(lambda d, w: compute_corner_pace_scale(d, w, "existing", 1.65, 0.60, 0.10, 0.10, 0.25))(D, W)
    Z_co = np.vectorize(lambda d, w: compute_corner_pace_scale(d, w, "continuous", 1.50, 0.50, 0.05, 0.10, 0.30))(D, W)

    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.0))
    im0 = axes[0].contourf(D, W, Z_ex, levels=np.linspace(0.25, 1.0, 16), cmap="YlGnBu")
    axes[0].axhline(0.10, color="#dc2626", ls="--", lw=1.2)
    axes[0].axvline(1.65, color="#dc2626", ls=":", lw=1.1)
    axes[0].text(1.68, 0.108, "Bước nhảy tại |ω|=0.10!", color="#b91c1c", fontsize=7.6, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85))
    axes[0].set_title("(a) Corner pacing nguyên bản (d>1.65, |ω|>0.10)")
    axes[0].set_xlabel("Khoảng cách hành khách d (m)")
    axes[0].set_ylabel("|ω_nav| (rad/s)")
    fig.colorbar(im0, ax=axes[0], fraction=0.046, pad=0.04)

    im1 = axes[1].contourf(D, W, Z_co, levels=np.linspace(0.25, 1.0, 16), cmap="YlGnBu")
    axes[1].axhline(0.05, color="#15803d", ls="--", lw=1.1)
    axes[1].axvline(1.50, color="#15803d", ls=":", lw=1.1)
    axes[1].text(1.53, 0.060, "Liên tục C⁰ (0 bước nhảy)", color="#14532d", fontsize=7.6, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85))
    axes[1].set_title("(b) Quy luật liên tục đề xuất (d≥1.50, |ω|≥0.05)")
    axes[1].set_xlabel("Khoảng cách hành khách d (m)")
    axes[1].set_ylabel("|ω_nav| (rad/s)")
    fig.colorbar(im1, ax=axes[1], fraction=0.046, pad=0.04)

    # Panel (c): Cross-section vs |omega| at d = 1.90 m
    ax = axes[2]
    ax.plot(ws, [compute_corner_pace_scale(1.90, w, "existing", 1.65, 0.60, 0.10, 0.10, 0.25) for w in ws],
            color="#dc2626", ls="--", lw=2.0, label="CP_EXISTING (d=1.90m: nhảy 1.0→0.58)")
    ax.plot(ws, [compute_corner_pace_scale(1.90, w, "continuous", 1.50, 0.50, 0.05, 0.10, 0.30) for w in ws],
            color="#16a34a", ls="-", lw=2.2, label="CP_CONT (d=1.90m: liên tục 1.0→0.44)")
    ax.plot(ws, [compute_corner_pace_scale(1.65, w, "continuous", 1.50, 0.50, 0.05, 0.10, 0.30) for w in ws],
            color="#2563eb", ls="-.", lw=1.8, label="CP_CONT (d=1.65m: giảm sớm 1.0→0.79)")
    ax.set_title("(c) Mặt cắt hệ số tốc độ tiến theo |ω_nav|")
    ax.set_xlabel("|ω_nav| (rad/s)")
    ax.set_ylabel("Hệ số trần vận tốc tiến v_x / v_max")
    ax.set_ylim(0.20, 1.06)
    ax.legend(loc="lower left", fontsize=7.2)

    fig.suptitle("So sánh cơ chế giảm tốc qua cua (Corner Pacing): nguyên bản (bước nhảy theo ω) vs liên tục song tuyến tính", fontsize=10.3, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig01_corner_pacing_laws.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig01_corner_pacing_laws.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 2: 2D Screening Summary (DEV_REAL) ===
def plot_fig02_2d_screening():
    with open(os.path.join(RES_DIR, "screening_2d_corner_pacing_dev_real.csv"), "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    cont = [r for r in rows if r["pacing_mode"] == "continuous" and abs(float(r["min_scale"]) - 0.30) < 1e-4]
    ds = [1.50, 1.65, 1.80]
    ws = [0.05, 0.10, 0.15]
    lk = {(round(float(r["d_start"]), 2), round(float(r["w_thresh"]), 2)): r for r in cont}
    orig = next(r for r in rows if r["config_id"] == "RX_B40_ORIG")
    exst = next(r for r in rows if r["config_id"] == "CP_EXISTING")

    fig, axes = plt.subplots(1, 3, figsize=(12.6, 3.9))
    for ax, (mkey, title, cmap, fmt) in zip(
        axes[:2],
        [
            ("mean_tv_vx", "Dao động vận tốc tiến TV(vx)/s (min_scale=0.30)", "YlGnBu_r", "{:.4f}"),
            ("max_e", "Độ lệch ngang cực đại Max |e| (min_scale=0.30)", "RdYlGn_r", "{:.3f}"),
        ],
    ):
        mat = np.array([[float(lk[(d, w)][mkey]) for w in ws] for d in ds])
        im = ax.imshow(mat, aspect="auto", cmap=cmap)
        ax.set_xticks(range(3)); ax.set_xticklabels([f"{w:.2f}" for w in ws])
        ax.set_yticks(range(3)); ax.set_yticklabels([f"{d:.2f}" for d in ds])
        ax.set_xlabel("Ngưỡng góc kích hoạt w_thresh (rad/s)")
        ax.set_ylabel("Ngưỡng khoảng cách d_start (m)")
        ax.set_title(title)
        vmin, vmax = float(mat.min()), float(mat.max())
        for i, d in enumerate(ds):
            for j, w in enumerate(ws):
                val = mat[i, j]
                sel = (d == 1.50 and w == 0.05)
                nv = (val - vmin) / max(1e-9, vmax - vmin)
                dark = (nv < 0.40) if cmap.endswith("_r") else (nv > 0.60)
                ax.text(j, i, fmt.format(val) + ("★" if sel else ""), ha="center", va="center",
                        fontsize=8.2, fontweight="bold" if sel else "normal", color="white" if dark else "#111827")
                if sel:
                    ax.add_patch(plt.Rectangle((j - 0.48, i - 0.48), 0.96, 0.96, fill=False, edgecolor="#111827", lw=1.8))
        fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)

    # Panel (c): Direct bar comparison of TVv & TVw across RX_B40_ORIG, CP_EXISTING, CP_CONT (d=1.50, w=0.05, m=0.30/0.50/0.70)
    ax = axes[2]
    cids = ["RX_B40_ORIG", "CP_EXISTING", "CP_C_d150_w05_m30", "CP_C_d150_w05_m50", "CP_C_d150_w05_m70"]
    lbls = ["RX_B40\n(gốc)", "CP\nnguyên bản", "CP_CONT\nm=0.30★", "CP_CONT\nm=0.50", "CP_CONT\nm=0.70"]
    rmap = {r["config_id"]: r for r in rows}
    x = np.arange(len(cids))
    tvv = [float(rmap[c]["mean_tv_vx"]) for c in cids]
    tvw = [float(rmap[c]["mean_tv_wz"]) for c in cids]
    ax.bar(x - 0.18, tvv, width=0.35, color="#2563eb", label="TV(vx)/s")
    ax.bar(x + 0.18, tvw, width=0.35, color="#16a34a", label="TV(ωz)/s")
    ax.set_xticks(x); ax.set_xticklabels(lbls, fontsize=7.4)
    ax.set_ylabel("Total Variation / s")
    ax.set_title("So sánh dao động (2D DEV_REAL)")
    ax.legend(fontsize=7.4)

    fig.suptitle("Sàng lọc bổ sung 2D trên DEV_REAL (29 cấu hình, không phải Gazebo): ảnh hưởng d_start, w_thresh và min_scale", fontsize=10.2, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig02_2d_cp_screening.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig02_2d_cp_screening.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 3: Comprehensive Gazebo comparison across ALL 3 test suites ===
def plot_fig03_gazebo_bars(std_agg: List[Dict], hold_agg: List[Dict], new_agg: List[Dict]):
    order = ["pred_off", "pred_new", "rx_b40_orig", "cp_cont_d150_w05_m30"]
    labels = ["PRED_OFF\n(0.08,step)", "PRED_NEW\n(15/50/35)", "RX_B40\n(không CP)", "RX_B40+CP\n(liên tục)★"]
    colors = ["#64748b", "#2563eb", "#f59e0b", "#16a34a"]
    sm = {r["config_id"]: r for r in std_agg}
    hm = {r["config_id"]: r for r in hold_agg}
    nm = {r["config_id"]: r for r in new_agg}

    fig, axes = plt.subplots(2, 3, figsize=(13.0, 7.2))
    x = np.arange(len(order))
    w = 0.26

    panels = [
        (axes[0, 0], "completion_rate_pct", "Tỷ lệ hoàn thành (%)", (0, 116), "{:.0f}%"),
        (axes[0, 1], "sum_loss_wall_s", "Tổng thời gian khuất tường (s)", None, "{:.2f}"),
        (axes[0, 2], "mean_tv_wz_per_s", "Dao động góc TV(ωz)/s (thấp tốt)", None, "{:.3f}"),
        (axes[1, 0], "mean_tv_vx_per_s", "Dao động vận tốc tiến TV(vx)/s", None, "{:.3f}"),
        (axes[1, 1], "mean_nav_cancel_s", "Triệt tiêu lệnh quay Nav2 TB (s)", None, "{:.1f}"),
        (axes[1, 2], "mean_p95_e", "P95 |e| khi còn quan sát", None, "{:.2f}"),
    ]

    for ax, key, title, ylim, fmt in panels:
        sv = [float(sm[c][key]) for c in order]
        hv = [float(hm[c][key]) for c in order]
        # For new slow-turn holdout (S01..S04), pred_off wasn't run; show 0/NA cleanly for pred_off and real values for others
        nv = [float(nm[c][key]) if c in nm else np.nan for c in order]

        b1 = ax.bar(x - w, sv, width=w, color=colors, edgecolor="#1f2937", lw=0.7, label="12 chuẩn (C01..C12)")
        b2 = ax.bar(x, hv, width=w, color=colors, edgecolor="#1f2937", lw=0.7, alpha=0.55, hatch="//", label="4 đối chiếu (H01..H04)")
        b3 = ax.bar(x + w, [0 if np.isnan(v) else v for v in nv], width=w, color=colors, edgecolor="#1f2937", lw=0.7, alpha=0.35, hatch="..", label="4 cua chậm mới (S01..S04)")

        all_v = [v for v in sv + hv + nv if not np.isnan(v)]
        pad = max(all_v) * 0.02 + 0.004 if all_v else 0.05
        for bars, vals in ((b1, sv), (b2, hv), (b3, nv)):
            for bar, v in zip(bars, vals):
                if np.isnan(v):
                    continue
                ax.text(bar.get_x() + bar.get_width() / 2, v + pad, fmt.format(v), ha="center", va="bottom", fontsize=6.2)

        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=7.6)
        ax.set_title(title)
        if ylim:
            ax.set_ylim(*ylim)
        else:
            ax.set_ylim(0, max(0.05, max(all_v) * 1.26))

    axes[0, 0].legend(loc="lower right", fontsize=6.9)
    fig.suptitle("Kiểm chứng Gazebo Harmonic + Nav2 MPPI Omni trên toàn bộ 22_10_c7: C01..C12, H01..H04 và tập cua chậm mới S01..S04", fontsize=10.3, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig03_gazebo_comprehensive_comparison.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig03_gazebo_comprehensive_comparison.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 4: Detailed Time Series at C08, C10, H03 ===
def plot_fig04_timeseries():
    combos = [
        ("C08_R3_right_slower", "C08: Rẽ phải (khách 0.22 m/s)", (10.0, 32.0)),
        ("C10_R5_multi_alcove_slower", "C10: Rẽ hốc B1 (khách 0.22 m/s)", (22.0, 42.0)),
        ("H03_HR3_checkin_b3_right_slower", "H03: Rẽ phải checkin→B3 (0.22 m/s)", (50.0, 72.0)),
    ]
    methods = [
        ("rx_b40_orig", "RX_B40 gốc (ABORT)", "#dc2626", "--"),
        ("pred_new", "PRED_NEW (15/50/35)", "#2563eb", ":"),
        ("cp_existing", "CP nguyên bản", "#9333ea", "-."),
        ("cp_cont_d150_w05_m30", "RX_B40+CP liên tục ★", "#16a34a", "-"),
    ]

    fig, axes = plt.subplots(4, 3, figsize=(13.4, 9.8), sharex="col")
    for ci, (cid, title, (t0, t1)) in enumerate(combos):
        for mid, lbl, col, ls in methods:
            d = load_any_trial(cid, mid, 421)
            if not d:
                continue
            tr = [r for r in d["trace"] if t0 <= r["t"] <= t1]
            if not tr:
                continue
            ts = [r["t"] for r in tr]
            dist = [r["dist"] for r in tr]
            offs = [r["offset"] if r["geom_visible"] else np.nan for r in tr]
            vx = [r["gd_vx"] for r in tr]
            wz = [r["gd_wz"] for r in tr]
            lw = 2.0 if mid == "cp_cont_d150_w05_m30" else 1.4
            axes[0, ci].plot(ts, dist, label=lbl, color=col, ls=ls, lw=lw)
            axes[1, ci].plot(ts, offs, color=col, ls=ls, lw=lw)
            axes[2, ci].plot(ts, vx, color=col, ls=ls, lw=lw)
            axes[3, ci].plot(ts, wz, color=col, ls=ls, lw=lw)
            if mid == "cp_cont_d150_w05_m30":
                axes[2, ci].plot(ts, [min(0.30, max(0.0, r["nav_vx"])) for r in tr], color="#111827", ls=":", lw=0.9, alpha=0.55, label="vx_nav")
                axes[3, ci].plot(ts, [max(-0.20, min(0.20, r["nav_wz"])) for r in tr], color="#111827", ls=":", lw=0.9, alpha=0.55, label="ω_nav")

        axes[0, ci].set_title(title, fontweight="bold")
        axes[0, ci].axhline(1.50, color="#16a34a", ls=":", lw=0.9)
        axes[0, ci].axhline(1.65, color="#9333ea", ls=":", lw=0.9)
        axes[0, ci].axhline(2.00, color="#dc2626", ls="--", lw=0.9)
        axes[0, ci].set_ylim(1.25, 2.25)
        axes[1, ci].axhspan(-0.40, 0.40, color="#22c55e", alpha=0.07)
        axes[1, ci].set_ylim(-0.95, 0.95)
        axes[2, ci].set_ylim(-0.02, 0.34)
        axes[3, ci].set_ylim(-0.23, 0.23)
        axes[3, ci].set_xlabel("Thời gian mô phỏng (s)")

    axes[0, 0].set_ylabel("Khoảng cách d (m)")
    axes[1, 0].set_ylabel("Độ lệch ngang e")
    axes[2, 0].set_ylabel("Vận tốc tiến v_x (m/s)")
    axes[3, 0].set_ylabel("Vận tốc góc ω (rad/s)")
    axes[0, 0].legend(loc="lower left", fontsize=6.7)
    axes[2, 0].legend(loc="lower left", fontsize=6.7)
    axes[3, 0].legend(loc="lower left", fontsize=6.7)

    fig.suptitle("Phân tích chi tiết d, e, v_x và ω qua cua tại C08, C10 và H03 (Gazebo MPPI Omni): giảm tốc sớm kéo khách sát góc, triệt tiêu khuất tường", fontsize=10.3, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig04_timeseries_c08_c10_h03.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig04_timeseries_c08_c10_h03.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


# === FIGURE 5: 4 Brand-new Independent Slow-Turn Holdout Trajectories ===
def plot_fig05_new_holdout():
    arr = np.array(Image.open(MAP_PGM))
    H, W = arr.shape
    res = 0.05
    bg = np.full((H, W, 3), 0.88, dtype=np.float32)
    bg[arr >= 250] = [0.98, 0.98, 0.98]
    bg[arr < 100] = [0.22, 0.26, 0.32]
    extent = [0.0, W * res, 0.0, H * res]

    panels = [
        ("S01_R2_left_slow_022", (73.0, 82.0), (29.5, 48.0), "S01: Trái +75° checkin→B2 (0.22 m/s)"),
        ("S02_HR2_b3_checkin_left_slow_021", (76.5, 86.5), (29.5, 48.0), "S02: Trái +78° B3→checkin (0.21 m/s)"),
        ("S03_HR1_narrow_right_slow_021", (11.0, 26.0), (42.5, 50.0), "S03: Phải hẹp food→bag (0.21 m/s)"),
        ("S04_R6_narrow_left_slow_bias", (11.0, 26.0), (42.5, 50.0), "S04: Trái hẹp bag→food (0.21 m/s)"),
    ]
    styles = [
        ("rx_b40_orig", "RX_B40 gốc", "#dc2626", "--", 1.7),
        ("pred_new", "PRED_NEW", "#2563eb", ":", 1.8),
        ("cp_existing", "CP nguyên bản", "#9333ea", "-.", 1.7),
        ("cp_cont_d150_w05_m30", "RX_B40+CP liên tục ★", "#16a34a", "-", 2.1),
    ]
    fig, axes = plt.subplots(1, 4, figsize=(14.4, 4.2))
    for ax, (cid, xlim, ylim, title) in zip(axes, panels):
        ax.imshow(bg, origin="upper", extent=extent, aspect="equal")
        for mid, lbl, col, ls, lw in styles:
            d = load_any_trial(cid, mid, 421)
            if not d:
                continue
            meta = d.get("metrics", d)
            st = (meta.get("terminal_status") or meta.get("status") or "UNK")[:4]
            wl = meta.get("loss_wall_occ_s", meta.get("loss_wall_occ_time_s", 0.0))
            rx = [r["rx"] for r in d["trace"]]
            ry = [r["ry"] for r in d["trace"]]
            ax.plot(rx, ry, label=f"{lbl} ({st} w={wl:.2f}s)", color=col, ls=ls, lw=lw)
        ax.set_xlim(*xlim); ax.set_ylim(*ylim)
        ax.set_title(title, fontsize=8.8)
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.legend(loc="best", fontsize=6.3)

    fig.suptitle("Tập kiểm chứng Gazebo độc lập mới (4 kịch bản khách đi chậm qua cua trái/phải S01..S04 trên 22_10_c7)", fontsize=10.3, fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig05_new_slow_holdout_trajectories.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, "fig05_new_slow_holdout_trajectories.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def main():
    db_map = {"pred_off": 0.08, "pred_legacy": 0.08, "pred_new": 0.08, "rx_b40_orig": 0.40, "cp_existing": 0.40, "cp_cont_d150_w05_m30": 0.40}

    # 1. Initial A/B/C comparison on C08, C10, H03
    abc_rows = []
    for cid in ("C08_R3_right_slower", "C10_R5_multi_alcove_slower", "H03_HR3_checkin_b3_right_slower"):
        for m in ("rx_b40_orig", "cp_existing", "cp_cont_d150_w05_m30", "pred_new"):
            d = load_any_trial(cid, m, 421)
            if d:
                r = compute_unified_metrics_from_trace(d, m, db_map[m], cid)
                r["cp_active_time_s"] = round(sum(float(x.get("dt", 0.05)) for x in d["trace"] if x.get("cp_active") is True), 3)
                abc_rows.append(r)
    save_csv(os.path.join(RES_DIR, "gazebo_abc_c08_c10_h03.csv"), abc_rows)

    # 2. Full 12 Standard Scenarios (C01..C12, seed 421)
    std_methods = ["pred_off", "pred_legacy", "pred_new", "rx_b40_orig", "cp_cont_d150_w05_m30"]
    std_rows = []
    for c in COMBOS:
        for m in std_methods:
            d = load_any_trial(c.combo_id, m, 421)
            if d:
                std_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m], c.combo_id))
    save_csv(os.path.join(RES_DIR, "gazebo_12_standard_trials.csv"), std_rows)
    common_std = set(c.combo_id for c in COMBOS)
    for m in std_methods:
        common_std &= {r["combo_id"] for r in std_rows if r["config_id"] == m and r["succeeded"]}
    std_agg = aggregate_gazebo_rows(std_rows, common_std)
    save_csv(os.path.join(RES_DIR, "gazebo_12_standard_summary.csv"), std_agg)

    # 3. 3-seed C12
    c12_rows = []
    for m in std_methods:
        for sd in (421, 422, 423):
            d = load_any_trial("C12_R6_narrow_noisy_drop", m, sd)
            if d:
                c12_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m], "C12_R6_narrow_noisy_drop"))
    save_csv(os.path.join(RES_DIR, "gazebo_c12_3seed_trials.csv"), c12_rows)
    c12_agg = aggregate_gazebo_rows(c12_rows, {"C12_R6_narrow_noisy_drop"})
    save_csv(os.path.join(RES_DIR, "gazebo_c12_3seed_summary.csv"), c12_agg)

    # 4. Reference H01..H04 (note H03 is no longer independent!)
    hold_rows = []
    for c in HOLDOUT_COMBOS:
        for m in std_methods:
            d = load_any_trial(c.combo_id, m, 421)
            if d:
                hold_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m], c.combo_id))
    save_csv(os.path.join(RES_DIR, "gazebo_h01_h04_reference_trials.csv"), hold_rows)
    common_hold = set(c.combo_id for c in HOLDOUT_COMBOS)
    for m in std_methods:
        common_hold &= {r["combo_id"] for r in hold_rows if r["config_id"] == m and r["succeeded"]}
    hold_agg = aggregate_gazebo_rows(hold_rows, common_hold)
    save_csv(os.path.join(RES_DIR, "gazebo_h01_h04_reference_summary.csv"), hold_agg)

    # 5. Brand-new Independent Slow-Turn Holdout S01..S04 (4 methods)
    new_methods = ["rx_b40_orig", "cp_existing", "cp_cont_d150_w05_m30", "pred_new"]
    new_rows = []
    for c in NEW_SLOW_COMBOS:
        for m in new_methods:
            d = load_any_trial(c.combo_id, m, 421)
            if d:
                new_rows.append(compute_unified_metrics_from_trace(d, m, db_map[m], c.combo_id))
    save_csv(os.path.join(RES_DIR, "gazebo_s01_s04_independent_trials.csv"), new_rows)
    common_new = set(c.combo_id for c in NEW_SLOW_COMBOS)
    for m in new_methods:
        common_new &= {r["combo_id"] for r in new_rows if r["config_id"] == m and r["succeeded"]}
    new_agg = aggregate_gazebo_rows(new_rows, common_new)
    save_csv(os.path.join(RES_DIR, "gazebo_s01_s04_independent_summary.csv"), new_agg)

    master = {
        "common_standard_succeeded": sorted(common_std),
        "common_h01_h04_succeeded": sorted(common_hold),
        "common_s01_s04_succeeded": sorted(common_new),
        "abc_c08_c10_h03": abc_rows,
        "standard_12_summary": std_agg,
        "c12_3seed_summary": c12_agg,
        "h01_h04_summary": hold_agg,
        "s01_s04_independent_summary": new_agg,
    }
    with open(os.path.join(RES_DIR, "corner_pacing_master_summary.json"), "w", encoding="utf-8") as f:
        json.dump(master, f, indent=2)

    for title, agg in (
        ("12 STANDARD (C01..C12)", std_agg),
        ("3-SEED C12", c12_agg),
        ("REFERENCE H01..H04", hold_agg),
        ("NEW INDEPENDENT SLOW-TURN HOLDOUT S01..S04", new_agg),
    ):
        print(f"\n=== {title} ===")
        for r in agg:
            print(
                f"  {r['config_id']:21s} | {r['n_succeeded']:2d}/{r['n_trials']} ({r['completion_rate_pct']:5.1f}%) | "
                f"wall={r['sum_loss_wall_s']:4.2f}s geom={r['sum_loss_geom_s']:4.2f}s | stop={r['mean_stop_s']:4.2f}s | "
                f"t_com={str(r['mean_time_common_s']):>6s}s | TVv={r['mean_tv_vx_per_s']:.3f} TVw={r['mean_tv_wz_per_s']:.3f} | "
                f"can={r['mean_nav_cancel_s']:5.2f}s rev={r['mean_nav_reverse_s']:4.2f}s | yd={r['mean_yaw_dev_rads']:.4f} | "
                f"p95={r['mean_p95_e']:.3f} max={r['max_e']:.3f} | fail={r['failed']}"
            )

    plot_fig01_laws()
    plot_fig02_2d_screening()
    if std_agg and hold_agg and new_agg:
        plot_fig03_gazebo_bars(std_agg, hold_agg, new_agg)
    plot_fig04_timeseries()
    plot_fig05_new_holdout()
    print("\nAll 5 PDF + PNG figures written to:", FIG_DIR, flush=True)


if __name__ == "__main__":
    main()
