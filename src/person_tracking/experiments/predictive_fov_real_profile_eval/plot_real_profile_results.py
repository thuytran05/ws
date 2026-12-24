#!/usr/bin/env python3
"""Generate 8 publication-quality figures (vector PDF + 300 DPI PNG) for the
supplementary real-robot profile survey (Chapters 4 & 5 of Do an II)."""

import csv
import json
import math
import os
import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.tri as mtri

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RES_DIR = os.path.join(THIS_DIR, "results")
FIG_DIR = os.path.join(THIS_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.labelsize": 9.5,
    "legend.fontsize": 8.0,
    "xtick.labelsize": 8.5,
    "ytick.labelsize": 8.5,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "axes.grid": True,
    "grid.alpha": 0.28,
})


def save_fig(fig, name: str):
    fig.savefig(os.path.join(FIG_DIR, f"{name}.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, f"{name}.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def simplex_to_xy(w1, w2, w3):
    # w1 bottom-left (0,0), w2 bottom-right (1,0), w3 top (0.5, sqrt(3)/2)
    h = math.sqrt(3.0) / 2.0
    x = w2 + 0.5 * w3
    y = h * w3
    return x, y


def draw_ternary_frame(ax):
    h = math.sqrt(3.0) / 2.0
    ax.plot([0, 1, 0.5, 0], [0, 0, h, 0], "k-", lw=1.2)
    for t in np.linspace(0.2, 0.8, 4):
        x1, y1 = simplex_to_xy(1 - t, t, 0)
        x2, y2 = simplex_to_xy(0, t, 1 - t)
        ax.plot([x1, x2], [y1, y2], color="gray", lw=0.45, ls="--", alpha=0.4)
        x1, y1 = simplex_to_xy(1 - t, 0, t)
        x2, y2 = simplex_to_xy(0, 1 - t, t)
        ax.plot([x1, x2], [y1, y2], color="gray", lw=0.45, ls="--", alpha=0.4)
        x1, y1 = simplex_to_xy(t, 1 - t, 0)
        x2, y2 = simplex_to_xy(t, 0, 1 - t)
        ax.plot([x1, x2], [y1, y2], color="gray", lw=0.45, ls="--", alpha=0.4)
    ax.text(-0.04, -0.055, r"$w_1=1$ (Tiến độ)", ha="left", va="top", fontsize=8.5, fontweight="bold")
    ax.text(1.04, -0.055, r"$w_2=1$ (Bám góc)", ha="right", va="top", fontsize=8.5, fontweight="bold")
    ax.text(0.50, h + 0.035, r"$w_3=1$ (Giữ FOV)", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    ax.set_xlim(-0.09, 1.09)
    ax.set_ylim(-0.10, h + 0.10)
    ax.set_aspect("equal")
    ax.axis("off")


def load_csv(name: str):
    with open(os.path.join(RES_DIR, name), "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def load_json(name: str):
    with open(os.path.join(RES_DIR, name), "r", encoding="utf-8") as f:
        return json.load(f)


def plot_fig01_differentiability(p1: dict):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 4.3))

    # Left: Switching trigger fraction vs w3/w2 for omega_max=0.20 vs 0.40
    sw = p1["switching_threshold_analysis"]
    ratios = [0.300, 0.462, 1.000, 1.500, 2.000]
    keys = ["frac_triggered_at_0.300", "frac_triggered_at_0.462", "frac_triggered_at_1.000", "frac_triggered_at_1.500", "frac_triggered_at_2.000"]
    y_real = [100.0 * sw["real_0.30_0.20"][k] for k in keys]
    y_def = [100.0 * sw["default_0.50_0.40"][k] for k in keys]

    ax1.plot(ratios, y_def, "o-", color="#1f77b4", lw=2.0, ms=6, label=r"Mặc định ($\omega_{\max}=0.40$ rad/s)")
    ax1.plot(ratios, y_real, "s-", color="#d62728", lw=2.0, ms=6, label=r"Robot thật ($\omega_{\max}=0.20$ rad/s)")
    ax1.axvline(0.300, color="#7f7f7f", ls=":", lw=1.3, label=r"Hàm cũ $\omega_{\max}=0.20$ ($w_3/w_2=0.30$)")
    ax1.axvline(0.462, color="#ff7f0e", ls="--", lw=1.3, label=r"Ứng viên cũ $(0.05,0.65,0.30)$ ($0.46$)")
    ax1.axvline(0.700, color="#2ca02c", ls="-.", lw=1.3, label=r"Đề xuất cân bằng $(0.15,0.50,0.35)$ ($0.70$)")
    ax1.set_xlabel(r"Tỷ số trọng số $w_3 / w_2$")
    ax1.set_ylabel("Tỷ lệ ca giảm tốc góc so với $\\omega_n$ (%)")
    ax1.set_title("(a) Ngưỡng kích hoạt chuyển ứng viên theo $\\omega_{\\max}$ (1.000 ca offline)")
    ax1.set_ylim(-4, 95)
    ax1.legend(loc="upper left", framealpha=0.92, fontsize=7.6)

    # Right: Breakdown of predictive ticks on DEV_REAL (0.30/0.20)
    d = p1["dev_real_diag"]
    pred = d["pred_ticks"]
    cats = [
        "Đa ứng viên\nhợp lệ (≥2)",
        "Bằng điểm\n(tie $v_y$ khi $J_3=0$)",
        "Có $J_3 > 0$\n(vào vùng mềm)",
        "Khác nhau\ntrên 9 bộ $w$",
        "OLD vs\n(0.10,0.40,0.50)",
        "OLD vs\n(0.05,0.65,0.30)",
        "Chỉ còn 1\nứng viên",
    ]
    vals = [
        100.0 * d["multi_valid_ticks"] / pred,
        100.0 * d["tie_vy_only_ticks"] / pred,
        100.0 * d["j3_nonzero_ticks"] / pred,
        100.0 * d["diff_any_weight_ticks"] / pred,
        100.0 * d["pairwise_disagreement"].get("OLD_REAL_vs_W_10_40_50", {}).get("ticks", 0) / pred,
        100.0 * d["pairwise_disagreement"].get("C_05_65_30_vs_OLD_REAL", {}).get("ticks", 0) / pred,
        100.0 * d["single_valid_ticks"] / pred,
    ]
    colors = ["#4c78a8", "#9ecae9", "#f58518", "#54a24b", "#2ca02c", "#d62728", "#b279a2"]
    y_pos = np.arange(len(cats))
    bars = ax2.barh(y_pos, vals, color=colors, edgecolor="black", lw=0.5)
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(cats, fontsize=8.0)
    ax2.invert_yaxis()
    ax2.set_xlabel("Tỷ lệ trên tổng chu kỳ kích hoạt dự báo FOV (%)")
    ax2.set_title(f"(b) Phân rã {pred:,} chu kỳ dự báo trên DEV_REAL (0.30/0.20)")
    ax2.set_xlim(0, 114)
    for b, v in zip(bars, vals):
        ax2.text(v + 1.2, b.get_y() + b.get_height() / 2, f"{v:.2f}%", va="center", fontsize=8.0)

    fig.tight_layout()
    save_fig(fig, "fig01_differentiability_threshold")


def plot_fig02_simplex_heatmaps(all_dev: list):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 5.2))
    xs, ys, p95s, sws = [], [], [], []
    for r in all_dev:
        w1, w2, w3 = float(r["w1"]), float(r["w2"]), float(r["w3"])
        x, y = simplex_to_xy(w1, w2, w3)
        xs.append(x); ys.append(y)
        p95s.append(float(r["p95_visible_mean_ep"]))
        sws.append(float(r["cand_any_switches_per_min"]))

    tri = mtri.Triangulation(xs, ys)
    markers = [
        ("OLD_EQUIV_REAL (0.435,0.435,0.130)", (0.4348, 0.4348, 0.1304), "D", "#d62728", 55),
        ("Ứng viên cũ (0.05,0.65,0.30)", (0.05, 0.65, 0.30), "^", "#ff7f0e", 60),
        ("Cân bằng DEV (0.15,0.50,0.35)", (0.15, 0.50, 0.35), "*", "#00aa44", 130),
        ("Ưu tiên FOV DEV (0.25,0.40,0.35)", (0.25, 0.40, 0.35), "P", "#1f77b4", 80),
    ]

    for ax, z, cmap, title, cbar_lbl in (
        (ax1, p95s, "viridis_r", "(a) Độ lệch ngang P95 |e| (visible) trên DEV_REAL", "P95 |e| (visible)"),
        (ax2, sws, "magma_r", "(b) Tần suất chuyển mức ứng viên (lần/phút) trên DEV_REAL", "Chuyển mức / phút"),
    ):
        tcf = ax.tricontourf(tri, z, levels=16, cmap=cmap)
        draw_ternary_frame(ax)
        # Iso-ratio dashed line w3/w2 = 0.70 (threshold knee)
        p0 = simplex_to_xy(1.0, 0.0, 0.0)
        p1 = simplex_to_xy(0.0, 1.0 / 1.70, 0.70 / 1.70)
        ax.plot([p0[0], p1[0]], [p0[1], p1[1]], "w--", lw=1.4, alpha=0.95)
        for lbl, (w1, w2, w3), mk, col, sz in markers:
            mx, my = simplex_to_xy(w1, w2, w3)
            ax.scatter([mx], [my], marker=mk, s=sz, c=col, edgecolors="white", linewidths=0.9, zorder=6, label=lbl)
        cbar = fig.colorbar(tcf, ax=ax, fraction=0.042, pad=0.02, shrink=0.82)
        cbar.set_label(cbar_lbl, fontsize=8.5)
        ax.set_title(title, pad=12)

    handles, labels = ax1.get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=2, bbox_to_anchor=(0.50, -0.02), framealpha=0.95, fontsize=8.2)
    fig.tight_layout(rect=[0, 0.07, 1, 1])
    save_fig(fig, "fig02_real_simplex_p95_and_switches")


def plot_fig03_pareto_and_cliff(all_dev: list):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 4.4))

    p95 = np.array([float(r["p95_visible_mean_ep"]) for r in all_dev])
    sw = np.array([float(r["cand_any_switches_per_min"]) for r in all_dev])
    tvw = np.array([float(r["tv_wz_per_s"]) for r in all_dev])
    ratios = np.array([min(3.0, float(r["w3_over_w2"])) if r["w3_over_w2"] != "inf" else 3.0 for r in all_dev])
    pareto = np.array([r.get("is_pareto_all", "False") == "True" for r in all_dev])

    sc = ax1.scatter(p95[~pareto], sw[~pareto], c=ratios[~pareto], cmap="coolwarm", vmin=0.0, vmax=3.0, s=26, alpha=0.55, label="Không Pareto")
    ax1.scatter(p95[pareto], sw[pareto], c=ratios[pareto], cmap="coolwarm", vmin=0.0, vmax=3.0, s=44, edgecolors="black", linewidths=0.7, label="Biên Pareto (DEV)")
    cbar = fig.colorbar(sc, ax=ax1, pad=0.02)
    cbar.set_label(r"$w_3 / w_2$ (kẹp tại 3.0)", fontsize=8.5)

    highlights = [
        ("OLD_EQUIV_REAL", "OLD & 3 ứng viên cũ", (-24, 14), "#d62728", "D"),
        ("R_15_50_35", "(0.15,0.50,0.35)", (-72, 12), "#00aa44", "*"),
        ("R_25_40_35", "(0.25,0.40,0.35)", (-75, -18), "#1f77b4", "P"),
        ("W_00_00_100", "(0,0,1)", (8, -14), "#9467bd", "s"),
    ]
    for cid, txt, offs, col, mk in highlights:
        r = next((x for x in all_dev if x["config_id"] == cid), None)
        if r:
            rx, ry = float(r["p95_visible_mean_ep"]), float(r["cand_any_switches_per_min"])
            ax1.scatter([rx], [ry], marker=mk, s=95 if mk == "*" else 65, c=col, edgecolors="black", lw=0.8, zorder=7)
            ax1.annotate(txt, (rx, ry), xytext=offs, textcoords="offset points", fontsize=7.8,
                         fontweight="bold", color=col, arrowprops=dict(arrowstyle="->", color=col, lw=0.8))
    ax1.set_xlabel("Độ lệch ngang P95 |e| (visible) — nhỏ hơn tốt hơn")
    ax1.set_ylabel("Chuyển mức ứng viên (lần/phút) — nhỏ hơn mượt hơn")
    ax1.set_title("(a) Đánh đổi Pareto giữa giữ FOV và dao động chuyển mức")
    ax1.legend(loc="lower left", fontsize=7.8)

    # Right: 1D transition cliff vs w3/w2
    pts = [(float(r["w3_over_w2"]), float(r["p95_visible_mean_ep"]), float(r["cand_any_switches_per_min"]))
           for r in all_dev if r["w3_over_w2"] != "inf" and float(r["w3_over_w2"]) <= 2.5 and float(r["w3"]) > 0]
    pts.sort(key=lambda x: x[0])
    xr = [p[0] for p in pts]
    yp = [p[1] for p in pts]
    ysw = [p[2] for p in pts]

    ax2b = ax2.twinx()
    l1, = ax2.plot(xr, yp, "o-", color="#1f77b4", ms=3.5, lw=1.5, label="P95 |e| (trục trái)")
    l2, = ax2b.plot(xr, ysw, "s-", color="#d62728", ms=3.2, lw=1.4, alpha=0.85, label="Chuyển mức/phút (trục phải)")
    ax2.axvspan(0.0, 0.65, color="#e0e0e0", alpha=0.35, label="Vùng bão hòa (trùng hàm cũ)")
    ax2.axvspan(0.68, 0.90, color="#c7e9c0", alpha=0.35, label="Vùng chuyển tiếp gắt [0.68, 0.90]")
    ax2.set_xlabel(r"Tỷ số trọng số $w_3 / w_2$")
    ax2.set_ylabel("P95 |e| (visible)", color="#1f77b4")
    ax2b.set_ylabel("Chuyển mức ứng viên / phút", color="#d62728")
    ax2.set_title("(b) Ngưỡng chuyển tiếp theo $w_3/w_2$ trên robot thật (0.30/0.20)")
    lines = [l1, l2]
    ax2.legend(lines, [l.get_label() for l in lines], loc="center right", fontsize=8.0)

    fig.tight_layout()
    save_fig(fig, "fig03_real_pareto_and_cliff")


def plot_fig04_loss_taxonomy(test_rows: list):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 4.3))
    cids = ["PRED_OFF", "OLD_EQUIV_REAL", "CAND_05_65_30", "DEV_BAL_R_15_50_35", "DEV_FOV_R_25_40_35", "ONLY_W2_0_100_0", "ONLY_W3_0_0_100"]
    lbls = ["PRED\nOFF", "OLD &\nLEGACY", "CAND\n05/65/30", "DEV_BAL\n15/50/35", "DEV_FOV\n25/40/35", "ONLY\nW2", "ONLY\nW3"]
    sel = [next(r for r in test_rows if r["config_id"] == c) for c in cids]

    x = np.arange(len(sel))
    geom = np.array([float(r["geom_fov_loss_time_s"]) for r in sel])
    depth = np.array([float(r["depth_loss_time_s"]) for r in sel])
    wall = np.array([float(r["wall_occ_time_s"]) for r in sel])
    drop = np.array([float(r["frame_drop_time_s"]) for r in sel])
    inv = np.array([float(r["invalid_obs_time_s"]) for r in sel])

    ax1.bar(x, wall, color="#d62728", label="Che khuất tường (wall_occ)")
    ax1.bar(x, geom, bottom=wall, color="#ff7f0e", label="Ngoài FOV hình học (geom_fov)")
    ax1.bar(x, depth, bottom=wall + geom, color="#9467bd", label="Ngoài tầm depth (depth_range)")
    ax1.bar(x, drop, bottom=wall + geom + depth, color="#1f77b4", alpha=0.8, label="Rơi khung hình (frame_drop 2.5%)")
    ax1.bar(x, inv, bottom=wall + geom + depth + drop, color="#8c564b", alpha=0.8, label="Depth/pose lỗi (invalid_obs 1.5%)")
    for xi, wv in zip(x, wall):
        if wv > 0.001:
            ax1.text(xi, wv + 0.02, f"{wv:.3f}s", ha="center", va="bottom", fontsize=7.5, color="#b30000", fontweight="bold")
    ax1.set_xticks(x)
    ax1.set_xticklabels(lbls, fontsize=7.8)
    ax1.set_ylabel("Thời gian mất quan sát TB / lượt (s)")
    ax1.set_title("(a) Phân tách 5 nguyên nhân mất quan sát trên TEST_REAL")
    ax1.legend(loc="upper right", fontsize=7.2, ncol=1)
    ax1.set_ylim(0, 2.25)

    # Right: Comparison of 3 P95 aggregation definitions
    w = 0.25
    p95_ep = [float(r["p95_visible_mean_ep"]) for r in sel]
    p95_pl = [float(r["p95_visible_pooled"]) for r in sel]
    p95_c2 = [float(r["p95_all_capped2_mean_ep"]) for r in sel]
    ax2.bar(x - w, p95_ep, w, color="#2ca02c", label="P95 visible (TB theo lượt)")
    ax2.bar(x, p95_pl, w, color="#1f77b4", label="P95 visible (gộp toàn mẫu)")
    ax2.bar(x + w, p95_c2, w, color="#ff7f0e", label="P95 tất cả (kẹp 2.0 khi mất)")
    ax2.set_xticks(x)
    ax2.set_xticklabels(lbls, fontsize=7.8)
    ax2.set_ylabel("Độ lệch ngang P95 |e|")
    ax2.set_title("(b) So sánh 3 cách tổng hợp P95 trên TEST_REAL")
    ax2.set_ylim(0, 0.80)
    ax2.legend(loc="upper left", fontsize=7.6)

    fig.tight_layout()
    save_fig(fig, "fig04_loss_cause_breakdown")


def plot_fig05_test_comparison(test_rows: list):
    cids = ["PRED_OFF", "OLD_EQUIV_REAL", "CAND_05_65_30", "DEV_BAL_R_15_50_35", "DEV_FOV_R_25_40_35", "ONLY_W2_0_100_0", "ONLY_W3_0_0_100"]
    lbls = ["PRED\nOFF", "OLD &\nLEGACY", "CAND\n05/65/30", "DEV_BAL\n15/50/35", "DEV_FOV\n25/40/35", "ONLY\nW2", "ONLY\nW3"]
    sel = [next(r for r in test_rows if r["config_id"] == c) for c in cids]
    colors = ["#7f7f7f", "#d62728", "#ff7f0e", "#2ca02c", "#1f77b4", "#8c564b", "#9467bd"]

    fig, axes = plt.subplots(2, 2, figsize=(11.2, 6.8))
    specs = [
        (axes[0, 0], "p95_visible_mean_ep", "P95 |e| (visible)", "(a) Độ lệch ngang P95 |e|", "{:.3f}"),
        (axes[0, 1], "stop_time_s", "Thời gian dừng TB (s)", "(b) Thời gian dừng toàn phần TB / lượt", "{:.2f}s"),
        (axes[1, 0], "mean_yaw_dev_rads", "Sai lệch góc TB (rad/s)", "(c) Sai lệch vận tốc góc |ω - ω_n|", "{:.4f}"),
        (axes[1, 1], "cand_any_switches_per_min", "Chuyển mức / phút", "(d) Tần suất chuyển mức ứng viên", "{:.1f}"),
    ]
    x = np.arange(len(sel))
    for ax, key, ylabel, title, fmt in specs:
        vals = [float(r[key]) for r in sel]
        bars = ax.bar(x, vals, color=colors, edgecolor="black", lw=0.5)
        ax.set_xticks(x)
        ax.set_xticklabels(lbls, fontsize=7.8)
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ymax = max(vals) * 1.22 if max(vals) > 0 else 1.0
        ax.set_ylim(0, ymax)
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, v + ymax * 0.025, fmt.format(v), ha="center", va="bottom", fontsize=7.6)

    fig.tight_layout()
    save_fig(fig, "fig05_test_real_comparison")


def plot_fig06_timeseries_2d(traces: dict):
    fig, axes = plt.subplots(2, 2, figsize=(11.4, 6.4), sharex="col")
    sc_list = [
        ("rtest_01_sturn_bag_food", "Chữ S 175° (baggage → food_court, 22_10_c7)"),
        ("rtest_07_corridor_left_combo", "Hành lang rẽ trái 90° + lắc ngang (corridor_turns)"),
    ]
    styles = [
        ("PRED_OFF", "PRED_OFF", "#7f7f7f", ":", 1.3),
        ("OLD_EQUIV_REAL", "OLD_EQUIV (0.435,0.435,0.130)", "#d62728", "-", 1.5),
        ("DEV_BAL_R_15_50_35", "DEV_BAL (0.15,0.50,0.35)", "#2ca02c", "-", 1.6),
        ("DEV_FOV_R_25_40_35", "DEV_FOV (0.25,0.40,0.35)", "#1f77b4", "--", 1.6),
    ]
    for col, (sid, stitle) in enumerate(sc_list):
        sc_tr = traces[sid]
        ax_e = axes[0, col]
        ax_d = axes[1, col]
        for cid, lbl, color, ls, lw in styles:
            if cid not in sc_tr:
                continue
            tr = sc_tr[cid]
            t = [p["t"] for p in tr]
            e = [abs(p["gt_offset"]) for p in tr]
            d = [p["gt_dist"] for p in tr]
            ax_e.plot(t, e, color=color, ls=ls, lw=lw, label=lbl, alpha=0.92)
            ax_d.plot(t, d, color=color, ls=ls, lw=lw, label=lbl, alpha=0.92)
        ax_e.axhline(0.55, color="#ff7f0e", ls=":", lw=1.0, label="Vùng mềm 0.55" if col == 0 else None)
        ax_e.axhline(0.88, color="black", ls="--", lw=1.0, label="Ngưỡng dự báo 0.88" if col == 0 else None)
        ax_e.set_ylim(0, 1.05)
        ax_e.set_ylabel("|e(t)| (chuẩn hóa)")
        ax_e.set_title(stitle)

        ax_d.axhline(2.0, color="#ff7f0e", ls=":", lw=1.0, label="Giảm tốc 2.0 m" if col == 0 else None)
        ax_d.axhline(2.5, color="#d62728", ls="--", lw=1.0, label="Dừng 2.5 m" if col == 0 else None)
        ax_d.set_ylim(0.8, 2.7)
        ax_d.set_ylabel("Khoảng cách d(t) (m)")
        ax_d.set_xlabel("Thời gian mô phỏng (s)")

    axes[0, 0].legend(loc="upper right", fontsize=7.2, ncol=2)
    axes[1, 0].legend(loc="lower right", fontsize=7.2, ncol=2)
    fig.tight_layout()
    save_fig(fig, "fig06_timeseries_offset_dist_2d")


def plot_fig07_velocity_oscillation(traces: dict, test_rows: list):
    fig, axes = plt.subplots(2, 2, figsize=(11.4, 6.4))
    sc_tr = traces["rtest_07_corridor_left_combo"]

    # Top-left: vx before/after Guard
    tr_bal = sc_tr["DEV_BAL_R_15_50_35"]
    tr_old = sc_tr["OLD_EQUIV_REAL"]
    tr_fov = sc_tr["DEV_FOV_R_25_40_35"]
    t_b = [p["t"] for p in tr_bal]
    axes[0, 0].plot(t_b, [p["nav_vx"] for p in tr_bal], color="#7f7f7f", ls="--", lw=1.2, label="Nav2 kẹp $v_x$")
    axes[0, 0].plot([p["t"] for p in tr_old], [p["out_vx"] for p in tr_old], color="#d62728", lw=1.3, label="OLD_EQUIV $v_x$")
    axes[0, 0].plot(t_b, [p["out_vx"] for p in tr_bal], color="#2ca02c", lw=1.4, label="DEV_BAL $v_x$")
    axes[0, 0].set_ylabel("Vận tốc tiến $v_x$ (m/s)")
    axes[0, 0].set_xlabel("Thời gian (s)")
    axes[0, 0].set_title("(a) Vận tốc tiến trước/sau Guard (rtest_07)")
    axes[0, 0].legend(loc="lower right", fontsize=7.6)

    # Top-right: wz before/after Guard showing discrete switching oscillation
    axes[0, 1].plot(t_b, [p["nav_wz"] for p in tr_bal], color="#7f7f7f", ls="--", lw=1.2, label="Nav2 kẹp $\\omega_z$")
    axes[0, 1].plot([p["t"] for p in tr_old], [p["out_wz"] for p in tr_old], color="#d62728", lw=1.2, alpha=0.85, label="OLD_EQUIV $\\omega_z$")
    axes[0, 1].plot(t_b, [p["out_wz"] for p in tr_bal], color="#2ca02c", lw=1.3, alpha=0.9, label="DEV_BAL $\\omega_z$")
    axes[0, 1].plot([p["t"] for p in tr_fov], [p["out_wz"] for p in tr_fov], color="#1f77b4", lw=1.1, alpha=0.8, label="DEV_FOV $\\omega_z$")
    axes[0, 1].set_ylabel("Vận tốc góc $\\omega_z$ (rad/s)")
    axes[0, 1].set_xlabel("Thời gian (s)")
    axes[0, 1].set_title("(b) Dao động chuyển mức $\\omega_z$ quanh góc cua (rtest_07)")
    axes[0, 1].legend(loc="lower left", fontsize=7.4)

    # Bottom-left: TV(wz)/s vs TV(vx)/s across TEST_REAL configs
    cids = ["PRED_OFF", "OLD_EQUIV_REAL", "DEV_BAL_R_15_50_35", "DEV_FOV_R_25_40_35", "ONLY_W2_0_100_0", "ONLY_W3_0_0_100"]
    lbls = ["PRED\nOFF", "OLD\nEQUIV", "DEV_BAL\n15/50/35", "DEV_FOV\n25/40/35", "ONLY\nW2", "ONLY\nW3"]
    sel = [next(r for r in test_rows if r["config_id"] == c) for c in cids]
    x = np.arange(len(sel))
    w = 0.36
    axes[1, 0].bar(x - w / 2, [float(r["tv_vx_per_s"]) for r in sel], w, color="#4c78a8", label=r"$\mathrm{TV}(v_x)/s$ (m/s²)")
    axes[1, 0].bar(x + w / 2, [float(r["tv_wz_per_s"]) for r in sel], w, color="#e45756", label=r"$\mathrm{TV}(\omega_z)/s$ (rad/s²)")
    axes[1, 0].set_xticks(x)
    axes[1, 0].set_xticklabels(lbls, fontsize=7.8)
    axes[1, 0].set_ylabel("Tổng biến thiên chuẩn hóa theo giây")
    axes[1, 0].set_ylim(0, 0.68)
    axes[1, 0].set_title("(c) Tổng biến thiên vận tốc trên TEST_REAL")
    axes[1, 0].legend(loc="upper right", ncol=2, fontsize=7.6)

    # Bottom-right: Step-to-step |dwz| empirical CDF (rtest_07)
    for cid, lbl, col in (
        ("PRED_OFF", "PRED_OFF", "#7f7f7f"),
        ("OLD_EQUIV_REAL", "OLD_EQUIV", "#d62728"),
        ("DEV_BAL_R_15_50_35", "DEV_BAL (0.15,0.50,0.35)", "#2ca02c"),
        ("DEV_FOV_R_25_40_35", "DEV_FOV (0.25,0.40,0.35)", "#1f77b4"),
    ):
        tr = sc_tr[cid]
        dw = np.sort([abs(tr[i]["out_wz"] - tr[i - 1]["out_wz"]) for i in range(1, len(tr))])
        cdf = np.arange(1, len(dw) + 1) / len(dw)
        axes[1, 1].plot(dw, cdf, lw=1.6, color=col, label=lbl)
    axes[1, 1].set_xlabel(r"Bước nhảy $|\Delta \omega_z|$ giữa 2 chu kỳ 50 ms (rad/s)")
    axes[1, 1].set_ylabel("Xác suất tích lũy (CDF)")
    axes[1, 1].set_title("(d) Phân phối bước nhảy $|\\Delta \\omega_z|$ (rtest_07)")
    axes[1, 1].set_xlim(0, 0.22)
    axes[1, 1].legend(loc="lower right", fontsize=7.6)

    fig.tight_layout()
    save_fig(fig, "fig07_velocity_oscillation_2d")


def plot_fig08_gazebo_ablation(gz_sum: dict, gz_tr: dict):
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.1))
    styles = [
        ("GZ_PRED_OFF", "PRED_OFF (trim liên tục)", "#7f7f7f", ":", 1.5),
        ("GZ_PRED_LEGACY", "PRED_LEGACY (hàm cũ)", "#d62728", "-", 1.6),
        ("GZ_NORM_15_50_35", "NORM (0.15,0.50,0.35)", "#2ca02c", "-", 1.7),
        ("GZ_NORM_25_40_35", "NORM (0.25,0.40,0.35)", "#1f77b4", "--", 1.7),
    ]

    # Panel 1: |offset(t)| in real Gazebo
    ax1 = axes[0]
    for mode, lbl, col, ls, lw in styles:
        tr = gz_tr[mode]
        ax1.plot([p["t"] for p in tr], [abs(p["offset"]) for p in tr], color=col, ls=ls, lw=lw, label=lbl)
    ax1.axhline(0.55, color="#ff7f0e", ls=":", lw=1.0, label="Vùng mềm 0.55")
    ax1.axhline(0.88, color="black", ls="--", lw=1.0, label="Ngưỡng 0.88")
    ax1.set_xlabel("Thời gian mô phỏng Gazebo (s)")
    ax1.set_ylabel("|e(t)| (camera sau)")
    ax1.set_title("(a) Độ lệch ngang |e(t)| trong Gazebo MPPI Omni")
    ax1.set_ylim(0, 1.12)
    ax1.legend(loc="upper left", ncol=2, fontsize=6.6)

    # Panel 2: Guarded wz(t) in real Gazebo
    ax2 = axes[1]
    for mode, lbl, col, ls, lw in styles:
        tr = gz_tr[mode]
        ax2.plot([p["t"] for p in tr], [p["gd_wz"] for p in tr], color=col, ls=ls, lw=lw * 0.9, label=lbl, alpha=0.9)
    ax2.set_xlabel("Thời gian mô phỏng Gazebo (s)")
    ax2.set_ylabel("Vận tốc góc đầu ra Guard $\\omega_z$ (rad/s)")
    ax2.set_title("(b) Đầu ra $\\omega_z$ của VelocityGuard trên Gazebo")
    ax2.set_ylim(-0.23, 0.23)

    # Panel 3: Summary metrics bar chart
    ax3 = axes[2]
    trials = gz_sum["trials"]
    lbls = ["PRED\nOFF", "PRED\nLEGACY", "NORM\n15/50/35", "NORM\n25/40/35"]
    x = np.arange(len(trials))
    w = 0.28
    p95v = [t["p95_abs_offset_visible"] for t in trials]
    maxv = [t["max_abs_offset_visible"] for t in trials]
    tvw = [t["tv_wz_per_s"] for t in trials]
    b1 = ax3.bar(x - w, p95v, w, color="#1f77b4", label="P95 |e|")
    b2 = ax3.bar(x, maxv, w, color="#ff7f0e", label="Max |e|")
    b3 = ax3.bar(x + w, tvw, w, color="#d62728", label="TV(ωz)/s")
    for bars in (b1, b2, b3):
        for b in bars:
            v = b.get_height()
            ax3.text(b.get_x() + b.get_width() / 2, v + 0.015, f"{v:.2f}", ha="center", va="bottom", fontsize=7.0)
    ax3.set_xticks(x)
    ax3.set_xticklabels(lbls, fontsize=7.8)
    ax3.set_ylabel("Giá trị chỉ tiêu")
    ax3.set_title("(c) Đối chứng 4 chế độ Gazebo (cả 4 SUCCEEDED)")
    ax3.set_ylim(0, 0.98)
    ax3.legend(loc="upper right", fontsize=7.4)

    fig.tight_layout()
    save_fig(fig, "fig08_gazebo_mppi_ablation")


def main():
    p1 = load_json("phase1_differentiability.json")
    all_dev = load_csv("phase3_dev_all_configs.csv")
    test_rows = load_csv("phase4_test_real_summary.csv")
    traces = load_json("phase4_test_traces.json")
    gz_sum = load_json("phase5_gazebo_ablation.json")
    gz_tr = load_json("phase5_gazebo_traces.json")

    plot_fig01_differentiability(p1)
    plot_fig02_simplex_heatmaps(all_dev)
    plot_fig03_pareto_and_cliff(all_dev)
    plot_fig04_loss_taxonomy(test_rows)
    plot_fig05_test_comparison(test_rows)
    plot_fig06_timeseries_2d(traces)
    plot_fig07_velocity_oscillation(traces, test_rows)
    plot_fig08_gazebo_ablation(gz_sum, gz_tr)
    print("Generated 8 figures (PDF + PNG) in", FIG_DIR)


if __name__ == "__main__":
    main()
