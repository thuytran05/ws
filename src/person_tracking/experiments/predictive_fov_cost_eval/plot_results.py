#!/usr/bin/env python3
"""Generate publication-ready vector PDF + PNG figures for Chapter 4 of Đồ án II
from the predictive FOV cost weight experiment results."""

import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.tri as mtri
import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.abspath(os.path.join(THIS_DIR, "..", ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from cost_eval_core import OccupancyGridMap, compute_old_equivalent_weights, run_closed_loop_episode
from run_experiments import build_test_scenarios, make_profile_limits

RESULTS_DIR = os.path.join(THIS_DIR, "results")
FIG_DIR = os.path.join(THIS_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

plt.rcParams.update({
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.labelsize": 9.5,
    "legend.fontsize": 8.0,
    "xtick.labelsize": 8.5,
    "ytick.labelsize": 8.5,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})


def bary_to_xy(w1, w2, w3):
    """Map barycentric (w1, w2, w3) to 2D equilateral triangle:
    w1=(1,0,0) at bottom-left (0,0), w2=(0,1,0) at bottom-right (1,0), w3=(0,0,1) at top (0.5, sqrt(3)/2)."""
    x = w2 + 0.5 * w3
    y = (math.sqrt(3.0) / 2.0) * w3
    return x, y


def draw_ternary_frame(ax, title: str):
    h = math.sqrt(3.0) / 2.0
    ax.plot([0, 1, 0.5, 0], [0, 0, h, 0], color="#222222", lw=1.4, zorder=5)
    for k in range(2, 10, 2):
        t = k / 10.0
        # constant w3 = t
        ax.plot([0.5 * t, 1.0 - 0.5 * t], [h * t, h * t], color="#cccccc", lw=0.6, ls="--", zorder=1)
        # constant w1 = t
        x1, y1 = bary_to_xy(t, 1 - t, 0)
        x2, y2 = bary_to_xy(t, 0, 1 - t)
        ax.plot([x1, x2], [y1, y2], color="#cccccc", lw=0.6, ls="--", zorder=1)
        # constant w2 = t
        x1, y1 = bary_to_xy(1 - t, t, 0)
        x2, y2 = bary_to_xy(0, t, 1 - t)
        ax.plot([x1, x2], [y1, y2], color="#cccccc", lw=0.6, ls="--", zorder=1)

    ax.text(-0.04, -0.06, "w1 = 1\n(Vận tốc tiến)", ha="center", va="top", fontsize=8.8, fontweight="bold")
    ax.text(1.04, -0.06, "w2 = 1\n(Bám góc Nav2)", ha="center", va="top", fontsize=8.8, fontweight="bold")
    ax.text(0.50, h + 0.04, "w3 = 1 (Giữ tâm FOV)", ha="center", va="bottom", fontsize=8.8, fontweight="bold")
    ax.set_xlim(-0.14, 1.14)
    ax.set_ylim(-0.14, h + 0.12)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(title, pad=8, fontweight="bold")


def save_fig(fig, stem: str):
    fig.savefig(os.path.join(FIG_DIR, f"{stem}.pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG_DIR, f"{stem}.png"), dpi=170, bbox_inches="tight")
    plt.close(fig)


def main():
    with open(os.path.join(RESULTS_DIR, "master_summary.json"), encoding="utf-8") as f:
        ms = json.load(f)
    with open(os.path.join(RESULTS_DIR, "phase_c_dev_stage1_67.csv"), encoding="utf-8") as f:
        s1 = list(csv.DictReader(f))
    with open(os.path.join(RESULTS_DIR, "phase_c_dev_stage2_refine.csv"), encoding="utf-8") as f:
        s2 = list(csv.DictReader(f))
    with open(os.path.join(RESULTS_DIR, "phase_b_offline_67.csv"), encoding="utf-8") as f:
        pb = list(csv.DictReader(f))
    with open(os.path.join(RESULTS_DIR, "phase_d_traces.json"), encoding="utf-8") as f:
        traces = json.load(f)
    with open(os.path.join(RESULTS_DIR, "phase_e_latency_raw.json"), encoding="utf-8") as f:
        lat_raw = json.load(f)
    with open(os.path.join(RESULTS_DIR, "phase_e_ros2_node_bench.json"), encoding="utf-8") as f:
        ros_bench = json.load(f)

    simplex_rows = [r for r in s1 if r["tag"] == "simplex"]
    old_row = next(r for r in s1 if r["config_id"] == "OLD_EQUIV")
    sel = ms["phase_c_selected"]
    w_prop = (sel["w1"], sel["w2"], sel["w3"])
    w_old = (float(old_row["w1"]), float(old_row["w2"]), float(old_row["w3"]))

    xs = np.array([bary_to_xy(float(r["w1"]), float(r["w2"]), float(r["w3"]))[0] for r in simplex_rows])
    ys = np.array([bary_to_xy(float(r["w1"]), float(r["w2"]), float(r["w3"]))[1] for r in simplex_rows])
    tri = mtri.Triangulation(xs, ys)
    xo, yo = bary_to_xy(*w_old)
    xp, yp = bary_to_xy(*w_prop)

    # ------------------------------------------------------------------
    # Fig 1: Simplex 66 configurations + Stage 2 refinement + OLD_EQUIV + PROPOSED
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(6.4, 5.6))
    draw_ternary_frame(ax, "Lưới khảo sát 66 cấu hình trọng số (bước 0.1) và vùng tinh lọc (bước 0.05)")
    ax.scatter(xs, ys, s=26, color="#4a7ab5", alpha=0.85, zorder=6, label="66 cấu hình Giai đoạn 1 (bước 0.1)")
    xs2 = [bary_to_xy(float(r["w1"]), float(r["w2"]), float(r["w3"]))[0] for r in s2]
    ys2 = [bary_to_xy(float(r["w1"]), float(r["w2"]), float(r["w3"]))[1] for r in s2]
    ax.scatter(xs2, ys2, s=22, marker="D", color="#2ca02c", alpha=0.85, zorder=7, label=f"{len(s2)} cấu hình tinh lọc Giai đoạn 2 (bước 0.05)")
    # Equal-ratio line w3/w2 = 0.4615 (from w1=1 to (0, 1/1.4615, 0.4615/1.4615))
    x_eq_end, y_eq_end = bary_to_xy(0.0, 1.0 / 1.4615, 0.4615 / 1.4615)
    ax.plot([0.0, x_eq_end], [0.0, y_eq_end], color="#ff7f0e", ls="-.", lw=1.3, zorder=6, label="Đường đẳng tỷ số w3/w2 ≈ 0.46")
    ax.scatter([xo], [yo], s=110, marker="X", color="#d62728", edgecolor="black", lw=0.8, zorder=9, label=f"Cũ quy đổi ({w_old[0]:.2f}, {w_old[1]:.2f}, {w_old[2]:.2f})")
    ax.scatter([xp], [yp], s=130, marker="*", color="#ffbf00", edgecolor="black", lw=0.8, zorder=10, label=f"Đề xuất ({w_prop[0]:.2f}, {w_prop[1]:.2f}, {w_prop[2]:.2f})")
    ax.legend(loc="upper center", frameon=True, bbox_to_anchor=(0.50, -0.06), ncol=2, fontsize=7.6)
    save_fig(fig, "fig01_simplex_grid_66")

    # ------------------------------------------------------------------
    # Fig 2: Ternary heatmap — P95 |e| (FOV centering margin on DEV)
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(6.6, 5.6))
    draw_ternary_frame(ax, "Độ lệch ngang P95 |e| trên tập DEV (66 cấu hình; FOV retention = 100%)")
    z_p95 = np.array([float(r["mean_p95_abs_offset"]) for r in simplex_rows])
    cf = ax.tricontourf(tri, z_p95, levels=16, cmap="viridis_r", zorder=2)
    ax.scatter(xs, ys, s=12, color="white", edgecolor="#333333", lw=0.4, zorder=6)
    ax.scatter([xo], [yo], s=100, marker="X", color="#d62728", edgecolor="white", lw=0.9, zorder=9, label="Cũ quy đổi")
    ax.scatter([xp], [yp], s=130, marker="*", color="#ffbf00", edgecolor="black", lw=0.8, zorder=10, label="Đề xuất (0.05, 0.65, 0.30)")
    cbar = fig.colorbar(cf, ax=ax, shrink=0.78, pad=0.02)
    cbar.set_label("Độ lệch ngang P95 |e| (chuẩn hóa FOV)")
    ax.legend(loc="upper center", frameon=True, bbox_to_anchor=(0.50, -0.06), ncol=2, fontsize=8.0)
    save_fig(fig, "fig02_ternary_fov_p95_offset")

    # ------------------------------------------------------------------
    # Fig 3: Ternary heatmap — Mean completion time on DEV (s)
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(6.6, 5.6))
    draw_ternary_frame(ax, "Thời gian hoàn thành trung bình trên tập DEV (tỷ lệ hoàn thành = 100%)")
    z_time = np.array([float(r["mean_completion_time_succ_s"]) for r in simplex_rows])
    cf = ax.tricontourf(tri, z_time, levels=16, cmap="coolwarm", zorder=2)
    ax.scatter(xs, ys, s=12, color="white", edgecolor="#333333", lw=0.4, zorder=6)
    ax.scatter([xo], [yo], s=100, marker="X", color="#d62728", edgecolor="white", lw=0.9, zorder=9, label="Cũ quy đổi")
    ax.scatter([xp], [yp], s=130, marker="*", color="#ffbf00", edgecolor="black", lw=0.8, zorder=10, label="Đề xuất (0.05, 0.65, 0.30)")
    cbar = fig.colorbar(cf, ax=ax, shrink=0.78, pad=0.02)
    cbar.set_label("Thời gian hoàn thành trung bình (s)")
    ax.legend(loc="upper center", frameon=True, bbox_to_anchor=(0.50, -0.06), ncol=2, fontsize=8.0)
    save_fig(fig, "fig03_ternary_nav_time")

    # ------------------------------------------------------------------
    # Fig 4: Ternary heatmap — Mean yaw deviation from Nav2 (rad/s)
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(6.6, 5.6))
    draw_ternary_frame(ax, "Sai lệch vận tốc góc trung bình |ω - ω_n| so với Nav2 trên tập DEV")
    z_yaw = np.array([float(r["mean_yaw_dev_rads"]) for r in simplex_rows])
    cf = ax.tricontourf(tri, z_yaw, levels=16, cmap="magma_r", zorder=2)
    ax.scatter(xs, ys, s=12, color="white", edgecolor="#333333", lw=0.4, zorder=6)
    ax.scatter([xo], [yo], s=100, marker="X", color="#00d9ff", edgecolor="black", lw=0.8, zorder=9, label="Cũ quy đổi")
    ax.scatter([xp], [yp], s=130, marker="*", color="#ffbf00", edgecolor="black", lw=0.8, zorder=10, label="Đề xuất (0.05, 0.65, 0.30)")
    cbar = fig.colorbar(cf, ax=ax, shrink=0.78, pad=0.02)
    cbar.set_label("Sai lệch vận tốc góc trung bình (rad/s)")
    ax.legend(loc="upper center", frameon=True, bbox_to_anchor=(0.50, -0.06), ncol=2, fontsize=8.0)
    save_fig(fig, "fig04_ternary_yaw_deviation")

    # ------------------------------------------------------------------
    # Fig 5: Pareto frontier (Panel A: DEV closed-loop, Panel B: Offline 1,000 cases)
    # ------------------------------------------------------------------
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.6, 4.6))
    all_dev = s1 + s2
    px_dev = np.array([float(r["mean_yaw_dev_rads"]) for r in all_dev])
    py_dev = np.array([float(r["mean_p95_abs_offset"]) for r in all_dev])
    pc_dev = np.array([float(r["mean_completion_time_succ_s"]) for r in all_dev])
    sc1 = ax1.scatter(px_dev, py_dev, c=pc_dev, cmap="viridis", s=28, alpha=0.85, zorder=3)
    # 2D Pareto frontier for (yaw_dev, p95_e)
    pts2d = sorted(zip(px_dev, py_dev))
    pf_x, pf_y = [], []
    best_y = float("inf")
    for xv, yv in pts2d:
        if yv < best_y - 1e-6:
            pf_x.append(xv)
            pf_y.append(yv)
            best_y = yv
    ax1.plot(pf_x, pf_y, color="#d62728", ls="--", lw=1.4, zorder=4, label="Biên Pareto 2D")
    ax1.scatter([float(old_row["mean_yaw_dev_rads"])], [float(old_row["mean_p95_abs_offset"])],
                s=110, marker="X", color="#d62728", edgecolor="black", zorder=7, label="Cũ quy đổi (0.30, 0.61, 0.09)")
    ax1.scatter([sel["mean_yaw_dev_rads"]], [sel["mean_p95_abs_offset"]],
                s=140, marker="*", color="#ffbf00", edgecolor="black", zorder=8, label="Đề xuất (0.05, 0.65, 0.30)")
    cbar1 = fig.colorbar(sc1, ax=ax1, pad=0.02)
    cbar1.set_label("Thời gian hoàn thành TB (s)")
    ax1.set_xlabel("Sai lệch vận tốc góc TB |ω - ω_n| (rad/s)")
    ax1.set_ylabel("Độ lệch ngang P95 |e| (chuẩn hóa FOV)")
    ax1.set_title("(A) Biên Pareto vòng kín trên tập DEV (102 cấu hình)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right")

    pb_yaw = np.array([float(r["mean_yaw_dev_rads"]) for r in pb])
    pb_off = np.array([float(r["mean_pred_max_off"]) for r in pb])
    pb_old = next(r for r in pb if r["config_id"] == "OLD_EQUIV")
    pb_w1 = next(r for r in pb if r["config_id"] == "W_100_00_00")
    pb_w3 = next(r for r in pb if r["config_id"] == "W_00_00_100")
    ax2.scatter(pb_yaw, pb_off, s=26, color="#4a7ab5", alpha=0.8, zorder=3, label="66 cấu hình simplex")
    pts_off = sorted(zip(pb_yaw, pb_off))
    po_x, po_y = [], []
    by = float("inf")
    for xv, yv in pts_off:
        if yv < by - 1e-6:
            po_x.append(xv)
            po_y.append(yv)
            by = yv
    ax2.plot(po_x, po_y, color="#d62728", ls="--", lw=1.4, zorder=4, label="Biên Pareto offline")
    ax2.scatter([float(pb_old["mean_yaw_dev_rads"])], [float(pb_old["mean_pred_max_off"])],
                s=110, marker="X", color="#d62728", edgecolor="black", zorder=7, label="Cũ quy đổi")
    ax2.scatter([float(pb_w1["mean_yaw_dev_rads"])], [float(pb_w1["mean_pred_max_off"])],
                s=70, marker="^", color="#9467bd", edgecolor="black", zorder=6, label="w=(1,0,0)")
    ax2.scatter([float(pb_w3["mean_yaw_dev_rads"])], [float(pb_w3["mean_pred_max_off"])],
                s=70, marker="v", color="#2ca02c", edgecolor="black", zorder=6, label="w=(0,0,1)")
    ax2.set_xlabel("Sai lệch vận tốc góc TB |ω - ω_n| (rad/s)")
    ax2.set_ylabel("Độ lệch dự báo TB E (chuẩn hóa FOV)")
    ax2.set_title("(B) Biên Pareto khảo sát offline (1.000 tình huống)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right")
    fig.tight_layout()
    save_fig(fig, "fig05_pareto_frontier")

    # Generate detailed trace on test_08_noisy_slow_right_s201 (real 22_10_c7 map) for Fig 6, 7, 8
    with open("/home/ws/src/airport_robot_voice/config/places.json", encoding="utf-8") as f:
        places = json.load(f)["places"]
    m22 = OccupancyGridMap("/home/ws/src/linorobot2/linorobot2_navigation/maps/22_10_c7.yaml")
    test_scs = build_test_scenarios(places)
    sc8 = next(s for s in test_scs if s.scenario_id == "test_08_noisy_slow_right_s201")
    lim_def = make_profile_limits("guard_default")
    tr8_prop = run_closed_loop_episode(sc8, m22, lim_def, w_prop, record_trace=True)["trace"]
    tr8_old = run_closed_loop_episode(sc8, m22, lim_def, w_old, record_trace=True)["trace"]

    # ------------------------------------------------------------------
    # Fig 6: Lateral offset e(t) during turns (A: T-corridor left 90° stop-resume, B: 22_10_c7 right 90° noisy slow)
    # ------------------------------------------------------------------
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.6))
    for key, lbl, col, ls in [
        ("turn_sim_OLD_EQUIV", "Cũ quy đổi (0.30, 0.61, 0.09)", "#d62728", "--"),
        ("turn_sim_PROPOSED", "Đề xuất (0.05, 0.65, 0.30)", "#1f77b4", "-"),
        ("turn_sim_ONLY_W3", "Thuần FOV (0.00, 0.00, 1.00)", "#2ca02c", ":"),
    ]:
        tr = traces[key]["trace"]
        ax1.plot([p["t"] for p in tr], [p["gt_offset"] for p in tr], color=col, ls=ls, lw=1.6, label=lbl)
    for yv, col in [(0.55, "gray"), (-0.55, "gray"), (0.88, "#d62728"), (-0.88, "#d62728")]:
        ax1.axhline(yv, color=col, ls=":", lw=0.9, alpha=0.7)
    ax1.set_ylabel("Độ lệch ngang e(t)")
    ax1.set_title("(A) Rẽ trái 90° hành lang chữ T + khách dừng đột ngột (test_04)")
    ax1.set_ylim(-1.05, 1.05)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower right")

    ax2.plot([p["t"] for p in tr8_old], [p["gt_offset"] for p in tr8_old], color="#d62728", ls="--", lw=1.5, label="Cũ quy đổi (2.40 s ngoài FOV / che khuất)")
    ax2.plot([p["t"] for p in tr8_prop], [p["gt_offset"] for p in tr8_prop], color="#1f77b4", ls="-", lw=1.6, label="Đề xuất (0.00 s mất quan sát)")
    # Highlight out-of-FOV / occluded instants for OLD_EQUIV
    occ_t = [p["t"] for p in tr8_old if not p["gt_visible"]]
    occ_e = [p["gt_offset"] for p in tr8_old if not p["gt_visible"]]
    if occ_t:
        ax2.scatter(occ_t, occ_e, s=16, color="#d62728", marker="x", zorder=6, label="Điểm mất quan sát (Cũ quy đổi)")
    for yv, col in [(0.55, "gray"), (-0.55, "gray"), (0.88, "#d62728"), (-0.88, "#d62728")]:
        ax2.axhline(yv, color=col, ls=":", lw=0.9, alpha=0.7)
    ax2.set_xlabel("Thời gian (s)")
    ax2.set_ylabel("Độ lệch ngang e(t)")
    ax2.set_title("(B) Rẽ phải 90° bản đồ thực nghiệm 22_10_c7 (gate_b2 → checkin, khách chậm + nhiễu, test_08 s201)")
    ax2.set_ylim(-1.05, 1.05)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower right")
    fig.tight_layout()
    save_fig(fig, "fig06_turn_offset_timeseries")

    # ------------------------------------------------------------------
    # Fig 7: Passenger distance d(t) over time
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(10.2, 4.0))
    ax.plot([p["t"] for p in tr8_old], [p["gt_dist"] for p in tr8_old], color="#d62728", ls="--", lw=1.5, label="Cũ quy đổi (0.30, 0.61, 0.09)")
    ax.plot([p["t"] for p in tr8_prop], [p["gt_dist"] for p in tr8_prop], color="#1f77b4", ls="-", lw=1.6, label="Đề xuất (0.05, 0.65, 0.30)")
    ax.axhline(2.0, color="#ff7f0e", ls=":", lw=1.2, label="Ngưỡng bắt đầu giảm tốc (2.0 m)")
    ax.axhline(2.2, color="#2ca02c", ls="-.", lw=1.2, label="Ngưỡng chạy lại (2.2 m)")
    ax.axhline(2.5, color="#d62728", ls=":", lw=1.2, label="Ngưỡng dừng khoảng cách (2.5 m)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylabel("Khoảng cách hành khách d(t) (m)")
    ax.set_title("Khoảng cách hành khách theo thời gian trên tuyến thực nghiệm gate_b2 → checkin (22_10_c7)")
    ax.set_ylim(1.0, 2.75)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", ncol=2)
    fig.tight_layout()
    save_fig(fig, "fig07_turn_distance_timeseries")

    # ------------------------------------------------------------------
    # Fig 8: Linear & angular velocity before (Nav2) and after (VelocityGuard)
    # ------------------------------------------------------------------
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.2), sharex=True)
    # Zoom into turning window [0, 35]s of test_08_s201
    t_old = [p["t"] for p in tr8_old if p["t"] <= 35.0]
    t_prop = [p["t"] for p in tr8_prop if p["t"] <= 35.0]
    p_old_w = [p for p in tr8_old if p["t"] <= 35.0]
    p_prop_w = [p for p in tr8_prop if p["t"] <= 35.0]

    ax1.plot(t_prop, [p["nav_vx"] for p in p_prop_w], color="#7f7f7f", ls=":", lw=1.3, label="Nav2 yêu cầu vx")
    ax1.plot(t_old, [p["out_vx"] for p in p_old_w], color="#d62728", ls="--", lw=1.5, label="Sau Guard — Cũ quy đổi")
    ax1.plot(t_prop, [p["out_vx"] for p in p_prop_w], color="#1f77b4", ls="-", lw=1.6, label="Sau Guard — Đề xuất")
    ax1.set_ylabel("Vận tốc tiến vx (m/s)")
    ax1.set_title("Vận tốc tiến và vận tốc góc trước/sau VelocityGuard khi vào cua phải 90° (gate_b2 → checkin, 0–35 s)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower right")

    ax2.plot(t_prop, [p["nav_wz"] for p in p_prop_w], color="#7f7f7f", ls=":", lw=1.3, label="Nav2 yêu cầu ω_n")
    ax2.plot(t_old, [p["out_wz"] for p in p_old_w], color="#d62728", ls="--", lw=1.5, label="Sau Guard — Cũ quy đổi")
    ax2.plot(t_prop, [p["out_wz"] for p in p_prop_w], color="#1f77b4", ls="-", lw=1.6, label="Sau Guard — Đề xuất")
    ax2.axhline(0.40, color="black", ls=":", lw=0.8, alpha=0.5)
    ax2.axhline(-0.40, color="black", ls=":", lw=0.8, alpha=0.5)
    ax2.set_xlabel("Thời gian (s)")
    ax2.set_ylabel("Vận tốc góc ω_z (rad/s)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower right")
    fig.tight_layout()
    save_fig(fig, "fig08_velocity_before_after")

    # ------------------------------------------------------------------
    # Fig 9: Bar comparison on independent TEST set (OLD_EQUIV vs PROPOSED vs ablations)
    # ------------------------------------------------------------------
    test_rows = ms["phase_d_test_rows"]
    pick_ids = ["OLD_EQUIV", "PROPOSED", "ONLY_W1_100_0_0", "ONLY_W2_0_100_0", "ONLY_W3_0_0_100", "NO_W3_50_50_0"]
    short_lbl = ["Cũ quy đổi\n(.30,.61,.09)", "Đề xuất\n(.05,.65,.30)", "Chỉ w1\n(1, 0, 0)", "Chỉ w2\n(0, 1, 0)", "Chỉ w3\n(0, 0, 1)", "Bỏ w3\n(.5, .5, 0)"]
    sel_rows = [next(r for r in test_rows if r["config_id"] == cid) for cid in pick_ids]
    bar_cols = ["#d62728", "#1f77b4", "#9467bd", "#8c564b", "#2ca02c", "#ff7f0e"]

    fig, axes = plt.subplots(2, 2, figsize=(11.2, 6.8))
    x_pos = np.arange(len(sel_rows))

    # (A) Out-of-FOV time (s)
    vals = [r["mean_out_of_fov_time_s"] for r in sel_rows]
    axes[0, 0].bar(x_pos, vals, color=bar_cols, edgecolor="black", lw=0.6)
    for i, v in enumerate(vals):
        axes[0, 0].text(i, v + 0.02, f"{v:.3f}s", ha="center", va="bottom", fontsize=8)
    axes[0, 0].set_ylabel("Thời gian ngoài FOV TB (s)")
    axes[0, 0].set_title("(A) Thời gian ngoài FOV trên tập TEST độc lập")
    axes[0, 0].set_ylim(0, max(vals) * 1.22 + 0.05)

    # (B) P95 |e|
    vals = [r["mean_p95_abs_offset"] for r in sel_rows]
    axes[0, 1].bar(x_pos, vals, color=bar_cols, edgecolor="black", lw=0.6)
    for i, v in enumerate(vals):
        axes[0, 1].text(i, v + 0.012, f"{v:.3f}", ha="center", va="bottom", fontsize=8)
    axes[0, 1].set_ylabel("Độ lệch ngang P95 |e|")
    axes[0, 1].set_title("(B) Độ lệch ngang P95 trên tập TEST độc lập")
    axes[0, 1].set_ylim(0, max(vals) * 1.18)

    # (C) Stop time (s)
    vals = [r["mean_stop_time_s"] for r in sel_rows]
    axes[1, 0].bar(x_pos, vals, color=bar_cols, edgecolor="black", lw=0.6)
    for i, v in enumerate(vals):
        axes[1, 0].text(i, v + 0.015, f"{v:.2f}s", ha="center", va="bottom", fontsize=8)
    axes[1, 0].set_ylabel("Thời gian dừng TB (s)")
    axes[1, 0].set_title("(C) Thời gian robot dừng trên tập TEST độc lập")
    axes[1, 0].set_ylim(0, max(vals) * 1.22 + 0.05)

    # (D) Yaw deviation (rad/s)
    vals = [r["mean_yaw_dev_rads"] for r in sel_rows]
    axes[1, 1].bar(x_pos, vals, color=bar_cols, edgecolor="black", lw=0.6)
    for i, v in enumerate(vals):
        axes[1, 1].text(i, v + 0.001, f"{v:.4f}", ha="center", va="bottom", fontsize=8)
    axes[1, 1].set_ylabel("Sai lệch góc TB |ω - ω_n| (rad/s)")
    axes[1, 1].set_title("(D) Ảnh hưởng đến lệnh góc Nav2 trên tập TEST")
    axes[1, 1].set_ylim(0, max(vals) * 1.20)

    for ax in axes.flat:
        ax.set_xticks(x_pos)
        ax.set_xticklabels(short_lbl, fontsize=7.8)
        ax.grid(True, axis="y", alpha=0.3)

    fig.tight_layout()
    save_fig(fig, "fig09_old_vs_proposed_comparison")

    # ------------------------------------------------------------------
    # Fig 10: Compute latency distribution (5,000 offline + ROS 2 GuardNode 20 Hz)
    # ------------------------------------------------------------------
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.2))
    lat_leg = np.array(lat_raw["production_legacy"])
    lat_prop = np.array(lat_raw["normalized_proposed"])
    bins = np.linspace(0.0, 0.22, 45)
    ax1.hist(lat_leg, bins=bins, alpha=0.55, color="#d62728", label=f"Hàm cũ (P95={np.percentile(lat_leg,95):.4f} ms)")
    ax1.hist(lat_prop, bins=bins, alpha=0.55, color="#1f77b4", label=f"Chuẩn hóa đề xuất (P95={np.percentile(lat_prop,95):.4f} ms)")
    ax1.set_xlabel("Thời gian tính toán mỗi chu kỳ (ms)")
    ax1.set_ylabel("Số lần gọi (tổng 5.000 lần)")
    ax1.set_title("(A) Phân phối thời gian tính toán _select_predictive_twist()")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right")

    lat_summary = ms["phase_e_latency_safety"]["latency"]
    labels_b = ["Hàm cũ\n(offline)", "Chuẩn hóa cũ\n(offline)", "Đề xuất\n(offline)", "ROS 2 Node\n(20 Hz thực tế)"]
    p50s = [lat_summary["production_legacy"]["median_ms"], lat_summary["normalized_old_equiv"]["median_ms"], lat_summary["normalized_proposed"]["median_ms"], ros_bench["compute_ms_median"]]
    p95s = [lat_summary["production_legacy"]["p95_ms"], lat_summary["normalized_old_equiv"]["p95_ms"], lat_summary["normalized_proposed"]["p95_ms"], ros_bench["compute_ms_p95"]]
    maxs = [lat_summary["production_legacy"]["max_ms"], lat_summary["normalized_old_equiv"]["max_ms"], lat_summary["normalized_proposed"]["max_ms"], ros_bench["compute_ms_max"]]
    xb = np.arange(len(labels_b))
    w_b = 0.25
    ax2.bar(xb - w_b, p50s, w_b, label="Trung vị (P50)", color="#1f77b4")
    ax2.bar(xb, p95s, w_b, label="P95", color="#ff7f0e")
    ax2.bar(xb + w_b, maxs, w_b, label="Cực đại (Max)", color="#d62728")
    for i in range(len(labels_b)):
        ax2.text(xb[i] + w_b, maxs[i] + 0.008, f"{maxs[i]:.3f}", ha="center", va="bottom", fontsize=7.5)
    ax2.set_xticks(xb)
    ax2.set_xticklabels(labels_b, fontsize=8.2)
    ax2.set_ylabel("Thời gian xử lý (ms)")
    ax2.set_title("(B) So sánh P50 / P95 / Max (ngưỡng chu kỳ 50 ms; >50 ms = 0)")
    ax2.set_ylim(0, max(maxs) * 1.25)
    ax2.grid(True, axis="y", alpha=0.3)
    ax2.legend(loc="upper left")
    fig.tight_layout()
    save_fig(fig, "fig10_compute_latency")

    print(f"Generated 10 figures (PDF + PNG) in {FIG_DIR}")


if __name__ == "__main__":
    main()
