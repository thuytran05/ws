#!/usr/bin/env python3
"""Generate the 3 Chapter-4 vector PDF (+ PNG preview) figures for the final
non-predictive reactive VelocityGuard design (RX_B40_KP050_TM15 + cp_cont_d150_w05_m30):

  1. fig_ch4_01_continuous_deadband_trim.pdf / .png
     Continuous deadband horizontal angular trim law Delta_omega(e) with rear-camera
     sign convention, deadband [-0.40, +0.40], saturation +/-0.15 rad/s, near-edge +/-0.70,
     and comparison overlay against legacy step law (b=0.08, Kp=0.35, max=0.20).

  2. fig_ch4_02_continuous_corner_pacing.pdf / .png
     Continuous bilinear corner pacing law s_cp(d, |omega_in|) (2D contour/surface +
     1D cross-sections vs distance d and vs |omega_in|), showing exact C0 continuity
     across d_start=1.50 m, d_span=0.50 m, w_th=0.05 rad/s, w_span=0.10 rad/s, min=0.30.

  3. fig_ch4_03_velocity_guard_block_diagram.pdf / .png
     Complete VelocityGuard processing pipeline block diagram (Motion Gate -> Distance
     Hysteresis & Scaling -> Continuous Corner Pacing -> Continuous Deadband Trim ->
     Near-Edge Slowdown & Conflict Stop -> Clamping -> Watchdog -> Collision Monitor).
"""

import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
FIG_DIR = os.path.join(THIS_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.labelsize": 10,
    "xtick.labelsize": 9,
    "ytick.labelsize": 9,
    "legend.fontsize": 8.5,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})


def _save(fig, stem):
    pdf_path = os.path.join(FIG_DIR, f"{stem}.pdf")
    png_path = os.path.join(FIG_DIR, f"{stem}.png")
    fig.savefig(pdf_path, format="pdf", bbox_inches="tight")
    fig.savefig(png_path, format="png", dpi=220, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved: {pdf_path} and {png_path}")


def plot_fig1_continuous_deadband():
    e = np.linspace(-1.0, 1.0, 2001)

    # New frozen product law: continuous deadband b=0.40, Kp=0.50, max=0.15
    b_new, kp_new, wmax_new = 0.40, 0.50, 0.15
    err_new = np.sign(e) * np.maximum(0.0, np.abs(e) - b_new)
    dw_new = np.clip(-kp_new * err_new, -wmax_new, wmax_new)

    # Legacy step law for reference: b=0.08, Kp=0.35, max=0.20
    b_old, kp_old, wmax_old = 0.08, 0.35, 0.20
    dw_old = np.where(np.abs(e) <= b_old, 0.0, np.clip(-kp_old * e, -wmax_old, wmax_old))
    # Insert NaN at step discontinuity so matplotlib doesn't connect vertical jump falsely
    dw_old_plot = dw_old.copy()
    for jump_x in (-b_old, b_old):
        idx = int(np.argmin(np.abs(e - jump_x)))
        dw_old_plot[idx] = np.nan

    fig, ax = plt.subplots(figsize=(8.6, 4.6))

    # Shaded regions
    ax.axvspan(-0.40, 0.40, color="#e8f5e9", alpha=0.80, label="Vùng chết liên tục $|e| \\leq 0.40$ ($\\Delta\\omega = 0$)")
    ax.axvspan(-1.00, -0.70, color="#ffebee", alpha=0.65, label="Vùng sát rìa $|e| > 0.70$ (giảm 50% $v_x$, kiểm tra xung đột)")
    ax.axvspan(0.70, 1.00, color="#ffebee", alpha=0.65)

    ax.axhline(0.0, color="#555555", lw=0.8, ls="-")
    ax.axvline(0.0, color="#555555", lw=0.8, ls="-")
    for xv in (-0.70, -0.40, 0.40, 0.70):
        ax.axvline(xv, color="#888888", lw=0.9, ls="--", alpha=0.75)

    ax.plot(e, dw_old_plot, color="#9e9e9e", lw=1.4, ls="--",
            label="Quy luật bước cũ ($b=0.08, K_p=0.35, \\Delta\\omega_{\\max}=0.20$)")
    ax.plot(e, dw_new, color="#1565c0", lw=2.6,
            label="Quy luật sản phẩm liên tục ($b=0.40, K_p=0.50, \\Delta\\omega_{\\max}=0.15$)")

    # Key continuity and saturation points
    key_pts = [(-0.70, 0.15), (-0.40, 0.0), (0.40, 0.0), (0.70, -0.15)]
    ax.scatter([p[0] for p in key_pts], [p[1] for p in key_pts], color="#0d47a1", s=45, zorder=5)

    ax.annotate("Bão hòa CCW\n$(-0.70,\\,+0.15)$", xy=(-0.70, 0.15), xytext=(-0.97, 0.175),
                fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#0d47a1", lw=1.0))
    ax.annotate("Liên tục $C^0$\n$(-0.40,\\,0)$", xy=(-0.40, 0.0), xytext=(-0.62, -0.095),
                fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#0d47a1", lw=1.0))
    ax.annotate("Liên tục $C^0$\n$(+0.40,\\,0)$", xy=(0.40, 0.0), xytext=(0.43, 0.075),
                fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#0d47a1", lw=1.0))
    ax.annotate("Bão hòa CW\n$(+0.70,\\,-0.15)$", xy=(0.70, -0.15), xytext=(0.74, -0.07),
                fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#0d47a1", lw=1.0))

    ax.text(-0.98, -0.228, "Khách lệch TRÁI ảnh sau ($e<0$) $\\Rightarrow$ quay CCW ($\\Delta\\omega>0$)",
            fontsize=8.2, color="#333333", ha="left")
    ax.text(0.98, -0.228, "Khách lệch PHẢI ảnh sau ($e>0$) $\\Rightarrow$ quay CW ($\\Delta\\omega<0$)",
            fontsize=8.2, color="#333333", ha="right")

    ax.set_xlim(-1.0, 1.0)
    ax.set_ylim(-0.245, 0.245)
    ax.set_xlabel("Độ lệch ngang chuẩn hóa trên ảnh camera sau $e$ (không thứ nguyên)")
    ax.set_ylabel("Lượng hiệu chỉnh vận tốc góc $\\Delta\\omega$ (rad/s)")
    ax.set_title("Quy luật hiệu chỉnh ngang với vùng chết liên tục (RX_B40_KP050_TM15)", pad=10)
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper right", framealpha=0.95, fontsize=8.0)

    fig.tight_layout()
    _save(fig, "fig_ch4_01_continuous_deadband_trim")


def plot_fig2_continuous_corner_pacing():
    d_start, d_span = 1.50, 0.50
    w_th, w_span = 0.05, 0.10
    min_scale = 0.30

    def pace_scale(d, w):
        w_fac = np.clip((np.abs(w) - w_th) / w_span, 0.0, 1.0)
        d_fac = np.clip((d - d_start) / d_span, 0.0, 1.0)
        return 1.0 - (1.0 - min_scale) * w_fac * d_fac

    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.1), gridspec_kw={"width_ratios": [1.35, 1.0, 1.0]})

    # Panel A: 2D heatmap + contour
    ax0 = axes[0]
    d_grid = np.linspace(1.0, 2.5, 220)
    w_grid = np.linspace(0.0, 0.25, 220)
    DD, WW = np.meshgrid(d_grid, w_grid)
    SS = pace_scale(DD, WW)
    cf = ax0.contourf(DD, WW, SS, levels=np.linspace(0.30, 1.00, 15), cmap="YlGnBu_r")
    cs = ax0.contour(DD, WW, SS, levels=[0.35, 0.50, 0.65, 0.80, 0.95], colors="#111111", linewidths=0.8)
    ax0.clabel(cs, fmt="%.2f", fontsize=7.5)
    ax0.axvline(1.50, color="#c62828", ls="--", lw=1.1, label="$d_{\\mathrm{start}}=1.50$ m")
    ax0.axvline(2.00, color="#2e7d32", ls=":", lw=1.1, label="$d_{\\mathrm{start}}+d_{\\mathrm{span}}=2.00$ m")
    ax0.axhline(0.05, color="#c62828", ls="-.", lw=1.1, label="$\\omega_{\\mathrm{th}}=0.05$ rad/s")
    ax0.axhline(0.15, color="#2e7d32", ls=":", lw=1.1, label="$\\omega_{\\mathrm{th}}+\\omega_{\\mathrm{span}}=0.15$ rad/s")
    cbar = fig.colorbar(cf, ax=ax0, fraction=0.048, pad=0.03)
    cbar.set_label("Hệ số trần $s_{\\mathrm{cp}}(d, |\\omega_{\\mathrm{in}}|)$")
    ax0.set_xlabel("Khoảng cách hành khách $d$ (m)")
    ax0.set_ylabel("Độ lớn vận tốc góc Nav2 $|\\omega_{\\mathrm{in}}|$ (rad/s)")
    ax0.set_title("(a) Bản đồ hệ số $s_{\\mathrm{cp}}(d, |\\omega_{\\mathrm{in}}|)$")
    ax0.legend(loc="lower left", fontsize=7.0, framealpha=0.88)

    # Panel B: 1D curves vs distance d for fixed |omega_in|
    ax1 = axes[1]
    d_vals = np.linspace(1.0, 2.5, 300)
    for w_val, col, ls in [
        (0.05, "#757575", "--"),
        (0.075, "#fb8c00", "-."),
        (0.10, "#1e88e5", "-"),
        (0.15, "#1b5e20", "-"),
        (0.20, "#6a1b9a", ":"),
    ]:
        ax1.plot(d_vals, pace_scale(d_vals, w_val), color=col, ls=ls, lw=2.0,
                 label=f"$|\\omega_{{\\mathrm{{in}}}}|={w_val:.3g}$ rad/s")
    ax1.axvline(1.50, color="#c62828", ls="--", lw=0.8, alpha=0.7)
    ax1.axvline(2.00, color="#2e7d32", ls=":", lw=0.8, alpha=0.7)
    ax1.set_xlim(1.0, 2.5)
    ax1.set_ylim(0.22, 1.06)
    ax1.set_xlabel("Khoảng cách $d$ (m)")
    ax1.set_ylabel("Hệ số trần $s_{\\mathrm{cp}}$")
    ax1.set_title("(b) Mặt cắt theo khoảng cách $d$")
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc="lower left", fontsize=7.5, framealpha=0.92)

    # Panel C: 1D curves vs |omega_in| for fixed distance d
    ax2 = axes[2]
    w_vals = np.linspace(0.0, 0.25, 300)
    for d_val, col, ls in [
        (1.50, "#757575", "--"),
        (1.65, "#fb8c00", "-."),
        (1.75, "#1e88e5", "-"),
        (2.00, "#1b5e20", "-"),
        (2.30, "#6a1b9a", ":"),
    ]:
        ax2.plot(w_vals, pace_scale(d_val, w_vals), color=col, ls=ls, lw=2.0,
                 label=f"$d={d_val:.2f}$ m")
    ax2.axvline(0.05, color="#c62828", ls="--", lw=0.8, alpha=0.7)
    ax2.axvline(0.15, color="#2e7d32", ls=":", lw=0.8, alpha=0.7)
    ax2.set_xlim(0.0, 0.25)
    ax2.set_ylim(0.22, 1.06)
    ax2.set_xlabel("Độ lớn $|\\omega_{\\mathrm{in}}|$ (rad/s)")
    ax2.set_ylabel("Hệ số trần $s_{\\mathrm{cp}}$")
    ax2.set_title("(c) Mặt cắt theo $|\\omega_{\\mathrm{in}}|$")
    ax2.grid(True, alpha=0.25)
    ax2.legend(loc="lower left", fontsize=7.5, framealpha=0.92)

    fig.suptitle("Quy luật giảm tốc qua cua liên tục song tuyến (cp_cont_d150_w05_m30 — chỉ chặn trần $v_x$)", fontsize=11.5, y=1.02)
    fig.tight_layout()
    _save(fig, "fig_ch4_02_continuous_corner_pacing")


def plot_fig3_block_diagram():
    fig, ax = plt.subplots(figsize=(12.6, 6.6))
    ax.set_xlim(0, 12.6)
    ax.set_ylim(0, 6.6)
    ax.axis("off")

    def box(x, y, w, h, title, body, fc="#e3f2fd", ec="#1565c0", title_c="#0d47a1", lw=1.4):
        patch = FancyBboxPatch(
            (x, y), w, h,
            boxstyle="round,pad=0.06,rounding_size=0.12",
            facecolor=fc, edgecolor=ec, linewidth=lw,
        )
        ax.add_patch(patch)
        ax.text(x + w / 2, y + h - 0.18, title, ha="center", va="top",
                fontsize=8.8, fontweight="bold", color=title_c)
        ax.text(x + w / 2, y + h - 0.45, body, ha="center", va="top",
                fontsize=7.6, color="#212121", linespacing=1.28)

    def arrow(x1, y1, x2, y2, label="", color="#37474f", rad=0.0, lx_off=0.0, ly_off=0.14):
        arr = FancyArrowPatch(
            (x1, y1), (x2, y2),
            connectionstyle=f"arc3,rad={rad}",
            arrowstyle="-|>,head_length=6,head_width=3.5",
            color=color, linewidth=1.35,
        )
        ax.add_patch(arr)
        if label:
            mx, my = (x1 + x2) / 2 + lx_off, (y1 + y2) / 2 + ly_off
            ax.text(mx, my, label, ha="center", va="center", fontsize=7.4, color=color,
                    bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.92))

    # Title
    ax.text(6.3, 6.42, "Sơ đồ khối thuật toán điều chỉnh vận tốc hoàn chỉnh trong VelocityGuard (chế độ sản phẩm không dự báo)",
            ha="center", va="top", fontsize=11.0, fontweight="bold", color="#111111")

    # Top row (y = 4.65 .. 5.95): Inputs -> Gate -> Distance -> Corner Pacing
    box(0.20, 4.65, 2.35, 1.30, "1. Đầu vào đồng bộ (20 Hz)",
        "Nav2 /cmd_vel_smoothed\n$(v_{x,\\mathrm{in}}, v_{y,\\mathrm{in}}, \\omega_{\\mathrm{in}})$\n/tracking/session_state\n/tracking/observation ($d, e$)\n/scan (khoảng hở hai bên)",
        fc="#f3e5f5", ec="#6a1b9a", title_c="#4a148c")

    box(3.05, 4.65, 2.55, 1.30, "2. Cổng an toàn & Kiểm tra biên",
        "FSM=NAVIGATING, locked=True\nnot user_paused, camera_ready\nobs_fresh ≤ 0.40s, depth_proven\nposition_valid, cmd_vel ≤ 0.20s\nBất biến: cmd=0 ⇒ out=0",
        fc="#fff3e0", ec="#e65100", title_c="#bf360c")

    box(6.35, 4.65, 2.75, 1.30, "3. Điều tiết khoảng cách & Trễ",
        "$d \\geq 2.50$ m: dừng hoàn toàn & chốt\nChốt dừng: giữ 0 tới $d \\leq 2.20$ m\n$d \\in (2.0, 2.5)$: tỉ lệ tuyến tính\n$s_d = 1 - (d-2.0)/0.5$\n$v_{x,0} = \\mathrm{clip}(v_x s_d, 0, v_{x,\\max})$",
        fc="#e8f5e9", ec="#2e7d32", title_c="#1b5e20")

    box(9.60, 4.65, 2.80, 1.30, "4. Giảm tốc qua cua liên tục",
        "Chỉ chặn trần $v_x$ (giữ $v_y, \\omega$)\n$d_{\\mathrm{start}}=1.50, d_{\\mathrm{span}}=0.50$ m\n$\\omega_{\\mathrm{th}}=0.05, \\omega_{\\mathrm{span}}=0.10$ rad/s\n$s_{\\mathrm{cp}} = 1 - 0.7\\, f_\\omega f_d \\in [0.30, 1]$\n$v_{x,1} = \\min(v_{x,0}, v_{x,\\max} s_{\\mathrm{cp}})$",
        fc="#e3f2fd", ec="#1565c0", title_c="#0d47a1")

    # Bottom row (y = 2.00 .. 3.35): Watchdog <- Clamping <- Near-edge <- Trim
    box(9.60, 2.00, 2.80, 1.35, "5. Hiệu chỉnh ngang (Rule B)",
        "Vùng chết liên tục $b=0.40$\n$\\mathrm{err} = \\mathrm{sign}(e)\\max(0, |e|-0.40)$\n$\\Delta\\omega = \\mathrm{clip}(-0.50\\,\\mathrm{err},\\pm 0.15)$\n$e>0 \\Rightarrow$ CW ($\\Delta\\omega<0$)\n$e<0 \\Rightarrow$ CCW ($\\Delta\\omega>0$)",
        fc="#e3f2fd", ec="#1565c0", title_c="#0d47a1")

    box(6.35, 2.00, 2.75, 1.35, "6. Bảo vệ sát rìa & Xung đột",
        "Nếu $|e| > 0.70$ hoặc near_edge:\n• Giảm 50% tốc độ tiến: $v_x \\leftarrow 0.5 v_{x,1}$\n• Nếu $\\Delta\\omega$ ngược chiều $\\omega_{\\mathrm{in}}$\n  ($|\\Delta\\omega|>0.05, |\\omega_{\\mathrm{in}}|>0.05$)\n  $\\Rightarrow$ DỪNG (CONFLICT_STOP)",
        fc="#ffebee", ec="#c62828", title_c="#b71c1c")

    box(3.05, 2.00, 2.55, 1.35, "7. Giới hạn đầu ra & Dịch ngang",
        "$v_{x,\\mathrm{out}} = \\mathrm{clip}(v_x, 0, v_{x,\\max})$\n$\\omega_{\\mathrm{out}} = \\mathrm{clip}(\\omega_{\\mathrm{in}}+\\Delta\\omega, \\pm\\omega_{\\max})$\n$v_{y,\\mathrm{out}}$: giới hạn $\\pm 0.20$ m/s &\nkiểm tra khoảng hở /scan $\\geq 0.45$ m\nPhát /tracking/cmd_vel_guarded",
        fc="#e8f5e9", ec="#2e7d32", title_c="#1b5e20")

    box(0.20, 2.00, 2.35, 1.35, "8. Chuỗi bảo vệ hạ lưu",
        "VelocityWatchdog (20 Hz)\n(timeout 0.15s $\\Rightarrow$ active zero)\n$\\downarrow$ /tracking/cmd_vel_watchdog\nNav2 Collision Monitor (LiDAR)\n$\\downarrow$ /cmd_vel (duy nhất) $\\rightarrow$ Base",
        fc="#ede7f6", ec="#4527a0", title_c="#311b92")

    # Fail-closed zero sink at bottom (wide with comfortable padding)
    box(2.40, 0.20, 7.60, 1.10, "Đầu ra dừng an toàn tức thời — Active Continuous Zeroing (20 Hz)",
        "Bất kỳ vi phạm ở khối 2 (đóng cổng), khối 3 ($d \\geq 2.50$ m / latched) hoặc khối 6 (xung đột sát rìa)\n"
        "đều phát ngay $(v_x, v_y, \\omega) = (0, 0, 0)$ và ghi mã lý do vào /tracking/guard_status.\n"
        "(Ngoại lệ căn góc cuối final_xy_reached chỉ cho xoay tại chỗ khi camera sống; chặn tịnh tiến khi mất khách.)",
        fc="#ffebee", ec="#b71c1c", title_c="#b71c1c", lw=1.35)

    # Arrows main flow
    arrow(2.55, 5.30, 3.05, 5.30)
    arrow(5.60, 5.30, 6.35, 5.30, "Đạt", color="#2e7d32", ly_off=0.18)
    arrow(9.10, 5.30, 9.60, 5.30, "$d<2.5$m", color="#1565c0", ly_off=0.18)
    arrow(11.00, 4.65, 11.00, 3.35, "$v_{x,1}$", color="#1565c0", lx_off=0.35, ly_off=0.0)
    arrow(9.60, 2.68, 9.10, 2.68, "$\\Delta\\omega$", color="#1565c0", ly_off=0.18)
    arrow(6.35, 2.68, 5.60, 2.68, "Hợp lệ", color="#2e7d32", ly_off=0.18)
    arrow(3.05, 2.68, 2.55, 2.68, "guarded", color="#37474f", ly_off=0.18)

    # Orthogonal fail-closed bus cleanly routed through corridor y=4.00 and vertical channel x=5.975 (ZERO box crossings!)
    bus_y = 4.00
    chan_x = 5.975
    # From Block 2 down to bus_y then right to chan_x
    ax.plot([4.32, 4.32, chan_x], [4.65, bus_y, bus_y], color="#c62828", lw=1.45)
    ax.text(5.12, bus_y + 0.13, "Đóng cổng", ha="center", va="bottom", fontsize=7.5, color="#c62828",
            bbox=dict(boxstyle="round,pad=0.10", fc="white", ec="none", alpha=0.92))
    # From Block 3 down to bus_y then left to chan_x
    ax.plot([7.72, 7.72, chan_x], [4.65, bus_y, bus_y], color="#c62828", lw=1.45)
    ax.text(6.88, bus_y + 0.13, "$d \\geq 2.50$ m / latched", ha="center", va="bottom", fontsize=7.5, color="#c62828",
            bbox=dict(boxstyle="round,pad=0.10", fc="white", ec="none", alpha=0.92))
    # Vertical drop along empty gap x=5.975 straight into bottom box
    arrow(chan_x, bus_y, chan_x, 1.30, "", color="#c62828")
    # From Block 6 straight down into bottom box
    arrow(7.72, 2.00, 7.72, 1.30, "Xung đột sát rìa", color="#c62828", lx_off=0.82, ly_off=0.0)

    fig.tight_layout()
    _save(fig, "fig_ch4_03_velocity_guard_block_diagram")


if __name__ == "__main__":
    plot_fig1_continuous_deadband()
    plot_fig2_continuous_corner_pacing()
    plot_fig3_block_diagram()
