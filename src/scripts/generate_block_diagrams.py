#!/usr/bin/env python3
"""
生成课程设计（随动控制系统）的 3 张标量结构图：
  1) fig1_1_original_system_block.png / .svg  (图 1-1 原系统标量结构图)
  2) fig3_1_state_feedback_block.png  / .svg  (图 3-1 含状态反馈的标量结构图)
  3) fig4_1_observer_block.png        / .svg  (图 4-1 含输出反馈的全维状态观测器标量结构图)
"""
import argparse
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle
from matplotlib import font_manager

# 自动选择中文字体
def configure_fonts():
    preferred = ["Noto Sans CJK SC", "Noto Sans CJK JP", "Microsoft YaHei", "SimHei", "WenQuanYi Micro Hei", "DejaVu Sans"]
    available = {f.name for f in font_manager.fontManager.ttflist}
    chosen = "DejaVu Sans"
    for name in preferred:
        if name in available:
            chosen = name
            break
    plt.rcParams["font.sans-serif"] = [chosen, "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

def draw_box(ax, x, y, w, h, text, fc="#EFF6FF", ec="#1D4ED8", lw=1.6, fontsize=11, bold=False):
    box = FancyBboxPatch((x - w/2, y - h/2), w, h,
                         boxstyle="round,pad=0.06,rounding_size=0.12",
                         facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3)
    ax.add_patch(box)
    ax.text(x, y, text, ha="center", va="center", fontsize=fontsize,
            fontweight="bold" if bold else "normal", color="#0F172A", zorder=4)

def draw_sum(ax, x, y, r=0.28):
    c = Circle((x, y), r, facecolor="#FFFFFF", edgecolor="#1E293B", linewidth=1.6, zorder=3)
    ax.add_patch(c)
    ax.text(x, y, r"$\Sigma$", ha="center", va="center", fontsize=11, color="#0F172A", zorder=4)

def draw_dot(ax, x, y):
    ax.plot(x, y, "o", color="#1E293B", markersize=4.2, zorder=5)

def arrow(ax, x1, y1, x2, y2, color="#1E293B", lw=1.5):
    ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, mutation_scale=13, shrinkA=0, shrinkB=0),
                zorder=2)

def line(ax, xs, ys, color="#1E293B", lw=1.5):
    ax.plot(xs, ys, color=color, lw=lw, zorder=2)

def draw_fig1_1(out_dir):
    fig, ax = plt.subplots(figsize=(10.0, 1.95), dpi=300)
    ax.set_xlim(0, 15.9)
    ax.set_ylim(1.28, 3.95)
    ax.axis("off")

    y0 = 3.3
    # 输入 u(t)
    ax.text(0.45, y0, r"$u(t)$", ha="center", va="center", fontsize=13, fontweight="bold")
    arrow(ax, 0.85, y0, 1.55, y0)

    # Km = 1.2
    draw_box(ax, 2.25, y0, 1.35, 0.72, r"$K_m = 1.2$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 2.95, y0, 3.65, y0)
    ax.text(3.3, y0 + 0.30, r"$\dot{x}_1$", ha="center", fontsize=11.5, color="#334155")

    # 积分器 1 -> x1
    draw_box(ax, 4.2, y0, 1.05, 0.72, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 4.75, y0, 5.65, y0)
    ax.text(5.2, y0 + 0.30, r"$x_1$", ha="center", fontsize=12, fontweight="bold")

    # 1/Tt = 12.5
    draw_box(ax, 6.3, y0, 1.25, 0.72, r"$12.5$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 6.95, y0, 7.52, y0)
    ax.text(7.32, y0 + 0.24, "+", ha="center", fontsize=12, fontweight="bold")

    # 求和点 2 -> 积分器 2 -> x2
    draw_sum(ax, 7.8, y0)
    arrow(ax, 8.08, y0, 8.65, y0)
    ax.text(8.38, y0 + 0.30, r"$\dot{x}_2$", ha="center", fontsize=11.5, color="#334155")
    draw_box(ax, 9.2, y0, 1.05, 0.72, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 9.75, y0, 10.65, y0)
    draw_dot(ax, 10.2, y0)
    ax.text(10.2, y0 + 0.30, r"$x_2$", ha="center", fontsize=12, fontweight="bold")

    # 自反馈 -12.5
    line(ax, [10.2, 10.2, 9.65], [y0, 1.75, 1.75])
    draw_box(ax, 9.0, 1.75, 1.25, 0.65, r"$12.5$", fc="#FEF3C7", ec="#B45309", fontsize=12)
    line(ax, [8.35, 7.8], [1.75, 1.75])
    arrow(ax, 7.8, 1.75, 7.8, y0 - 0.28)
    ax.text(7.5, y0 - 0.50, "−", ha="center", fontsize=13, fontweight="bold")

    # 1/Tl = 5 -> 求和点 3 -> 积分器 3 -> x3 = y(t)
    draw_box(ax, 11.1, y0, 0.85, 0.72, r"$5$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 11.55, y0, 11.97, y0)
    ax.text(11.82, y0 + 0.24, "+", ha="center", fontsize=12, fontweight="bold")

    draw_sum(ax, 12.25, y0)
    arrow(ax, 12.53, y0, 12.95, y0)
    ax.text(12.74, y0 + 0.30, r"$\dot{x}_3$", ha="center", fontsize=11.5, color="#334155")
    draw_box(ax, 13.45, y0, 0.95, 0.72, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 13.95, y0, 15.05, y0)
    draw_dot(ax, 14.45, y0)
    ax.text(15.05, y0 + 0.42, r"$x_3 = y(t)$", ha="center", fontsize=11.5, fontweight="bold")

    # 自反馈 -5
    line(ax, [14.45, 14.45, 13.75], [y0, 1.75, 1.75])
    draw_box(ax, 13.25, 1.75, 0.95, 0.65, r"$5$", fc="#FEF3C7", ec="#B45309", fontsize=12)
    line(ax, [12.75, 12.25], [1.75, 1.75])
    arrow(ax, 12.25, 1.75, 12.25, y0 - 0.28)
    ax.text(11.95, y0 - 0.50, "−", ha="center", fontsize=13, fontweight="bold")


    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "fig1_1_original_system_block.png"), dpi=300, bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(out_dir, "fig1_1_original_system_block.svg"), bbox_inches="tight", facecolor="white")
    plt.close(fig)

def draw_fig3_1(out_dir):
    fig, ax = plt.subplots(figsize=(10.6, 3.40), dpi=300)
    ax.set_xlim(0, 15.8)
    ax.set_ylim(0.35, 5.30)
    ax.axis("off")

    y0 = 4.6
    # r(t) -> 求和点 u = r - kx
    ax.text(0.4, y0, r"$r(t)$", ha="center", va="center", fontsize=13, fontweight="bold")
    arrow(ax, 0.78, y0, 1.27, y0)
    ax.text(1.05, y0 + 0.26, "+", ha="center", fontsize=12, fontweight="bold")
    draw_sum(ax, 1.55, y0)
    arrow(ax, 1.83, y0, 2.45, y0)
    ax.text(2.02, y0 - 0.42, r"$u(t)$", ha="center", fontsize=11.5, color="#334155")

    # Km = 1.2 -> 积分器 1 -> x1
    draw_box(ax, 3.1, y0, 1.25, 0.68, r"$1.2$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 3.75, y0, 4.3, y0)
    draw_box(ax, 4.8, y0, 0.95, 0.68, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 5.3, y0, 6.25, y0)
    draw_dot(ax, 5.75, y0)
    ax.text(5.75, y0 + 0.32, r"$x_1$", ha="center", fontsize=12, fontweight="bold")

    # 12.5 -> 求和点 2 -> 积分器 2 -> x2
    draw_box(ax, 6.85, y0, 1.15, 0.68, r"$12.5$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 7.45, y0, 7.97, y0)
    ax.text(7.78, y0 + 0.24, "+", ha="center", fontsize=12, fontweight="bold")
    draw_sum(ax, 8.25, y0)
    arrow(ax, 8.53, y0, 9.05, y0)
    draw_box(ax, 9.55, y0, 0.95, 0.68, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 10.05, y0, 11.0, y0)
    draw_dot(ax, 10.55, y0)
    ax.text(10.55, y0 + 0.32, r"$x_2$", ha="center", fontsize=12, fontweight="bold")

    # 自反馈 -12.5
    line(ax, [10.55, 10.55, 10.05], [y0, 3.45, 3.45])
    draw_box(ax, 9.45, 3.45, 1.1, 0.56, r"$12.5$", fc="#FEF3C7", ec="#B45309", fontsize=11)
    line(ax, [8.88, 8.25], [3.45, 3.45])
    arrow(ax, 8.25, 3.45, 8.25, y0 - 0.28)
    ax.text(8.0, y0 - 0.50, "−", ha="center", fontsize=13, fontweight="bold")

    # 5 -> 求和点 3 -> 积分器 3 -> x3 = y(t)
    draw_box(ax, 11.45, y0, 0.85, 0.68, r"$5$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 11.9, y0, 12.37, y0)
    ax.text(12.2, y0 + 0.24, "+", ha="center", fontsize=12, fontweight="bold")
    draw_sum(ax, 12.65, y0)
    arrow(ax, 12.93, y0, 13.4, y0)
    draw_box(ax, 13.9, y0, 0.95, 0.68, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 14.4, y0, 15.45, y0)
    draw_dot(ax, 14.85, y0)
    ax.text(15.0, y0 + 0.38, r"$x_3 = y(t)$", ha="center", fontsize=11.5, fontweight="bold")

    # 自反馈 -5
    line(ax, [14.85, 14.85, 14.35], [y0, 3.45, 3.45])
    draw_box(ax, 13.8, 3.45, 0.95, 0.56, r"$5$", fc="#FEF3C7", ec="#B45309", fontsize=11)
    line(ax, [13.3, 12.65], [3.45, 3.45])
    arrow(ax, 12.65, 3.45, 12.65, y0 - 0.28)
    ax.text(12.4, y0 - 0.50, "−", ha="center", fontsize=13, fontweight="bold")

    # 状态反馈汇总求和点（左侧）
    fb_col = "#DC2626"
    # k1 支路
    line(ax, [5.75, 5.75, 4.65], [y0, 2.35, 2.35], color=fb_col)
    draw_box(ax, 3.8, 2.35, 1.75, 0.60, r"$k_1 = 16.25$", fc="#FEF2F2", ec=fb_col, fontsize=11.5)
    arrow(ax, 2.92, 2.35, 1.83, 2.35, color=fb_col)

    # k2 支路
    line(ax, [10.55, 10.55, 4.65], [3.45, 1.55, 1.55], color=fb_col)
    draw_box(ax, 3.8, 1.55, 1.75, 0.60, r"$k_2 = 37/12$", fc="#FEF2F2", ec=fb_col, fontsize=11.5)
    line(ax, [2.92, 1.55], [1.55, 1.55], color=fb_col)
    arrow(ax, 1.55, 1.55, 1.55, 2.07, color=fb_col)

    # k3 支路
    line(ax, [14.85, 14.85, 4.65], [3.45, 0.75, 0.75], color=fb_col)
    draw_box(ax, 3.8, 0.75, 1.75, 0.60, r"$k_3 = 14/3$", fc="#FEF2F2", ec=fb_col, fontsize=11.5)
    line(ax, [2.92, 1.05, 1.05], [0.75, 0.75, 2.35], color=fb_col)
    arrow(ax, 1.05, 2.35, 1.27, 2.35, color=fb_col)

    # 反馈总和点 -> 主求和点 (-)
    draw_sum(ax, 1.55, 2.35)
    arrow(ax, 1.55, 2.63, 1.55, y0 - 0.28, color=fb_col)
    ax.text(1.28, y0 - 0.50, "−", ha="center", fontsize=14, fontweight="bold", color=fb_col)
    ax.text(2.05, 3.55, r"$kx$", ha="center", fontsize=11.5, color=fb_col, fontweight="bold")


    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "fig3_1_state_feedback_block.png"), dpi=300, bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(out_dir, "fig3_1_state_feedback_block.svg"), bbox_inches="tight", facecolor="white")
    plt.close(fig)

def draw_fig4_1(out_dir):
    fig, ax = plt.subplots(figsize=(10.8, 3.75), dpi=300)
    ax.set_xlim(0, 16.1)
    ax.set_ylim(0.60, 6.10)
    ax.axis("off")

    y0 = 4.4
    obs_col = "#7C3AED"

    # 输入 u(t) -> Km = 1.2 -> 求和点 1 -> 积分器 1 -> x1_hat
    ax.text(0.45, y0, r"$u(t)$", ha="center", va="center", fontsize=13, fontweight="bold")
    arrow(ax, 0.85, y0, 1.45, y0)
    draw_box(ax, 2.05, y0, 1.15, 0.68, r"$1.2$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 2.65, y0, 3.22, y0)
    ax.text(2.95, y0 + 0.24, "+", ha="center", fontsize=12, fontweight="bold")

    draw_sum(ax, 3.5, y0)
    arrow(ax, 3.78, y0, 4.3, y0)
    ax.text(4.04, y0 + 0.32, r"$\dot{\hat{x}}_1$", ha="center", fontsize=11.5, color="#334155")
    draw_box(ax, 4.8, y0, 0.95, 0.68, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 5.3, y0, 6.2, y0)
    ax.text(5.75, y0 + 0.32, r"$\hat{x}_1$", ha="center", fontsize=12, fontweight="bold")

    # 12.5 -> 求和点 2 -> 积分器 2 -> x2_hat
    draw_box(ax, 6.8, y0, 1.15, 0.68, r"$12.5$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 7.4, y0, 7.92, y0)
    ax.text(7.7, y0 + 0.24, "+", ha="center", fontsize=12, fontweight="bold")

    draw_sum(ax, 8.2, y0)
    arrow(ax, 8.48, y0, 9.0, y0)
    ax.text(8.74, y0 + 0.32, r"$\dot{\hat{x}}_2$", ha="center", fontsize=11.5, color="#334155")
    draw_box(ax, 9.5, y0, 0.95, 0.68, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 10.0, y0, 10.9, y0)
    draw_dot(ax, 10.45, y0)
    ax.text(10.45, y0 - 0.42, r"$\hat{x}_2$", ha="center", fontsize=12, fontweight="bold")

    # 自反馈 -12.5（上方回绕，避免与下方观测器增益线交叉）
    line(ax, [10.45, 10.45, 9.95], [y0, 5.65, 5.65])
    draw_box(ax, 9.35, 5.65, 1.1, 0.56, r"$12.5$", fc="#FEF3C7", ec="#B45309", fontsize=11)
    line(ax, [8.78, 8.2], [5.65, 5.65])
    arrow(ax, 8.2, 5.65, 8.2, y0 + 0.28)
    ax.text(7.95, y0 + 0.50, "−", ha="center", fontsize=13, fontweight="bold")

    # 5 -> 求和点 3 -> 积分器 3 -> x3_hat = y_hat(t)
    draw_box(ax, 11.35, y0, 0.85, 0.68, r"$5$", fc="#EFF6FF", ec="#1D4ED8", fontsize=12)
    arrow(ax, 11.8, y0, 12.27, y0)
    ax.text(12.07, y0 + 0.24, "+", ha="center", fontsize=12, fontweight="bold")

    draw_sum(ax, 12.55, y0)
    arrow(ax, 12.83, y0, 13.3, y0)
    ax.text(13.06, y0 + 0.32, r"$\dot{\hat{x}}_3$", ha="center", fontsize=11.5, color="#334155")
    draw_box(ax, 13.8, y0, 0.95, 0.68, r"$\int$", fc="#F0FDF4", ec="#15803D", fontsize=15)
    arrow(ax, 14.3, y0, 15.3, y0)
    draw_dot(ax, 14.75, y0)
    ax.text(15.35, y0 + 0.40, r"$\hat{x}_3=\hat{y}$", ha="center", fontsize=11.5, fontweight="bold")

    # 自反馈 -5（上方回绕）
    line(ax, [14.75, 14.75, 14.25], [y0, 5.65, 5.65])
    draw_box(ax, 13.7, 5.65, 0.95, 0.56, r"$5$", fc="#FEF3C7", ec="#B45309", fontsize=11)
    line(ax, [13.2, 12.55], [5.65, 5.65])
    arrow(ax, 12.55, 5.65, 12.55, y0 + 0.28)
    ax.text(12.30, y0 + 0.50, "−", ha="center", fontsize=13, fontweight="bold")

    # 输出误差求和点：y(t) - y_hat(t)
    y_err = 1.25
    ax.text(15.75, y_err, r"$y(t)$", ha="center", va="center", fontsize=12, fontweight="bold", color=obs_col)
    arrow(ax, 15.25, y_err, 14.75 + 0.28, y_err, color=obs_col)
    ax.text(15.05, y_err + 0.26, "+", ha="center", fontsize=12, fontweight="bold", color=obs_col)

    arrow(ax, 14.75, y0, 14.75, y_err + 0.28, color=obs_col)
    ax.text(14.48, y_err + 0.50, "−", ha="center", fontsize=13, fontweight="bold", color=obs_col)
    draw_sum(ax, 14.75, y_err)

    # 输出误差总线向左分给 h3, h2, h1
    line(ax, [14.47, 3.5], [y_err, y_err], color=obs_col)
    ax.text(13.2, y_err - 0.42, r"$y - \hat{y} = x_3 - \hat{x}_3$", ha="center", fontsize=11, color=obs_col, fontweight="bold")

    # h3 = 93.5 -> 求和点 3 (+)
    draw_dot(ax, 12.55, y_err)
    arrow(ax, 12.55, y_err, 12.55, 2.35, color=obs_col)
    draw_box(ax, 12.55, 2.75, 1.6, 0.62, r"$h_3 = 93.5$", fc="#F5F3FF", ec=obs_col, fontsize=11)
    arrow(ax, 12.55, 3.08, 12.55, y0 - 0.28, color=obs_col)
    ax.text(12.30, y0 - 0.50, "+", ha="center", fontsize=13, fontweight="bold", color=obs_col)

    # h2 = 563.75 -> 求和点 2 (+)
    draw_dot(ax, 8.2, y_err)
    arrow(ax, 8.2, y_err, 8.2, 2.35, color=obs_col)
    draw_box(ax, 8.2, 2.75, 1.8, 0.62, r"$h_2 = 563.75$", fc="#F5F3FF", ec=obs_col, fontsize=11)
    arrow(ax, 8.2, 3.08, 8.2, y0 - 0.28, color=obs_col)
    ax.text(7.95, y0 - 0.50, "+", ha="center", fontsize=13, fontweight="bold", color=obs_col)

    # h1 = 777.6 -> 求和点 1 (+)
    arrow(ax, 3.5, y_err, 3.5, 2.35, color=obs_col)
    draw_box(ax, 3.5, 2.75, 1.7, 0.62, r"$h_1 = 777.6$", fc="#F5F3FF", ec=obs_col, fontsize=11)
    arrow(ax, 3.5, 3.08, 3.5, y0 - 0.28, color=obs_col)
    ax.text(3.25, y0 - 0.50, "+", ha="center", fontsize=13, fontweight="bold", color=obs_col)


    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "fig4_1_observer_block.png"), dpi=300, bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(out_dir, "fig4_1_observer_block.svg"), bbox_inches="tight", facecolor="white")
    plt.close(fig)

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", default="figures_preview", help="Output directory for block diagrams")
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    configure_fonts()
    draw_fig1_1(args.out_dir)
    draw_fig3_1(args.out_dir)
    draw_fig4_1(args.out_dir)
    print(f"BLOCK_DIAGRAMS_GENERATED=PASS ({os.path.abspath(args.out_dir)})")

if __name__ == "__main__":
    main()
