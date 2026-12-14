"""
生成户外跑步伴随飞行机器人的 3D 等轴测部件拆解动图与关键帧截图：
  docs/runner_exploded_view.gif
  docs/runner_exploded_snapshot.png

展示从“完整组装”平滑拆解为 10 组核心子部件（含 80/115 cm 流线气囊、
CoB 共线碳纤维侧臂、矢量倾转舵机与 1103 无刷涵道、前向路况探测相机、
后向跑者跟随相机、ESP32-S3 主控与双电调、流线腹舱、2S 锂电、160 g 快拆软水袋）。
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
from typing import List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Ellipse, FancyBboxPatch, Polygon
import numpy as np

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "Noto Sans SC", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def ease_in_out(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def iso_proj(x: float, y: float, z: float) -> Tuple[float, float]:
    """等轴测投影：X 向右下前飞方向，Y 向右上侧翼方向，Z 向上。"""
    ang = math.radians(28.0)
    sx = (x - y) * math.cos(ang)
    sy = z + (x + y) * math.sin(ang) * 0.56
    return sx, sy


def draw_iso_box(
    ax: plt.Axes,
    cx: float, cy: float, cz: float,
    dx: float, dy: float, dz: float,
    top_col: str, left_col: str, right_col: str,
    edge_col: str = "#cbd5e1", lw: float = 0.9, alpha: float = 0.96, zorder: int = 10,
) -> None:
    hx, hy, hz = dx * 0.5, dy * 0.5, dz * 0.5
    p001 = iso_proj(cx - hx, cy - hy, cz + hz)
    p101 = iso_proj(cx + hx, cy - hy, cz + hz)
    p111 = iso_proj(cx + hx, cy + hy, cz + hz)
    p011 = iso_proj(cx - hx, cy + hy, cz + hz)
    p000 = iso_proj(cx - hx, cy - hy, cz - hz)
    p100 = iso_proj(cx + hx, cy - hy, cz - hz)
    p110 = iso_proj(cx + hx, cy + hy, cz - hz)

    for pts, col in [([p001, p101, p111, p011], top_col),
                     ([p001, p000, p100, p101], left_col),
                     ([p101, p100, p110, p111], right_col)]:
        ax.add_patch(Polygon(pts, closed=True, facecolor=col, edgecolor=edge_col, lw=lw, alpha=alpha, zorder=zorder))


def draw_torpedo_hull(ax: plt.Axes, cx: float, cy: float, cz: float, rx: float, rz: float,
                      highlight: bool, zorder: int = 28) -> None:
    """绘制流线型鱼雷气囊主体、高光带与十字空气动力尾翼。"""
    px, py = iso_proj(cx, cy, cz)
    # 尾翼（X 负向尾部）
    for dx_f, dz_f, col in [(-rx * 0.72, rz * 0.62, "#0d9488"), (-rx * 0.72, -rz * 0.58, "#0f766e")]:
        p1 = iso_proj(cx + dx_f - 0.16, cy, cz)
        p2 = iso_proj(cx + dx_f + 0.14, cy, cz)
        p3 = iso_proj(cx + dx_f - 0.18, cy, cz + dz_f)
        ax.add_patch(Polygon([p1, p2, p3], closed=True, facecolor=col, edgecolor="#5eead4", lw=0.9, alpha=0.9, zorder=zorder - 1))

    # 主气囊（流线椭圆 + 上方金属感高光）
    ec = "#fbbf24" if highlight else "#5eead4"
    lw = 2.2 if highlight else 1.4
    ax.add_patch(Ellipse((px, py), width=rx * 2.15, height=rz * 2.05, angle=14,
                         facecolor="#0f5143", edgecolor=ec, lw=lw, alpha=0.86, zorder=zorder))
    ax.add_patch(Ellipse((px - 0.08, py + rz * 0.30), width=rx * 1.45, height=rz * 0.62, angle=14,
                         facecolor="#2dd4bf", edgecolor="none", alpha=0.22, zorder=zorder + 1))


def draw_ducted_thruster(ax: plt.Axes, cx: float, cy: float, cz: float,
                         tilt_rad: float, prop_phase: float, highlight: bool, zorder: int = 22) -> None:
    """绘制铜线定子 + 银色转铃 + 涵道外环 + 旋转三叶桨。"""
    px, py = iso_proj(cx, cy, cz)
    ec = "#fbbf24" if highlight else "#e2e8f0"
    # 涵道外圈
    ax.add_patch(Circle((px, py), 0.25, facecolor="#1e293b", edgecolor=ec, lw=2.0 if highlight else 1.3, zorder=zorder))
    ax.add_patch(Circle((px, py), 0.20, facecolor="#090d16", edgecolor="#475569", lw=0.8, zorder=zorder + 1))
    # 铜线绕组定子芯
    ax.add_patch(Circle((px - 0.03, py), 0.085, facecolor="#c2410c", edgecolor="#fdba74", lw=0.8, zorder=zorder + 2))
    ax.add_patch(Circle((px + 0.01, py), 0.055, facecolor="#cbd5e1", edgecolor="#ffffff", lw=0.7, zorder=zorder + 3))
    # 旋转三叶桨
    for b in range(3):
        ang = prop_phase + b * (2.0 * math.pi / 3.0) + tilt_rad * 0.3
        bx = px + 0.17 * math.cos(ang)
        by = py + 0.17 * math.sin(ang)
        ax.plot([px, bx], [py, by], color="#fbbf24", lw=2.1, solid_capstyle="round", zorder=zorder + 4)


def draw_water_pouch(ax: plt.Axes, cx: float, cy: float, cz: float, highlight: bool, zorder: int = 12) -> None:
    """绘制 160 g 磁吸快拆软体饮水袋 + 咬嘴。"""
    px, py = iso_proj(cx, cy, cz)
    ec = "#fbbf24" if highlight else "#7dd3fc"
    lw = 2.0 if highlight else 1.3
    pouch = FancyBboxPatch((px - 0.24, py - 0.30), 0.48, 0.54, boxstyle="round,pad=0.05",
                           facecolor="#0284c7", edgecolor=ec, lw=lw, alpha=0.92, zorder=zorder)
    ax.add_patch(pouch)
    # 顶部磁吸快拆扣 + 饮水嘴
    ax.add_patch(FancyBboxPatch((px - 0.11, py + 0.25), 0.22, 0.09, boxstyle="round,pad=0.01",
                                facecolor="#f59e0b", edgecolor="#fef3c7", lw=0.9, zorder=zorder + 1))
    ax.text(px, py - 0.03, "160g\n水袋", color="#f8fafc", fontsize=7.2, fontweight="bold",
            ha="center", va="center", zorder=zorder + 2)


def draw_callout(
    ax: plt.Axes,
    anchor3d: Tuple[float, float, float],
    text_xy: Tuple[float, float],
    title: str,
    subtitle: str,
    col: str,
    alpha: float,
    highlight: bool,
    align_right: bool,
) -> None:
    if alpha <= 0.02:
        return
    ax_pt = iso_proj(*anchor3d)
    tx, ty = text_xy
    elbow_x = tx + (0.28 if align_right else -0.28)
    ax.plot([ax_pt[0], elbow_x, tx], [ax_pt[1], ty, ty],
            color="#fbbf24" if highlight else col, lw=1.6 if highlight else 1.0,
            alpha=alpha * 0.9, zorder=40)
    ax.scatter([ax_pt[0]], [ax_pt[1]], s=28 if highlight else 16,
               color="#fbbf24" if highlight else col, alpha=alpha, zorder=41)

    ha = "right" if align_right else "left"
    txt_x = tx - 0.07 if align_right else tx + 0.07
    ax.text(
        txt_x, ty,
        f"{title}\n{subtitle}",
        color="#f8fafc" if highlight else "#e2e8f0",
        fontsize=7.7 if highlight else 7.2,
        fontweight="bold" if highlight else "normal",
        ha=ha, va="center", alpha=alpha,
        bbox=dict(
            boxstyle="round,pad=0.30",
            facecolor="#1e293b" if highlight else "#0f172a",
            edgecolor="#fbbf24" if highlight else col,
            lw=1.5 if highlight else 0.85,
            alpha=0.93 * alpha,
        ),
        zorder=42,
    )


def main() -> None:
    ffmpeg_bin = shutil.which("ffmpeg")
    if ffmpeg_bin is None:
        raise RuntimeError("未找到 ffmpeg，请确认环境已安装。")

    os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
    fps = 15
    duration_s = 9.0
    total_frames = int(duration_s * fps)

    fig, ax = plt.subplots(figsize=(11.4, 6.8), dpi=110, facecolor="#080d16")
    fig.subplots_adjust(left=0.02, right=0.98, top=0.91, bottom=0.03)
    fig.canvas.draw()
    w_px, h_px = fig.canvas.get_width_height()

    out_gif = os.path.join(ROOT, "docs", "runner_exploded_view.gif")
    out_snap = os.path.join(ROOT, "docs", "runner_exploded_snapshot.png")

    cmd = [
        ffmpeg_bin, "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{w_px}x{h_px}", "-r", str(fps), "-i", "-",
        "-vf", "split[s0][s1];[s0]palettegen=max_colors=128[p];[s1][p]paletteuse=dither=bayer",
        out_gif,
    ]

    subsystems = [
        "流线气囊与浮力配平",
        "前飞探路 & 后向锁人双摄",
        "CoB 共线侧翼 + 1103 矢量涵道",
        "飞控核心 & 2S 动力系统",
        "160g 快拆水袋（Physical HRI）",
    ]

    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    try:
        for f_idx in range(total_frames):
            t = f_idx / fps
            if t < 1.1:
                e = 0.0
            elif t < 2.8:
                e = ease_in_out((t - 1.1) / 1.7)
            elif t < 7.5:
                e = 1.0
            else:
                e = 1.0 - ease_in_out((t - 7.5) / 1.5)

            active_idx = -1
            if e > 0.95:
                active_idx = int((t - 2.8) / 0.94) % len(subsystems)

            ax.clear()
            ax.set_facecolor("#080d16")
            ax.set_xlim(-5.25, 5.25)
            ax.set_ylim(-3.65, 3.35)
            ax.set_aspect("equal")
            ax.axis("off")

            # 地面参考网格
            for g in np.linspace(-2.0, 2.0, 9):
                p1, p2 = iso_proj(g, -2.0, -2.55), iso_proj(g, 2.0, -2.55)
                ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color="#162032", lw=0.75, zorder=1)
                p3, p4 = iso_proj(-2.0, g, -2.55), iso_proj(2.0, g, -2.55)
                ax.plot([p3[0], p4[0]], [p3[1], p4[1]], color="#162032", lw=0.75, zorder=1)

            # 1. 流线型氦气囊主体（向上升起）
            env_z = 0.65 + 1.25 * e
            draw_torpedo_hull(ax, 0.0, 0.0, env_z, rx=1.45, rz=0.52, highlight=(active_idx == 0), zorder=32)

            # 2. 前向探路相机（+X 向前滑出） & 后向跟人相机（-X 向后滑出）
            fcam_x = 1.10 + 0.95 * e
            draw_iso_box(ax, fcam_x, 0.0, 0.25, 0.30, 0.28, 0.24,
                         "#38bdf8", "#0284c7", "#0369a1",
                         "#fbbf24" if active_idx == 1 else "#e2e8f0", zorder=35)
            rcam_x = -1.05 - 0.85 * e
            draw_iso_box(ax, rcam_x, 0.0, 0.18, 0.28, 0.26, 0.22,
                         "#a78bfa", "#7c3aed", "#5b21b6",
                         "#fbbf24" if active_idx == 1 else "#e2e8f0", zorder=20)

            # 3. CoB 共线碳纤维侧翼挂臂（微抬）
            boom_z = 0.42 + 0.38 * e
            draw_iso_box(ax, 0.05, 0.0, boom_z, 0.22, 1.95 + 0.5 * e, 0.08,
                         "#475569", "#334155", "#1e293b",
                         "#fbbf24" if active_idx == 2 else "#94a3b8", zorder=26)

            # 4. 两侧矢量倾转舵机 + 1103 无刷涵道（向 ±Y 外侧拆开）
            spread_y = 1.05 + 0.72 * e
            prop_phase = t * 18.0
            tilt_demo = 0.35 * math.sin(t * 3.0) if active_idx == 2 else 0.15
            # 左/右舵机座
            draw_iso_box(ax, 0.05, -spread_y + 0.16, boom_z, 0.22, 0.18, 0.16,
                         "#f59e0b", "#d97706", "#92400e", zorder=24)
            draw_iso_box(ax, 0.05, spread_y - 0.16, boom_z, 0.22, 0.18, 0.16,
                         "#f59e0b", "#d97706", "#92400e", zorder=29)
            # 左/右 1103 涵道
            draw_ducted_thruster(ax, 0.18, -spread_y - 0.12 * e, boom_z, tilt_demo, prop_phase, active_idx == 2, zorder=23)
            draw_ducted_thruster(ax, 0.18, spread_y + 0.12 * e, boom_z, tilt_demo, prop_phase + 1.0, active_idx == 2, zorder=30)

            # 5. 飞控板（ESP32-S3 + IMU） & 2× 12A 无刷电调（放在右侧 -Y 方便右列标注无交叉）
            fc_z = -0.22 - 0.12 * e
            draw_iso_box(ax, 0.05, 0.0, fc_z, 0.82, 0.60, 0.07,
                         "#10b981", "#059669", "#047857",
                         "#fbbf24" if active_idx == 3 else "#6ee7b7", zorder=18)
            draw_iso_box(ax, -0.05, 0.0, fc_z + 0.07 + 0.18 * e, 0.30, 0.26, 0.08,
                         "#e2e8f0", "#94a3b8", "#64748b", zorder=19)
            draw_iso_box(ax, 0.12, -0.45 - 0.45 * e, fc_z - 0.04, 0.34, 0.22, 0.06,
                         "#3b82f6", "#1d4ed8", "#1e3a8a",
                         "#fbbf24" if active_idx == 3 else "#93c5fd", zorder=21)

            # 6. 流线碳纤腹舱 & 2S 650mAh 锂电
            pod_z = -0.46 - 0.38 * e
            draw_iso_box(ax, 0.05, 0.0, pod_z, 0.92, 0.54, 0.14,
                         "#334155", "#1e293b", "#0f172a", "#64748b", alpha=0.88, zorder=15)
            batt_z = pod_z - 0.20 - 0.32 * e
            draw_iso_box(ax, 0.0, 0.0, batt_z, 0.72, 0.38, 0.16,
                         "#ef4444", "#b91c1c", "#7f1d1d",
                         "#fbbf24" if active_idx == 3 else "#fca5a5", zorder=14)

            # 7. 160g 磁吸快拆软体饮水袋（进一步下移拉出清晰间隙）
            pouch_z = -0.82 - 1.32 * e
            draw_water_pouch(ax, 0.12, -0.15, pouch_z, highlight=(active_idx == 4), zorder=12)

            # 中心垂直爆炸轴参考虚线
            if e > 0.05:
                top_p = iso_proj(0.0, 0.0, env_z - 0.35)
                bot_p = iso_proj(0.12, -0.15, pouch_z + 0.30)
                ax.plot([top_p[0], bot_p[0]], [top_p[1], bot_p[1]], color="#475569", ls=":", lw=1.2, alpha=e, zorder=5)

            # -------- 左右两侧工程标注（严格顺着等轴测象限排布，零交叉） --------
            ca = max(0.0, min(1.0, (e - 0.45) / 0.55))
            # 左列标注
            draw_callout(ax, (-0.35, 0.15, env_z + 0.30), (-3.15, 2.55),
                         "1. 流线低阻氦气囊 + 十字尾翼", "drag_xy=0.17 | 提供约 400g 被动浮力",
                         "#5eead4", ca, active_idx == 0, align_right=True)
            draw_callout(ax, (0.18, spread_y + 0.12 * e, boom_z), (-3.15, 1.42),
                         "2. 左/右 1103 无刷涵道 + 倾转舵机", "1.85N 冲刺推力 + 托举水袋升力",
                         "#fbbf24", ca, active_idx == 2, align_right=True)
            draw_callout(ax, (0.05, 0.35, boom_z), (-3.15, 0.30),
                         "3. CoB 共线碳纤维侧翼挂臂", "垂直力臂 l_t 缩至 3cm（抬头角 <3°）",
                         "#94a3b8", ca, active_idx == 2, align_right=True)
            draw_callout(ax, (rcam_x, 0.0, 0.18), (-3.05, -0.88),
                         "4. 后向高速追踪相机 (95° FOV)", "α-β 速度预测 + 1.8m 稳距领航",
                         "#a78bfa", ca, active_idx == 1, align_right=True)
            draw_callout(ax, (0.12, -0.15, pouch_z), (-2.95, -2.25),
                         "5. 160g 磁吸快拆软体饮水袋", "取水瞬间撤销升力偏置（跳变 ~0.00m）",
                         "#38bdf8", ca, active_idx == 4, align_right=True)

            # 右列标注
            draw_callout(ax, (fcam_x, 0.0, 0.25), (2.95, 2.25),
                         "6. 前向路况探测视觉 / ToF 模组", "平飞实时扫视前方积水、台阶与行人",
                         "#38bdf8", ca, active_idx == 1, align_right=False)
            draw_callout(ax, (0.12, -0.45 - 0.45 * e, fc_z - 0.04), (2.95, 0.95),
                         "7. 2× 12A BLHeli 无刷电调", "驱动 1103 无刷电机快速加减速制动",
                         "#60a5fa", ca, active_idx == 3, align_right=False)
            draw_callout(ax, (0.25, -0.10, fc_z + 0.05), (2.95, -0.25),
                         "8. ESP32-S3 + IMU 飞控核心", "1.1Hz ZV 整形 + 1.1m 急停反推刹车",
                         "#34d399", ca, active_idx == 3, align_right=False)
            draw_callout(ax, (0.15, -0.10, batt_z), (2.95, -1.45),
                         "9. 流线腹舱 + 2S 650mAh 锂电", "空机 420g + 饮水袋 160g（总起飞 580g）",
                         "#f87171", ca, active_idx == 3, align_right=False)

            # 顶部标题
            phase_txt = (
                "组装整机状态（空机 420g + 水袋 160g）"
                if e < 0.1
                else ("部件平滑拆解中..." if e < 0.98 else f"子系统拆解：{subsystems[max(0, active_idx)]}")
            )
            fig.suptitle(
                f"户外跑步伴随机器人（递水 + 前飞探路）三维部件拆解   [{phase_txt}]",
                color="#f1f5f9", fontsize=12.4, fontweight="bold", y=0.96,
            )

            # 底部浮力/载荷配比条
            ax.add_patch(FancyBboxPatch((-3.85, -3.45), 7.7, 0.36, boxstyle="round,pad=0.04",
                                        facecolor="#131c2e", edgecolor="#334155", lw=1.0, zorder=50))
            ax.add_patch(FancyBboxPatch((-3.85, -3.45), 7.7 * (400.0 / 580.0), 0.36, boxstyle="round,pad=0.04",
                                        facecolor="#059669", edgecolor="none", alpha=0.88, zorder=51))
            ax.text(0.0, -3.27,
                    "氦气被动浮力托举空机 (~400g / 420g)   |   矢量倾转涵道主动托举 160g 软水袋（取走即归零不弹飞）",
                    color="#f8fafc", fontsize=8.0, fontweight="bold", ha="center", va="center", zorder=52)

            fig.canvas.draw()
            rgb = np.asarray(fig.canvas.buffer_rgba(), dtype=np.uint8)[:, :, :3].copy()

            if f_idx == int(4.5 * fps):
                fig.savefig(out_snap, facecolor=fig.get_facecolor(), dpi=130)

            assert proc.stdin is not None
            proc.stdin.write(rgb.tobytes())
    finally:
        if proc.stdin is not None:
            proc.stdin.close()
        stderr = proc.stderr.read().decode("utf-8", errors="ignore") if proc.stderr else ""
        ret = proc.wait()
        plt.close(fig)
        if ret != 0:
            raise RuntimeError(f"ffmpeg 导出失败 (code {ret}): {stderr}")

    print(f"Saved exploded GIF -> {out_gif} ({os.path.getsize(out_gif) // 1024} KB)")
    print(f"Saved snapshot     -> {out_snap}")


if __name__ == "__main__":
    main()
