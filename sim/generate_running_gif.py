"""
生成跑步伴随飞艇对比动图、关键帧与三联基准曲线图：
  docs/running_follower_demo.gif
  docs/running_follower_snapshot.png
  docs/running_benchmark.png

对比两组构型在 2.8 m/s S 型跑动 + 急停场景下的表现：
  (A) 常规室内漫步飞艇（球状高阻、底部 22 cm 力臂、推力 0.56 N）
  (B) 流线共线矢量混动飞艇 + alpha-beta 速度预测前馈
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Ellipse, Polygon, Wedge
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from sim.runner_dynamics import HybridRunnerBlimp6DOF, RunnerBlimpConfig  # noqa: E402
from tracker.predictive_servo import AdaptiveZVShaper, PredictiveRunnerServo  # noqa: E402


def simulate_comparison(duration_s: float = 12.0, dt: float = 0.01) -> Dict[str, List[float]]:
    steps = int(duration_s / dt)

    # 构型 A：常规室内漫步参数（推力 0.56 N，阻尼 0.36，力臂 0.22 m）
    walk_cfg = RunnerBlimpConfig(
        mass_kg=0.324, buoyancy_kg=0.360, net_buoyancy_n=-0.02, added_mass_kg=0.12,
        fn_hz=0.85, zeta=0.12, thruster_z_arm=0.22,
        max_surge_thrust_n=0.56, max_heave_thrust_n=0.50, max_yaw_torque_nm=0.08,
        drag_xy=0.36, drag_z=0.42,
    )
    blimp_walk = HybridRunnerBlimp6DOF(walk_cfg)
    servo_walk = PredictiveRunnerServo(desired_dist_m=1.80)

    # 构型 B：流线降阻 + 共线矢量倾转混动构型
    blimp_run = HybridRunnerBlimp6DOF()
    shaper_run = AdaptiveZVShaper(fn_hz=blimp_run.cfg.fn_hz, zeta=blimp_run.cfg.zeta, dt_sec=dt * 2)
    servo_run = PredictiveRunnerServo(desired_dist_m=1.80)

    px, py = 1.8, 0.0
    hist: Dict[str, List[float]] = {
        "t": [], "rx": [], "ry": [], "r_spd": [],
        "wx": [], "wy": [], "wz": [], "wyaw": [], "wpitch": [], "w_spd": [], "w_dist": [],
        "hx": [], "hy": [], "hz": [], "hyaw": [], "hpitch": [], "h_spd": [], "h_dist": [],
    }

    w_s, w_h, w_y = 0.0, 0.04, 0.0
    h_s, h_h, h_y = 0.0, 0.59, 0.0

    for k in range(steps):
        t = k * dt
        if t < 2.0:
            v_run = 2.8 * (t / 2.0)
        elif t < 9.0:
            v_run = 2.8
        else:
            v_run = max(0.0, 2.8 * (1.0 - (t - 9.0) / 1.2))
        heading = 0.35 * math.sin(0.35 * t) if t > 2.0 else 0.0
        px += v_run * math.cos(heading) * dt
        py += v_run * math.sin(heading) * dt

        if k % 2 == 0:
            # 常规漫步飞艇控制更新
            dxw, dyw = px - blimp_walk.x, py - blimp_walk.y
            dw = math.hypot(dxw, dyw)
            byw = math.atan2(dyw, dxw)
            ryw = math.atan2(math.sin(byw - blimp_walk.yaw), math.cos(byw - blimp_walk.yaw))
            cw = servo_walk.update(0.5 - ryw / math.radians(95.0), 0.5, 0.75 / max(0.4, dw),
                                   blimp_walk.speed_mps(), blimp_walk.z, blimp_walk.vz, 0.02)
            w_s = cw.surge_cmd
            w_h = max(-1.0, min(1.0, 0.9 * (1.45 - blimp_walk.z) - 0.45 * blimp_walk.vz + 0.04))
            w_y = cw.yaw_cmd

            # 混动矢量飞艇控制 + ZV 整形更新
            dxh, dyh = px - blimp_run.x, py - blimp_run.y
            dh = math.hypot(dxh, dyh)
            byh = math.atan2(dyh, dxh)
            ryh = math.atan2(math.sin(byh - blimp_run.yaw), math.cos(byh - blimp_run.yaw))
            ch = servo_run.update(0.5 - ryh / math.radians(95.0), 0.5, 0.75 / max(0.4, dh),
                                  blimp_run.speed_mps(), blimp_run.z, blimp_run.vz, 0.02)
            h_s = shaper_run.step(ch.surge_cmd)
            h_h = ch.heave_cmd
            h_y = ch.yaw_cmd

        blimp_walk.step(w_s, w_h, w_y, dt)
        blimp_run.step(h_s, h_h, h_y, dt)

        hist["t"].append(t)
        hist["rx"].append(px); hist["ry"].append(py); hist["r_spd"].append(v_run)
        hist["wx"].append(blimp_walk.x); hist["wy"].append(blimp_walk.y); hist["wz"].append(blimp_walk.z)
        hist["wyaw"].append(math.degrees(blimp_walk.yaw)); hist["wpitch"].append(math.degrees(blimp_walk.pitch))
        hist["w_spd"].append(blimp_walk.speed_mps()); hist["w_dist"].append(math.hypot(px - blimp_walk.x, py - blimp_walk.y))
        hist["hx"].append(blimp_run.x); hist["hy"].append(blimp_run.y); hist["hz"].append(blimp_run.z)
        hist["hyaw"].append(math.degrees(blimp_run.yaw)); hist["hpitch"].append(math.degrees(blimp_run.pitch))
        hist["h_spd"].append(blimp_run.speed_mps()); hist["h_dist"].append(math.hypot(px - blimp_run.x, py - blimp_run.y))

    return hist


def save_benchmark_chart(hist: Dict[str, List[float]]) -> None:
    plt.style.use("seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "ggplot")
    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.3), dpi=180)

    axes[0].plot(hist["t"], hist["r_spd"], "k--", lw=1.8, label="Runner Speed (2.8 m/s)")
    axes[0].plot(hist["t"], hist["w_spd"], "#d62728", lw=1.7, label="Old Walking Blimp")
    axes[0].plot(hist["t"], hist["h_spd"], "#10b981", lw=2.0, label="Hybrid Runner Blimp")
    axes[0].set_title("Speed Matching (Jog / Sprint / Stop)", fontweight="bold")
    axes[0].set_xlabel("Time (s)"); axes[0].set_ylabel("Speed (m/s)")
    axes[0].legend(fontsize=8.5)

    axes[1].plot(hist["t"], hist["w_dist"], "#d62728", lw=1.7, label="Old Blimp (Falls Behind!)")
    axes[1].plot(hist["t"], hist["h_dist"], "#10b981", lw=2.0, label="Hybrid Blimp (Locks ~1.8m)")
    axes[1].axhline(1.8, color="#64748b", ls=":", lw=1.2, label="Target 1.80 m")
    axes[1].set_title("Following Distance Error", fontweight="bold")
    axes[1].set_xlabel("Time (s)"); axes[1].set_ylabel("Distance to Runner (m)")
    axes[1].legend(fontsize=8.5)

    axes[2].plot(hist["t"], hist["wpitch"], "#d62728", lw=1.6, label="Old Blimp (22cm arm)")
    axes[2].plot(hist["t"], hist["hpitch"], "#10b981", lw=2.0, label="CoB-Aligned Hybrid (3cm arm)")
    axes[2].set_title("Sprint Pitch Tilt Comparison", fontweight="bold")
    axes[2].set_xlabel("Time (s)"); axes[2].set_ylabel("Pitch (deg)")
    axes[2].legend(fontsize=8.5)

    fig.suptitle("Running-Follower Blimp: Vectored-Thrust + Alpha-Beta Velocity Feedforward Benchmark",
                 fontsize=12.5, fontweight="bold", y=1.02)
    plt.tight_layout()
    out_png = os.path.join(ROOT, "docs", "running_benchmark.png")
    fig.savefig(out_png, bbox_inches="tight", dpi=180)
    plt.close(fig)
    print(f"Saved runner benchmark -> {out_png}")


def main() -> None:
    ffmpeg_bin = shutil.which("ffmpeg")
    if ffmpeg_bin is None:
        raise RuntimeError("ffmpeg not found in PATH.")

    os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
    hist = simulate_comparison(duration_s=12.0, dt=0.01)
    save_benchmark_chart(hist)

    fps = 15
    total_frames = int(12.0 * fps)
    step_stride = max(1, int(round((1.0 / fps) / 0.01)))

    fig, (ax_top, ax_bot) = plt.subplots(2, 1, figsize=(10.5, 6.2), dpi=100, facecolor="#10151e",
                                         gridspec_kw={"height_ratios": [1.35, 1.0], "hspace": 0.28})
    fig.subplots_adjust(left=0.07, right=0.97, top=0.90, bottom=0.09)
    fig.canvas.draw()
    w_px, h_px = fig.canvas.get_width_height()

    out_gif = os.path.join(ROOT, "docs", "running_follower_demo.gif")
    out_snap = os.path.join(ROOT, "docs", "running_follower_snapshot.png")

    cmd = [
        ffmpeg_bin, "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{w_px}x{h_px}", "-r", str(fps), "-i", "-",
        "-vf", "split[s0][s1];[s0]palettegen=max_colors=128[p];[s1][p]paletteuse=dither=bayer",
        out_gif,
    ]

    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    try:
        for f_idx in range(total_frames):
            k = min(f_idx * step_stride, len(hist["t"]) - 1)
            t = hist["t"][k]
            rx, ry, rspd = hist["rx"][k], hist["ry"][k], hist["r_spd"][k]

            # 上图：俯视追跑轨迹（视角跟随跑者移动）
            ax = ax_top
            ax.clear()
            ax.set_facecolor("#161d29")
            ax.set_xlim(rx - 10.5, rx + 2.5)
            ax.set_ylim(ry - 2.8, ry + 2.8)
            ax.set_aspect("equal", adjustable="box")
            ax.set_ylabel("Room Y (m)", color="#d8dee9", fontsize=8.5)
            ax.set_title(f"Top-Down Sprint Pursuit (t = {t:.1f} s  |  Runner Speed = {rspd:.2f} m/s)",
                         color="#eceff4", fontsize=10.5, fontweight="bold")
            ax.tick_params(colors="#81a1c1", labelsize=7.5)
            ax.grid(True, color="#252f40", lw=0.7)

            # 轨迹线
            ax.plot(hist["rx"][:k + 1], hist["ry"][:k + 1], color="#fbbf24", ls="--", lw=1.6, label="Runner (2.8 m/s)")
            ax.plot(hist["wx"][:k + 1], hist["wy"][:k + 1], color="#f87171", lw=1.6, alpha=0.85, label="Old Walking Blimp (Stalls!)")
            ax.plot(hist["hx"][:k + 1], hist["hy"][:k + 1], color="#34d399", lw=2.2, label="Hybrid Runner Blimp (Locks ~1.8m)")

            # Runner dot
            ax.add_patch(Circle((rx, ry), 0.22, facecolor="#fbbf24", edgecolor="#eceff4", lw=1.5, zorder=6))
            ax.text(rx, ry + 0.40, "Runner", color="#fbbf24", fontsize=8.5, ha="center", fontweight="bold")

            # Old Walking Blimp (Red)
            wx, wy, wyaw = hist["wx"][k], hist["wy"][k], hist["wyaw"][k]
            ax.add_patch(Ellipse((wx, wy), width=0.68, height=0.40, angle=wyaw,
                                 facecolor="#b91c1c", edgecolor="#fca5a5", lw=1.4, zorder=4))

            # Upgraded Hybrid Blimp (Green + 95 deg FOV cone)
            hx, hy, hyaw = hist["hx"][k], hist["hy"][k], hist["hyaw"][k]
            ax.add_patch(Wedge((hx, hy), r=2.4, theta1=hyaw - 47.5, theta2=hyaw + 47.5,
                               facecolor="#34d399", alpha=0.14, edgecolor="#34d399", lw=0.8, ls=":", zorder=2))
            ax.add_patch(Ellipse((hx, hy), width=0.84, height=0.38, angle=hyaw,
                                 facecolor="#059669", edgecolor="#eceff4", lw=1.6, zorder=5))

            ax.text(
                rx - 10.2, ry + 1.85,
                f"Old Blimp Dist: {hist['w_dist'][k]:.2f} m (v={hist['w_spd'][k]:.2f} m/s)\n"
                f"Hybrid Runner Dist: {hist['h_dist'][k]:.2f} m (v={hist['h_spd'][k]:.2f} m/s)",
                color="#eceff4", fontsize=8.2,
                bbox=dict(boxstyle="round,pad=0.3", facecolor="#1e2430", edgecolor="#34d399", lw=1.0),
            )
            ax.legend(loc="lower left", fontsize=8, facecolor="#1e2430", edgecolor="#4c566a", labelcolor="#eceff4")

            # 下图：侧视图（对比俯仰抬头角与前向配速投影区）
            ax = ax_bot
            ax.clear()
            ax.set_facecolor("#161d29")
            ax.set_xlim(rx - 10.5, rx + 2.5)
            ax.set_ylim(0.0, 2.4)
            ax.set_xlabel("Track Position X (m)", color="#d8dee9", fontsize=8.5)
            ax.set_ylabel("Height Z (m)", color="#d8dee9", fontsize=8.5)
            ax.tick_params(colors="#81a1c1", labelsize=7.5)
            ax.axhline(0.05, color="#3b4252", lw=1.5)

            # Runner silhouette
            ax.plot([rx, rx], [0.05, 1.35], color="#fbbf24", lw=4.0, solid_capstyle="round")
            ax.add_patch(Circle((rx, 1.50), 0.12, facecolor="#fbbf24", edgecolor="#eceff4", lw=1.3))

            # Old Blimp falling far behind with high pitch
            ax.add_patch(Ellipse((wx, hist["wz"][k]), width=0.68, height=0.38, angle=hist["wpitch"][k] * 1.5,
                                 facecolor="#b91c1c", edgecolor="#fca5a5", lw=1.3, alpha=0.85))
            ax.text(wx, hist["wz"][k] + 0.32, f"Old ({hist['wpitch'][k]:+.1f}°)", color="#fca5a5", fontsize=7.8, ha="center")

            # Hybrid Blimp gliding stably right behind runner
            hz_val = hist["hz"][k]
            ax.add_patch(Ellipse((hx, hz_val), width=0.84, height=0.36, angle=hist["hpitch"][k] * 1.5,
                                 facecolor="#059669", edgecolor="#eceff4", lw=1.5, zorder=5))
            ax.add_patch(Polygon([(hx + 0.40, hz_val), (rx - 0.25, hz_val + 0.18), (rx - 0.25, hz_val - 0.18)],
                                 closed=True, facecolor="#34d399", alpha=0.20, edgecolor="none", zorder=3))
            ax.text(hx, hz_val + 0.34, f"Hybrid ({hist['hpitch'][k]:+.1f}°)", color="#6ee7b7", fontsize=8.0, ha="center", fontweight="bold")

            fig.suptitle("Running-Follower Blimp: Why Hybrid Vectored-Thrust + Velocity Feedforward Keeps Up at 2.8 m/s",
                         color="#eceff4", fontsize=11.8, fontweight="bold", y=0.96)
            fig.canvas.draw()
            rgb = np.asarray(fig.canvas.buffer_rgba(), dtype=np.uint8)[:, :, :3].copy()

            if f_idx == int(6.0 * fps):
                fig.savefig(out_snap, facecolor=fig.get_facecolor(), dpi=120)

            assert proc.stdin is not None
            proc.stdin.write(rgb.tobytes())
    finally:
        if proc.stdin is not None:
            proc.stdin.close()
        stderr = proc.stderr.read().decode("utf-8", errors="ignore") if proc.stderr else ""
        ret = proc.wait()
        plt.close(fig)
        if ret != 0:
            raise RuntimeError(f"ffmpeg failed (code {ret}): {stderr}")

    print(f"Saved runner demo GIF   -> {out_gif} ({os.path.getsize(out_gif) // 1024} KB)")
    print(f"Saved runner snapshot   -> {out_snap}")


if __name__ == "__main__":
    main()
