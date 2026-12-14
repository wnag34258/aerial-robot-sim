"""闭环回归测试：验证 2.8 m/s S 型弯道追跑与跑者急停防撞边界。"""

import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from sim.runner_dynamics import HybridRunnerBlimp6DOF  # noqa: E402
from tracker.predictive_servo import AdaptiveZVShaper, PredictiveRunnerServo  # noqa: E402


class TestRunningFollower(unittest.TestCase):
    def test_hybrid_blimp_tracks_2_8_mps_runner_with_turn_and_stop(self) -> None:
        plant = HybridRunnerBlimp6DOF()
        shaper = AdaptiveZVShaper(fn_hz=plant.cfg.fn_hz, zeta=plant.cfg.zeta, dt_sec=0.02)
        servo = PredictiveRunnerServo(desired_dist_m=1.80, person_height_scale=0.75)

        dt = 0.01
        steps = int(12.0 / dt)
        px, py = 1.8, 0.0
        dists = []
        max_pitch_deg = 0.0
        surge_cmd, heave_cmd, yaw_cmd = 0.0, 0.59, 0.0

        for k in range(steps):
            t = k * dt
            # 0-2s 起跑加速到 2.8 m/s，2-9s 弯道巡航，9-12s 减速急停
            if t < 2.0:
                v_run = 2.8 * (t / 2.0)
            elif t < 9.0:
                v_run = 2.8
            else:
                v_run = max(0.0, 2.8 * (1.0 - (t - 9.0) / 1.2))
            heading = 0.35 * math.sin(0.35 * t) if t > 2.0 else 0.0
            px += v_run * math.cos(heading) * dt
            py += v_run * math.sin(heading) * dt

            if k % 2 == 0:  # 模拟 50 Hz 视觉帧率更新
                dx, dy = px - plant.x, py - plant.y
                dist = math.hypot(dx, dy)
                bearing = math.atan2(dy, dx)
                rel_yaw = math.atan2(math.sin(bearing - plant.yaw), math.cos(bearing - plant.yaw))
                cx = 0.5 - rel_yaw / math.radians(95.0)
                bbox_h = 0.75 / max(0.4, dist)
                cmd = servo.update(cx, 0.5, bbox_h, plant.speed_mps(), plant.z, plant.vz, 0.02)
                surge_cmd = shaper.step(cmd.surge_cmd)
                heave_cmd = cmd.heave_cmd
                yaw_cmd = cmd.yaw_cmd

            plant.step(surge_cmd, heave_cmd, yaw_cmd, dt)
            max_pitch_deg = max(max_pitch_deg, abs(math.degrees(plant.pitch)))
            if t > 3.0:
                dists.append(math.hypot(px - plant.x, py - plant.y))

        mean_dist = sum(dists) / len(dists)
        min_dist = min(dists)
        print(
            f"\n[Runner Verification] Mean follow dist={mean_dist:.2f}m (target 1.80m), "
            f"Min dist={min_dist:.2f}m, Max pitch={max_pitch_deg:.2f} deg"
        )
        self.assertLess(abs(mean_dist - 1.80), 0.35)
        self.assertGreater(min_dist, 0.75)  # 跑者急停时保证不追尾
        self.assertLess(max_pitch_deg, 8.0) # 共线侧翼布局压低急加速抬头角


if __name__ == "__main__":
    unittest.main()
