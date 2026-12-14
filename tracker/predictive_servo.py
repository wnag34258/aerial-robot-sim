"""
跑步跟随预测伺服控制器（适配 2.5–3.5 m/s 动态追跑）：
1. 用 alpha-beta 滤波器从目标框高度反推跑者的相对速度与世界系配速；
2. 用空气阻力前馈直接匹配巡航推力，避免传统纯比例反馈被甩开；
3. 距离小于 1.10 m 时触发 SAFETY_BRAKE 反推急刹，防止跑者急停时追尾。
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class RunnerCommand:
    surge_cmd: float
    heave_cmd: float
    yaw_cmd: float
    est_runner_speed_mps: float
    mode: str


class AdaptiveZVShaper:
    """匹配混合动力跑步飞艇 1.10 Hz 摆动模态的双脉冲 ZV 整形器。"""

    def __init__(self, fn_hz: float = 1.10, zeta: float = 0.14, dt_sec: float = 0.02) -> None:
        wn = 2.0 * math.pi * fn_hz
        df = math.sqrt(1.0 - zeta * zeta)
        k_val = math.exp(-zeta * math.pi / df)
        self.a1 = 1.0 / (1.0 + k_val)
        self.a2 = k_val / (1.0 + k_val)
        td = math.pi / (wn * df)
        n = max(1, int(round(td / dt_sec)))
        self._buf: Deque[float] = deque([0.0] * n, maxlen=n)

    def step(self, raw_cmd: float) -> float:
        delayed = self._buf[0]
        self._buf.append(raw_cmd)
        return self.a1 * raw_cmd + self.a2 * delayed


class PredictiveRunnerServo:
    """基于 alpha-beta 速度估计与阻力前馈的跑步视觉伺服控制器。"""

    def __init__(self, desired_dist_m: float = 1.80, person_height_scale: float = 0.75) -> None:
        self.desired_dist_m = desired_dist_m
        self.person_height_scale = person_height_scale
        self._est_rel_dist: Optional[float] = None
        self._est_rel_vel: float = 0.0
        self._prev_ex: float = 0.0
        self.last_mode: str = "IDLE"

    def update(
        self,
        cx: Optional[float],
        cy: Optional[float],
        bbox_h: Optional[float],
        robot_speed_mps: float,
        robot_z_m: float,
        robot_vz_mps: float,
        dt_sec: float,
    ) -> RunnerCommand:
        dt = max(1e-3, min(dt_sec, 0.2))
        # 悬停高度保持：+0.59 偏置对应抵消约 100 g 剩余静重的矢量倾转升力
        heave_hold = clamp(0.85 * (1.45 - robot_z_m) - 0.50 * robot_vz_mps + 0.59, -1.0, 1.0)

        if cx is None or cy is None or bbox_h is None or bbox_h <= 0.02:
            self.last_mode = "TARGET_LOST_BRAKE"
            return RunnerCommand(
                surge_cmd=clamp(-0.6 * robot_speed_mps, -0.8, 0.0),
                heave_cmd=heave_hold,
                yaw_cmd=0.0,
                est_runner_speed_mps=0.0,
                mode=self.last_mode,
            )

        # 利用人体框高度倒数近似估算前后距离
        meas_dist = clamp(self.person_height_scale / bbox_h, 0.4, 8.0)

        # alpha-beta 追踪滤波：平滑估计当前间距与接近速率
        alpha, beta = 0.45, 0.12
        if self._est_rel_dist is None:
            self._est_rel_dist = meas_dist
            self._est_rel_vel = 0.0
        else:
            pred_dist = self._est_rel_dist + self._est_rel_vel * dt
            residual = meas_dist - pred_dist
            self._est_rel_dist = pred_dist + alpha * residual
            self._est_rel_vel += (beta / dt) * residual

        # 估计跑者在世界坐标系下的前向配速
        est_runner_speed = clamp(robot_speed_mps + self._est_rel_vel, -1.0, 4.5)

        dist_err = self._est_rel_dist - self.desired_dist_m
        desired_robot_speed = est_runner_speed + 1.45 * dist_err - 0.25 * self._est_rel_vel
        # 按气动阻力曲线直接前馈抵消风阻
        ff_thrust = (0.17 + 0.08 * abs(desired_robot_speed)) * desired_robot_speed / 1.85
        fb_thrust = 0.55 * (desired_robot_speed - robot_speed_mps)
        surge_cmd = clamp(ff_thrust + fb_thrust, -0.95, 0.95)

        # 偏航 PD 追踪，保证弯道跑动时跑者不跑出视野
        ex = 0.5 - cx
        dex = (ex - self._prev_ex) / dt
        self._prev_ex = ex
        yaw_cmd = clamp(3.2 * ex + 0.45 * dex, -0.95, 0.95)

        if self._est_rel_dist < 1.10:
            self.last_mode = "SAFETY_BRAKE"
            surge_cmd = min(surge_cmd, -0.35)
        elif est_runner_speed > 1.8:
            self.last_mode = "SPRINT_TRACK"
        else:
            self.last_mode = "JOG_TRACK"

        return RunnerCommand(
            surge_cmd=surge_cmd,
            heave_cmd=heave_hold,
            yaw_cmd=yaw_cmd,
            est_runner_speed_mps=est_runner_speed,
            mode=self.last_mode,
        )
