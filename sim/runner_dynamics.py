"""
跑步跟随飞艇 6-DOF 动力学仿真模型：
用于对比两种构型在 2.8 m/s 追跑场景下的速度与俯仰角表现：
  1. 常规室内漫步构型（球状高阻、最大推力 0.56 N、电机距浮心下方 22 cm）
  2. 改进混动矢量构型（80 cm 流线减阻气囊、侧臂共线矢量涵道、力臂缩至 3 cm）
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class RunnerBlimpConfig:
    mass_kg: float = 0.420             # 整机估算质量（含 2S 电池与 1103 无刷涵道）
    buoyancy_kg: float = 0.320         # 氦气提供的被动浮力（约占总重 76%）
    net_buoyancy_n: float = -0.98      # 剩余约 100 g 静重由矢量涵道微仰倾转托举
    added_mass_kg: float = 0.09        # 流线型气囊排开空气对应的附加质量
    fn_hz: float = 1.10                # 俯仰模态固有频率 (Hz)
    zeta: float = 0.14                 # 俯仰阻尼比
    inertia_pitch: float = 0.022
    inertia_roll: float = 0.015
    inertia_yaw: float = 0.020
    thruster_z_arm: float = 0.03       # 侧翼碳臂把推力轴抬至接近浮心高度，力臂仅 3 cm
    max_surge_thrust_n: float = 1.85   # 双 1103 无刷涵道合并最大前向推力 (N)
    max_heave_thrust_n: float = 1.65
    max_yaw_torque_nm: float = 0.24
    drag_xy: float = 0.17              # 流线气囊水平线性阻尼系数（约为球形的 1/2）
    drag_z: float = 0.45
    drag_yaw: float = 0.045


class HybridRunnerBlimp6DOF:
    """混合浮力 + 矢量倾转推进飞艇 6 自由度仿真器。"""

    def __init__(self, cfg: RunnerBlimpConfig | None = None) -> None:
        self.cfg = cfg or RunnerBlimpConfig()
        wn = 2.0 * math.pi * self.cfg.fn_hz
        self.k_pitch = self.cfg.inertia_pitch * wn * wn
        self.c_pitch = 2.0 * self.cfg.inertia_pitch * self.cfg.zeta * wn
        self.k_roll = self.cfg.inertia_roll * (wn * 1.1) ** 2
        self.c_roll = 2.0 * self.cfg.inertia_roll * self.cfg.zeta * (wn * 1.1)
        self.reset()

    def reset(self, alt_m: float = 1.45) -> None:
        self.x = 0.0
        self.y = 0.0
        self.z = alt_m
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.roll = 0.0
        self.roll_rate = 0.0
        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.yaw = 0.0
        self.yaw_rate = 0.0

    def step(
        self,
        surge_cmd: float,
        heave_cmd: float,
        yaw_cmd: float,
        dt: float,
        wind_torque_pitch: float = 0.0,
        extra_payload_kg: float = 0.0,
    ) -> None:
        surge_cmd = clamp(surge_cmd, -1.0, 1.0)
        heave_cmd = clamp(heave_cmd, -1.0, 1.0)
        yaw_cmd = clamp(yaw_cmd, -1.0, 1.0)
        extra_payload_kg = max(0.0, extra_payload_kg)

        f_surge = surge_cmd * self.cfg.max_surge_thrust_n
        # 若携带饮水补给袋（extra_payload_kg > 0），需由矢量涵道垂直分量托举其重力
        f_heave = heave_cmd * self.cfg.max_heave_thrust_n + self.cfg.net_buoyancy_n - extra_payload_kg * 9.81
        tau_yaw = yaw_cmd * self.cfg.max_yaw_torque_nm

        # 俯仰单摆动力学：水平推力乘以垂直偏心臂长产生俯仰扰动力矩
        tau_pitch = (
            f_surge * self.cfg.thruster_z_arm
            - self.k_pitch * math.sin(self.pitch)
            - self.c_pitch * self.pitch_rate
            + wind_torque_pitch
        )
        self.pitch_rate += (tau_pitch / self.cfg.inertia_pitch) * dt
        self.pitch += self.pitch_rate * dt

        # 横滚与偏航动力学
        tau_roll = -0.05 * tau_yaw - self.k_roll * math.sin(self.roll) - self.c_roll * self.roll_rate
        self.roll_rate += (tau_roll / self.cfg.inertia_roll) * dt
        self.roll += self.roll_rate * dt

        self.yaw_rate += ((tau_yaw - self.cfg.drag_yaw * self.yaw_rate) / self.cfg.inertia_yaw) * dt
        self.yaw += self.yaw_rate * dt

        # 计入空气附加质量、饮水负载质量与高速段一次+二次混合空气阻力
        m_eff = self.cfg.mass_kg + extra_payload_kg + self.cfg.added_mass_kg
        v_xy = math.hypot(self.vx, self.vy)
        drag_scale = self.cfg.drag_xy + 0.08 * v_xy
        ax = (f_surge * math.cos(self.yaw) - drag_scale * self.vx) / m_eff
        ay = (f_surge * math.sin(self.yaw) - drag_scale * self.vy) / m_eff
        az = (f_heave - self.cfg.drag_z * self.vz) / m_eff

        self.vx += ax * dt
        self.vy += ay * dt
        self.vz += az * dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z = max(0.05, self.z + self.vz * dt)

    def speed_mps(self) -> float:
        return math.hypot(self.vx, self.vy)

    def attitude_deg(self) -> Tuple[float, float, float]:
        return (math.degrees(self.roll), math.degrees(self.pitch), math.degrees(self.yaw))
