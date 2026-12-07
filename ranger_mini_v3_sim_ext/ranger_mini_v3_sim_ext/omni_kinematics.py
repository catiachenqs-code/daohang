"""支持横移 (linear.y) 的四轮独立转向逆运动学（纯 Python）。

对应底盘物理尺寸（同上游 cmd_vel_to_joints.py）：
- 轮距/轴距：WHEEL_BASE = 0.50 m，STEERING_TRACK = 0.56 m
- 轮半径：WHEEL_RADIUS = 0.10 m
- 转向关节限位：[-pi/2, +pi/2]；超出时把轮角折叠到 [-pi/2, +pi/2] 并反转轮速符号。
"""
from __future__ import annotations

import math
from typing import Tuple

WHEEL_RADIUS = 0.10
WHEEL_BASE = 0.50
TRACK = 0.36
WHEEL_STEERING_Y_OFFSET = -0.10
STEERING_TRACK = TRACK - 2.0 * WHEEL_STEERING_Y_OFFSET  # 0.56 m
MAX_LINEAR = 2.0
MAX_ANGULAR = 3.0
MAX_JOINT_VEL = 30.0

# 顺序：[fl, fr, rl, rr]
WHEEL_POSITIONS = (
    (0.5 * WHEEL_BASE, 0.5 * STEERING_TRACK),
    (0.5 * WHEEL_BASE, -0.5 * STEERING_TRACK),
    (-0.5 * WHEEL_BASE, 0.5 * STEERING_TRACK),
    (-0.5 * WHEEL_BASE, -0.5 * STEERING_TRACK),
)


def compute_omni_4ws(
    vx: float,
    vy: float,
    wz: float,
    wheel_radius: float = WHEEL_RADIUS,
    max_linear: float = MAX_LINEAR,
    max_angular: float = MAX_ANGULAR,
    max_joint_vel: float = MAX_JOINT_VEL,
) -> Tuple[Tuple[float, float, float, float], Tuple[float, float, float, float]]:
    """把 ``(vx, vy, wz)`` 映射为 4 轮转向角（rad）与轮速（rad/s）。"""
    vx = max(-max_linear, min(max_linear, float(vx)))
    vy = max(-max_linear, min(max_linear, float(vy)))
    wz = max(-max_angular, min(max_angular, float(wz)))

    if abs(vx) < 1e-3 and abs(vy) < 1e-3 and abs(wz) < 1e-3:
        return (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)

    steers = []
    omegas = []
    half_pi = 0.5 * math.pi
    for wx, wy in WHEEL_POSITIONS:
        vw_x = vx - wz * wy
        vw_y = vy + wz * wx
        speed = math.hypot(vw_x, vw_y)
        if speed < 1e-4:
            steers.append(0.0)
            omegas.append(0.0)
            continue
        angle = math.atan2(vw_y, vw_x)
        if angle > half_pi:
            angle -= math.pi
            speed = -speed
        elif angle < -half_pi:
            angle += math.pi
            speed = -speed
        omega = max(-max_joint_vel, min(max_joint_vel, speed / wheel_radius))
        steers.append(angle)
        omegas.append(omega)

    return tuple(steers), tuple(omegas)
