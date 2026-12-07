#!/usr/bin/env python3
"""真值误差评估：用仿真真值独立计算停靠误差，不采用对接器自估。

`DockingResult.anchor_err_*` 是对接器自己的估计，评测不能信。本模块提供：
- compute_anchor_error(truth_pose, station_nominal_pose)：单次真值误差；
- wrap_angle / transform_pose：坐标系固定变换辅助；
- summarize_errors(errors)：一批样本的均值与 95 分位。

位姿统一用 (x, y, yaw) 或 {'x','y','yaw'} 表示。纯 Python + numpy，不 import rclpy。
"""

from __future__ import annotations

import math

import numpy as np


def _pose_xy_yaw(pose):
    """接受 (x,y,yaw) 序列或 {x,y,yaw} 映射，返回三元组。"""
    if isinstance(pose, dict):
        return float(pose['x']), float(pose['y']), float(pose['yaw'])
    if isinstance(pose, (list, tuple)) and len(pose) == 3:
        return float(pose[0]), float(pose[1]), float(pose[2])
    raise ValueError('位姿必须是 (x,y,yaw) 或 {x,y,yaw}，实际为 %r' % (pose,))


def wrap_angle(angle):
    """把角度回绕到 (-pi, pi]。"""
    wrapped = math.fmod(float(angle) + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def transform_pose(pose, tf_xyz_yaw):
    """把位姿按固定变换 [x, y, yaw] 变换：p' = tf ⊕ p。

    用于把 odom 系真值搬到 station/map 系；tf 由联调确认后写入参数，
    节点不猜真实外参。
    """
    x, y, yaw = _pose_xy_yaw(pose)
    tx, ty, tyaw = (float(v) for v in tf_xyz_yaw)
    cos_t = math.cos(tyaw)
    sin_t = math.sin(tyaw)
    return (tx + cos_t * x - sin_t * y,
            ty + sin_t * x + cos_t * y,
            wrap_angle(yaw + tyaw))


def compute_anchor_error(truth_pose, station_nominal_pose):
    """计算真值相对名义站位的误差，返回 (位置误差 米, 朝向误差绝对值 弧度)。

    朝向误差先做 yaw 回绕再取绝对值，范围 [0, pi]；
    因此 +pi 与 -pi 的朝向误差为 0。
    """
    tx, ty, tyaw = _pose_xy_yaw(truth_pose)
    nx, ny, nyaw = _pose_xy_yaw(station_nominal_pose)
    pos_err = math.hypot(tx - nx, ty - ny)
    yaw_err = abs(wrap_angle(tyaw - nyaw))
    return pos_err, yaw_err


def summarize_errors(errors):
    """统计一批 (pos_err, yaw_err) 的均值与 95 分位。

    返回 dict：count, mean_pos, mean_yaw, p95_pos, p95_yaw。
    空输入时 count=0，其余为 None。p95 用 numpy 线性插值（默认 method）。
    """
    pairs = [(float(p), float(y)) for p, y in errors]
    count = len(pairs)
    if count == 0:
        return {'count': 0, 'mean_pos': None, 'mean_yaw': None,
                'p95_pos': None, 'p95_yaw': None}
    pos = np.asarray([p for p, _ in pairs], dtype=float)
    yaw = np.asarray([y for _, y in pairs], dtype=float)
    return {
        'count': count,
        'mean_pos': float(np.mean(pos)),
        'mean_yaw': float(np.mean(yaw)),
        'p95_pos': float(np.percentile(pos, 95)),
        'p95_yaw': float(np.percentile(yaw, 95)),
    }
