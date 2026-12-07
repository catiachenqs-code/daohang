"""由相机-标签观测求 base_link 在站位坐标系下的 SE(2) 位姿（纯 numpy）。

链条：

    T_base_cam      相机在 base_link 下的外参（已知）
    T_cam_tag       检测到的标签在相机下的位姿
    T_station_tag   标签在站位坐标系下的固定位姿（标定/已知）

则

    T_base_tag      = T_base_cam @ T_cam_tag
    T_station_base  = T_station_tag @ inv(T_base_tag)

提取 ``[x, y, yaw]`` 即对接所需位姿。``tag_from_station_pose`` 是逆运算，
用于单测往返一致。现阶段钢筋笼只当目的地，本模块为后续标签精定位预留。
"""
import math

import numpy as np

from .se2 import wrap_angle


def _check_transform(m, name):
    m = np.asarray(m, dtype=float)
    if m.shape != (4, 4):
        raise ValueError(f"{name} 需要 4x4 矩阵，得到 {m.shape}")
    if not np.all(np.isfinite(m)):
        raise ValueError(f"{name} 含非有限值")
    if not np.allclose(m[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6):
        raise ValueError(f"{name} 不是齐次变换（末行应为 0 0 0 1）")
    return m


def matrix_from_pose(pose, z=0.0):
    """``[x, y, yaw]`` → 4x4 齐次矩阵（平面内旋转，指定 z 高度）。"""
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    m = np.eye(4)
    m[0, 0], m[0, 1], m[0, 3] = c, -s, x
    m[1, 0], m[1, 1], m[1, 3] = s, c, y
    m[2, 3] = float(z)
    return m


def pose_from_matrix(matrix):
    """4x4 齐次矩阵 → ``[x, y, yaw]``（忽略 z/roll/pitch）。"""
    m = _check_transform(matrix, "matrix")
    x = m[0, 3]
    y = m[1, 3]
    yaw = wrap_angle(math.atan2(m[1, 0], m[0, 0]))
    return np.array([x, y, yaw])


def base_pose_in_station(T_base_cam, T_cam_tag, T_station_tag):
    """由三组 4x4 变换求 base_link 在站位坐标系下的 ``[x, y, yaw]``。"""
    T_base_cam = _check_transform(T_base_cam, "T_base_cam")
    T_cam_tag = _check_transform(T_cam_tag, "T_cam_tag")
    T_station_tag = _check_transform(T_station_tag, "T_station_tag")
    T_base_tag = T_base_cam @ T_cam_tag
    T_station_base = T_station_tag @ np.linalg.inv(T_base_tag)
    return pose_from_matrix(T_station_base)


def tag_from_station_pose(T_base_cam, T_station_tag, base_pose_station):
    """逆运算：已知 base 在站位下的 SE(2) 位姿，返回标签在相机下的 4x4。"""
    T_base_cam = _check_transform(T_base_cam, "T_base_cam")
    T_station_tag = _check_transform(T_station_tag, "T_station_tag")
    T_station_base = matrix_from_pose(base_pose_station)
    T_base_tag = np.linalg.inv(T_station_base) @ T_station_tag
    return np.linalg.inv(T_base_cam) @ T_base_tag
