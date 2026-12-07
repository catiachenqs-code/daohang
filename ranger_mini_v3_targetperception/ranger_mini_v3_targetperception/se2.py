"""SE(2) 与 3D 刚体变换工具（纯 Python + NumPy）。

角度约定与接口包一致：yaw 绕 +Z，范围 (-pi, pi]。
"""
from __future__ import annotations

import math
from typing import Tuple

import numpy as np


def wrap_angle(angle: float) -> float:
    """把角度回绕到 (-pi, pi]；-pi 映射为 +pi。"""
    a = (float(angle) + math.pi) % (2.0 * math.pi) - math.pi
    if a <= -math.pi:
        a += 2.0 * math.pi
    return a


def angle_diff(target: float, source: float) -> float:
    """有符号最小角度差 target - source，范围 (-pi, pi]。"""
    return wrap_angle(float(target) - float(source))


def compose_se2(a: Tuple[float, float, float],
                b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """SE(2) 合成 a ⊕ b。"""
    ax, ay, ayaw = float(a[0]), float(a[1]), float(a[2])
    bx, by, byaw = float(b[0]), float(b[1]), float(b[2])
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (
        ax + c * bx - s * by,
        ay + s * bx + c * by,
        wrap_angle(ayaw + byaw),
    )


def invert_se2(pose: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """SE(2) 求逆。"""
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        -c * x - s * y,
        s * x - c * y,
        wrap_angle(-yaw),
    )


def between_se2(origin: Tuple[float, float, float],
                target: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """返回 target 在 origin 坐标系下的位姿：inv(origin) ⊕ target。"""
    return compose_se2(invert_se2(origin), target)


def quat_to_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """四元数 -> 3x3 旋转矩阵；退化四元数抛 ValueError。"""
    q = np.array([float(qx), float(qy), float(qz), float(qw)], dtype=float)
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("四元数模长接近 0")
    x, y, z, w = q / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """四元数 -> 绕 +Z 的 yaw（弧度）。"""
    q = np.array([float(qx), float(qy), float(qz), float(qw)], dtype=float)
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("四元数模长接近 0")
    x, y, z, w = q / norm
    return wrap_angle(math.atan2(2.0 * (w * z + x * y),
                                 1.0 - 2.0 * (y * y + z * z)))


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    """yaw -> 单位四元数 (x, y, z, w)。"""
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def transform_to_matrix44(tx: float, ty: float, tz: float,
                          qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """平移 + 四元数 -> 4x4 齐次变换矩阵。"""
    mat = np.eye(4, dtype=float)
    mat[:3, :3] = quat_to_matrix(qx, qy, qz, qw)
    mat[:3, 3] = [float(tx), float(ty), float(tz)]
    return mat


def transform_points_3d(pts_xyz: np.ndarray, mat44: np.ndarray) -> np.ndarray:
    """用 4x4 齐次矩阵变换 Nx3 点云。"""
    pts = np.asarray(pts_xyz, dtype=float)
    if pts.size == 0:
        return np.empty((0, 3), dtype=float)
    pts = pts.reshape(-1, 3)
    rot = mat44[:3, :3]
    trans = mat44[:3, 3]
    return pts @ rot.T + trans
