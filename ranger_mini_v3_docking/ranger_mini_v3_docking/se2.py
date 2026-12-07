"""SE(2) 位姿运算（纯 Python + numpy，不依赖 ROS）。

位姿统一表示为长度 3 的 numpy 数组 ``[x, y, yaw]``，单位米/弧度。
yaw 的规范范围统一为 ``(-pi, pi]``。所有函数接受任意可转成 3 元序列的输入，
返回新的 ``numpy.ndarray``，不原地修改参数。
"""
import math

import numpy as np

TWO_PI = 2.0 * math.pi


def wrap_angle(angle):
    """把角度规范化到 ``(-pi, pi]``。"""
    w = (float(angle) + math.pi) % TWO_PI - math.pi
    # 上式对 pi 的整数倍给出 -pi，接口约定用 +pi。
    if w <= -math.pi + 1e-15:
        w = math.pi
    return w


def angle_diff(a, b):
    """返回 ``wrap_angle(a - b)``，即从 b 转到 a 的最短有符号角。"""
    return wrap_angle(float(a) - float(b))


def as_pose(pose):
    """把任意 3 元序列转成新的 float 数组，并规范化 yaw。"""
    arr = np.asarray(pose, dtype=float).reshape(3).copy()
    arr[2] = wrap_angle(arr[2])
    return arr


def compose(a, b):
    """位姿复合 ``a ∘ b``：把 b 表示的位姿变换到 a 的父坐标系。"""
    a = as_pose(a)
    b = as_pose(b)
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        wrap_angle(a[2] + b[2]),
    ])


def inverse(a):
    """位姿逆：``inverse(a) ∘ a == 单位位姿``。"""
    a = as_pose(a)
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([
        -c * a[0] - s * a[1],
        s * a[0] - c * a[1],
        wrap_angle(-a[2]),
    ])


def relative(parent, child):
    """返回 child 在 parent 坐标系下的位姿：``inverse(parent) ∘ child``。"""
    return compose(inverse(parent), child)


def distance(a, b):
    """两个位姿之间的平面欧氏距离（米）。"""
    a = as_pose(a)
    b = as_pose(b)
    return float(math.hypot(a[0] - b[0], a[1] - b[1]))


def yaw_error(target, current):
    """target 相对 current 的朝向误差，已回绕到 ``(-pi, pi]``。"""
    return angle_diff(target[2], current[2])


def transform_point(pose, point):
    """把 point（2 元或 3 元，第三维忽略）从 pose 的子坐标系变换到父坐标系。"""
    p = np.asarray(point, dtype=float).reshape(-1)
    pose = as_pose(pose)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([
        pose[0] + c * p[0] - s * p[1],
        pose[1] + s * p[0] + c * p[1],
    ])


def pose_to_matrix(pose):
    """``[x, y, yaw]`` → 3x3 齐次变换矩阵。"""
    pose = as_pose(pose)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([
        [c, -s, pose[0]],
        [s, c, pose[1]],
        [0.0, 0.0, 1.0],
    ])


def matrix_to_pose(matrix):
    """3x3 齐次变换矩阵 → ``[x, y, yaw]``。"""
    m = np.asarray(matrix, dtype=float)
    if m.shape != (3, 3):
        raise ValueError(f"需要 3x3 矩阵，得到 {m.shape}")
    return np.array([m[0, 2], m[1, 2], wrap_angle(math.atan2(m[1, 0], m[0, 0]))])
