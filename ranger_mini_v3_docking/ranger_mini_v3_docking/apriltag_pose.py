"""AprilTag 检测 -> base_link 在站位坐标系下的位姿（纯 Python + numpy）。

链条与 ``tag_geometry`` 一致，这里只做"参数装配 + 检测筛选"：

    T_base_cam      相机在 base_link 下的外参（yaml 参数）
    T_cam_tag       检测结果（标签在相机光学系下的位姿）
    T_station_tag   标签在站位坐标系下的固定位姿（贴装位姿，yaml 参数）

    T_station_base  = T_station_tag @ inv(T_base_cam @ T_cam_tag)

输出的 ``[x, y, yaw]`` 就是 ``docking_node`` 的相对位姿输入
（``pose_source`` 的 ``relative`` 来源）。

**精度提醒**：单标签 10 cm 在 0.5 / 0.8 / 1.2 m 处的位置误差 95 分位约
117 / 231 / 412 mm（本仓库蒙特卡洛估算，理想化假设）。单个小标签**达不到
5 cm 容差**，本模块只负责把检测与几何链路做通，不声称满足容差。
标签尺寸/族/贴装位姿全部是参数，未标定前一律是假设值。
"""
import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

import numpy as np

from .pose_source import variance_from_covariance
from .tag_geometry import base_pose_in_station


DEFAULT_VAR_FLOOR = 1e-6


def default_tag_frame(family, tag_id, fallback_family="36h11"):
    """生成 ``christianrauch/apriltag_ros`` 的默认 TF 子坐标系名（``tag36h11:0``）。"""
    fam = str(family or fallback_family or "").strip()
    if fam.startswith("tag"):
        fam = fam[3:]
    return f"tag{fam}:{int(tag_id)}" if fam else f"tag:{int(tag_id)}"


@dataclass(frozen=True)
class TagDetection:
    """一帧标签检测（与 ROS 消息解耦，便于单测）。

    ``position`` / ``quaternion`` 是标签在**相机光学系**下的位姿；
    ``covariance`` 是 6x6 行主序协方差（可全零）。
    """
    tag_id: int
    position: tuple = (0.0, 0.0, 0.0)
    quaternion: tuple = (0.0, 0.0, 0.0, 1.0)   # x, y, z, w
    decision_margin: float = 0.0
    covariance: tuple = field(default_factory=tuple)


def rotation_from_quaternion(quaternion):
    """四元数 (x, y, z, w) -> 3x3 旋转矩阵；零模长抛 ValueError。"""
    x, y, z, w = (float(v) for v in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        raise ValueError("四元数模长接近 0")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_from_pose(position, quaternion):
    """位置 + 四元数 -> 4x4 齐次变换。"""
    matrix = np.eye(4)
    matrix[:3, :3] = rotation_from_quaternion(quaternion)
    matrix[0, 3], matrix[1, 3], matrix[2, 3] = (float(v) for v in position)
    return matrix


def transform_from_xyz_rpy(x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    """平移 + ZYX 欧拉角（弧度）-> 4x4；用于 yaml 里的外参/贴装位姿。"""
    cr, sr = math.cos(float(roll)), math.sin(float(roll))
    cp, sp = math.cos(float(pitch)), math.sin(float(pitch))
    cy, sy = math.cos(float(yaw)), math.sin(float(yaw))
    rot = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    matrix = np.eye(4)
    matrix[:3, :3] = rot
    matrix[0, 3], matrix[1, 3], matrix[2, 3] = float(x), float(y), float(z)
    return matrix


def base_pose_from_detection(detection, T_base_cam, T_station_tag):
    """单条检测 -> base_link 在站位系下的 ``[x, y, yaw]``。"""
    T_cam_tag = transform_from_pose(detection.position, detection.quaternion)
    return base_pose_in_station(T_base_cam, T_cam_tag, T_station_tag)


class TagPoseEstimator:
    """从一帧检测里挑目标标签并转成 base 位姿。

    ``tag_id < 0`` 表示接受任意标签。多条命中时取 ``decision_margin`` 最大者。
    没有命中、或最佳检测的 margin 低于 ``min_decision_margin`` 时返回 None
    （**不在没有检测时给出位姿**）。
    """

    def __init__(self, T_base_cam, T_station_tag, tag_id=-1,
                 min_decision_margin=0.0, default_var_xy=0.0004,
                 default_var_yaw=0.0004):
        self.T_base_cam = np.asarray(T_base_cam, dtype=float)
        self.T_station_tag = np.asarray(T_station_tag, dtype=float)
        self.tag_id = int(tag_id)
        self.min_decision_margin = float(min_decision_margin)
        self.default_var_xy = float(default_var_xy)
        self.default_var_yaw = float(default_var_yaw)

    def select(self, detections: Sequence[TagDetection]) -> Optional[TagDetection]:
        candidates = [d for d in detections
                      if self.tag_id < 0 or int(d.tag_id) == self.tag_id]
        if not candidates:
            return None
        best = max(candidates, key=lambda d: float(d.decision_margin))
        if float(best.decision_margin) < self.min_decision_margin:
            return None
        return best

    def estimate(self, detections: Sequence[TagDetection]):
        """返回 ``(pose_xy_yaw, var_xy, var_yaw)`` 或 ``None``。"""
        best = self.select(detections or [])
        if best is None:
            return None
        try:
            pose = base_pose_from_detection(
                best, self.T_base_cam, self.T_station_tag)
        except (ValueError, np.linalg.LinAlgError):
            return None
        if not np.all(np.isfinite(pose)):
            return None
        cov = tuple(best.covariance or ())
        var_xy, var_yaw = variance_from_covariance(
            cov, self.default_var_xy, self.default_var_yaw)
        return pose, var_xy, var_yaw


def quaternion_from_matrix(matrix):
    """4x4 或 3x3 -> (x, y, z, w)；只用于把纯函数结果写回消息。"""
    m = np.asarray(matrix, dtype=float)[:3, :3]
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return (x, y, z, w)


def detection_from_base_pose(base_pose_station, T_base_cam, T_station_tag,
                             tag_id=0, decision_margin=100.0):
    """已知 base 位姿反推检测（合成数据用，等价于"投影"）。

    ``tag_from_station_pose`` 的薄包装，返回可直接喂给
    :meth:`TagPoseEstimator.estimate` 的 :class:`TagDetection`。
    """
    from .tag_geometry import tag_from_station_pose

    T_cam_tag = tag_from_station_pose(
        np.asarray(T_base_cam, dtype=float),
        np.asarray(T_station_tag, dtype=float),
        base_pose_station)
    return TagDetection(
        tag_id=int(tag_id),
        position=(T_cam_tag[0, 3], T_cam_tag[1, 3], T_cam_tag[2, 3]),
        quaternion=quaternion_from_matrix(T_cam_tag),
        decision_margin=float(decision_margin))
