"""臂可达判定：ReachModel 协议与环形（annulus）近似实现。

真实可达域要用 CR7 URDF 离线采样；本包现在只提供一个几何近似：
目标相对臂基座的水平距离落在 [r_min, r_max]、高度落在 [z_min, z_max]
即认为可达，余量 margin 取四个边界余量的最小值（有符号，>=0 即可达）。

参数默认值全部是**假设值，待上游核对**：厂商标称 CR7 臂展 988 mm，
而现有仿真 URDF 随机采样得到 TCP 水平半径最大约 1.5 m、95 分位约 1.2 m，
两者不一致，不能把任何一个当作事实。请通过 config/stationplan.yaml 覆盖。
"""
from dataclasses import dataclass
from typing import Protocol, Tuple

from .geometry import Pose2D

# 边界的浮点容差：正好落在边界上视为可达。
_BOUNDARY_EPS = 1e-9


@dataclass(frozen=True)
class ReachResult:
    """一次可达判定的结果；margin 为有符号余量，单位米。"""

    reachable: bool
    margin: float
    detail: str = ""


class ReachModel(Protocol):
    """可达模型协议：底盘位姿 + 目标点 xyz -> 是否可达 + 余量。"""

    def check(self, robot_pose: Pose2D,
              target_xyz: Tuple[float, float, float]) -> ReachResult:
        ...


@dataclass(frozen=True)
class AnnulusReachModel:
    """环形近似：以臂基座为心的圆柱环。

    arm_offset 为臂基座在 base_link 坐标系中的位置，xacro 中
    ``arm_base_joint`` 的 origin 是 (0.25, 0, 0)。z0 参数化是为了
    以后加安装垫高时不改代码；base_link 高度按 0 处理（平面底盘）。
    """

    r_min: float = 0.40
    r_max: float = 1.00
    z_min: float = -0.20
    z_max: float = 1.30
    arm_offset_x: float = 0.25
    arm_offset_y: float = 0.0
    arm_offset_z: float = 0.0

    def __post_init__(self):
        if self.r_min < 0.0:
            raise ValueError("r_min 不能为负")
        if self.r_max <= self.r_min:
            raise ValueError("r_max 必须大于 r_min")
        if self.z_max <= self.z_min:
            raise ValueError("z_max 必须大于 z_min")

    def arm_base(self, robot_pose):
        """臂基座在 map 系中的 (x, y, z)。"""
        x, y = robot_pose.transform_point(self.arm_offset_x, self.arm_offset_y)
        return (x, y, self.arm_offset_z)

    def check(self, robot_pose, target_xyz):
        ax, ay, az = self.arm_base(robot_pose)
        tx, ty, tz = target_xyz

        radius = ((tx - ax) ** 2 + (ty - ay) ** 2) ** 0.5
        dz = tz - az

        margins = {
            "r_min": radius - self.r_min,
            "r_max": self.r_max - radius,
            "z_min": dz - self.z_min,
            "z_max": self.z_max - dz,
        }
        worst = min(margins, key=margins.get)
        margin = margins[worst]

        if margin >= -_BOUNDARY_EPS:
            return ReachResult(True, max(0.0, margin), "ok")
        detail = (
            "%s 越界: r=%.3f m (要求 [%.3f, %.3f]), z=%.3f m (要求 [%.3f, %.3f])"
            % (worst, radius, self.r_min, self.r_max, dz, self.z_min, self.z_max)
        )
        return ReachResult(False, margin, detail)
