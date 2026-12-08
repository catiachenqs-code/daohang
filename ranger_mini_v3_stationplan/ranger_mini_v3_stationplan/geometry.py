"""SE(2) 几何工具：角度规范化、角度差、位姿合成与点变换。

本模块是纯 Python（只依赖标准库），供候选采样、可达判定与站位生成共用。
角度约定与接口包一致：yaw 绕 +Z，范围 (-pi, pi]。
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose2D:
    """平面位姿 (x, y, yaw)，长度米、角度弧度。"""

    x: float
    y: float
    yaw: float

    def transform_point(self, lx, ly):
        """把本坐标系中的局部点 (lx, ly) 变到父坐标系。"""
        c = math.cos(self.yaw)
        s = math.sin(self.yaw)
        return (self.x + c * lx - s * ly, self.y + s * lx + c * ly)

    def compose(self, other):
        """返回 other 在本位姿坐标系下的表达（SE(2) 乘法）。"""
        x, y = self.transform_point(other.x, other.y)
        return Pose2D(x, y, normalize_angle(self.yaw + other.yaw))

    def inverse(self):
        """逆位姿。"""
        c = math.cos(self.yaw)
        s = math.sin(self.yaw)
        return Pose2D(
            -c * self.x - s * self.y,
            s * self.x - c * self.y,
            normalize_angle(-self.yaw),
        )


def normalize_angle(angle):
    """把角度规范到 (-pi, pi]；-pi 映射为 +pi。"""
    a = (float(angle) + math.pi) % (2.0 * math.pi) - math.pi
    if a <= -math.pi:
        a += 2.0 * math.pi
    return a


def angle_diff(a, b):
    """有符号角度差 a - b，结果在 (-pi, pi]。"""
    return normalize_angle(a - b)


def abs_angle_diff(a, b):
    """无符号角度差，结果在 [0, pi]。"""
    return abs(angle_diff(a, b))


def planar_distance(a, b):
    """两个 Pose2D（或带 x/y 的对象）之间的水平距离。"""
    return math.hypot(a.x - b.x, a.y - b.y)


def heading_between(from_x, from_y, to_x, to_y):
    """从 (from_x, from_y) 指向 (to_x, to_y) 的朝向。"""
    return math.atan2(to_y - from_y, to_x - from_x)


def back_off(pose, offset):
    """沿车头反方向后退 offset 米，朝向保持不变（生成 staging pose）。"""
    return Pose2D(
        pose.x - math.cos(pose.yaw) * offset,
        pose.y - math.sin(pose.yaw) * offset,
        normalize_angle(pose.yaw),
    )


def point_to_obb_distance(px, py, box_pose, half_l, half_w):
    """点 (px, py) 到有向矩形（OBB）的**有符号**距离：矩形内部为负。

    外部返回到最近边/角的欧氏距离；内部返回到最近边的负距离。
    用于"原地旋转外接圆不得扫进禁入区"这类圆形包络判定。
    """
    cb, sb = math.cos(box_pose.yaw), math.sin(box_pose.yaw)
    dx, dy = px - box_pose.x, py - box_pose.y
    lx = cb * dx + sb * dy
    ly = -sb * dx + cb * dy
    qx = abs(lx) - float(half_l)
    qy = abs(ly) - float(half_w)
    outside = math.hypot(max(qx, 0.0), max(qy, 0.0))
    inside = min(max(qx, qy), 0.0)
    return outside + inside


def obb_overlaps(pose_a, hl_a, hw_a, pose_b, hl_b, hw_b):
    """用分离轴定理（SAT）判定两个二维有向矩形（OBB）是否相交。"""
    ca, sa = math.cos(pose_a.yaw), math.sin(pose_a.yaw)
    cb, sb = math.cos(pose_b.yaw), math.sin(pose_b.yaw)
    ax0, ax1 = (ca, sa), (-sa, ca)
    bx0, bx1 = (cb, sb), (-sb, cb)
    dx = pose_b.x - pose_a.x
    dy = pose_b.y - pose_a.y

    for ux, uy in (ax0, ax1, bx0, bx1):
        dist = abs(dx * ux + dy * uy)
        ra = hl_a * abs(ax0[0] * ux + ax0[1] * uy) + hw_a * abs(ax1[0] * ux + ax1[1] * uy)
        rb = hl_b * abs(bx0[0] * ux + bx0[1] * uy) + hw_b * abs(bx1[0] * ux + bx1[1] * uy)
        if dist > ra + rb:
            return False
    return True
