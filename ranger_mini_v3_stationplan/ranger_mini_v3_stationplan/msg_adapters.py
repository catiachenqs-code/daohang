"""ROS 消息 ↔ 核心 dataclass 互转。

单独成文件，核心模块（geometry/reach/occupancy/candidates/planner）
不依赖 ROS。这里只做字段搬运与四元数/yaw 转换，不放规划逻辑。

坐标系约定：TaskMap、RobotPose、StationPlan 的几何量须在同一 frame
（现阶段 map）。节点层负责检查 frame 一致性，这里原样透传。
"""
import math

import numpy as np

from geometry_msgs.msg import PoseStamped, Quaternion
from ranger_mini_v3_interfaces.msg import Station, StationPlan

from .candidates import Target
from .geometry import Pose2D, normalize_angle
from .occupancy import OccupancyGrid2D
from .planner import PlanResult, TaskSpec


def yaw_from_quaternion(q):
    """四元数 -> yaw（绕 +Z，规范到 (-pi, pi]）。"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return normalize_angle(math.atan2(siny_cosp, cosy_cosp))


def quaternion_from_yaw(yaw):
    """yaw -> 单位四元数（绕 +Z）。"""
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


def pose2d_from_msg(pose_stamped):
    """geometry_msgs/PoseStamped -> Pose2D。"""
    p = pose_stamped.pose.position
    return Pose2D(p.x, p.y, yaw_from_quaternion(pose_stamped.pose.orientation))


def task_from_msg(msg):
    """TaskMap -> TaskSpec。approach 字段暂不使用（不做遮挡/进入方向）。"""
    nodes = tuple(
        Target(node.id, node.position.x, node.position.y, node.position.z)
        for node in msg.nodes)
    p = msg.destination.position
    return TaskSpec(
        map_id=msg.map_id,
        frame_id=msg.header.frame_id,
        destination=(p.x, p.y, p.z),
        nodes=nodes,
        destination_yaw=yaw_from_quaternion(msg.destination.orientation),
        extent=(msg.extent.x, msg.extent.y, msg.extent.z),
    )


def occupancy_from_msg(msg, unknown_is_occupied=True,
                       occupied_threshold=50):
    """nav_msgs/OccupancyGrid -> OccupancyGrid2D。"""
    data = np.asarray(msg.data, dtype=np.int8).reshape(
        msg.info.height, msg.info.width)
    return OccupancyGrid2D(
        data=data,
        resolution=msg.info.resolution,
        origin=(msg.info.origin.position.x, msg.info.origin.position.y),
        occupied_threshold=occupied_threshold,
        unknown_is_occupied=unknown_is_occupied,
    )


def _pose_stamped(x, y, yaw, frame_id, stamp):
    ps = PoseStamped()
    ps.header.frame_id = frame_id
    ps.header.stamp = stamp
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.position.z = 0.0
    ps.pose.orientation = quaternion_from_yaw(yaw)
    return ps


def plan_to_msg(result: PlanResult, stamp):
    """PlanResult -> StationPlan（失败时也返回带 message 的空计划）。"""
    out = StationPlan()
    out.header.frame_id = result.frame_id
    out.header.stamp = stamp
    out.map_id = result.map_id
    out.uncovered_node_ids = [int(i) for i in result.uncovered_node_ids]
    out.total_travel_m = float(result.total_travel_m)
    out.coverage = float(result.coverage)
    out.strategy = result.strategy

    stations = []
    for s in result.stations:
        msg = Station()
        msg.id = int(s.id)
        msg.nominal_pose = _pose_stamped(
            s.x, s.y, s.yaw, result.frame_id, stamp)
        msg.tol_xy = float(s.tol_xy)
        msg.tol_yaw = float(s.tol_yaw)
        msg.staging_pose = _pose_stamped(
            s.staging_x, s.staging_y, s.staging_yaw,
            result.frame_id, stamp)
        msg.node_ids = [int(i) for i in s.node_ids]
        msg.utility = float(s.utility)
        msg.coverage = float(s.coverage)
        stations.append(msg)
    out.stations = stations
    return out
