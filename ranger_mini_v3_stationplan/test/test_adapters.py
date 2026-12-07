"""ROS 消息适配层测试（依赖已编译的 ranger_mini_v3_interfaces）。

需要 source ROS 与接口包 install/setup.bash；只验证字段搬运与四元数转换，
不做规划逻辑断言。
"""
import math

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Pose, PoseStamped, Vector3
from nav_msgs.msg import MapMetaData, OccupancyGrid
from ranger_mini_v3_interfaces.msg import RebarNode, TaskMap

from ranger_mini_v3_stationplan.geometry import Pose2D
from ranger_mini_v3_stationplan.msg_adapters import (occupancy_from_msg,
                                                     plan_to_msg,
                                                     pose2d_from_msg,
                                                     quaternion_from_yaw,
                                                     task_from_msg,
                                                     yaw_from_quaternion)
from ranger_mini_v3_stationplan.planner import PlanParams, TaskSpec, plan_stations
from ranger_mini_v3_stationplan.reach import AnnulusReachModel


def test_quaternion_yaw_roundtrip():
    for yaw in (0.0, 0.3, math.pi, -math.pi / 2.0, 2.5):
        q = quaternion_from_yaw(yaw)
        assert yaw_from_quaternion(q) == pytest.approx(
            math.pi if yaw == -math.pi else yaw)


def test_pose2d_from_msg():
    ps = PoseStamped()
    ps.header.frame_id = "target"
    ps.pose.position = Point(x=-0.85, y=0.12, z=0.32)
    ps.pose.orientation = quaternion_from_yaw(-math.pi / 3.0)
    got = pose2d_from_msg(ps)
    assert got == Pose2D(pytest.approx(-0.85), pytest.approx(0.12), pytest.approx(-math.pi / 3.0))


def make_task_map():
    msg = TaskMap()
    msg.header.frame_id = "map"
    msg.map_id = "demo"
    msg.destination.position = Point(x=2.0, y=0.0, z=0.6)
    msg.destination.orientation = quaternion_from_yaw(math.pi / 2.0)
    msg.extent = Vector3(x=0.5, y=0.5, z=0.2)
    node = RebarNode()
    node.id = 7
    node.position = Point(x=2.0, y=0.3, z=0.6)
    msg.nodes = [node]
    return msg


def test_task_from_msg():
    task = task_from_msg(make_task_map())
    assert task.map_id == "demo"
    assert task.frame_id == "map"
    assert task.destination == pytest.approx((2.0, 0.0, 0.6))
    assert task.destination_yaw == pytest.approx(math.pi / 2.0)
    assert task.extent == pytest.approx((0.5, 0.5, 0.2))
    assert len(task.nodes) == 1
    assert task.nodes[0].node_id == 7
    assert task.nodes[0].xyz == pytest.approx((2.0, 0.3, 0.6))


def test_plan_to_msg_fields():
    model = AnnulusReachModel(r_min=0.40, r_max=1.00,
                              z_min=-0.10, z_max=1.20, arm_offset_x=0.25)
    task = TaskSpec(map_id="demo", frame_id="map",
                    destination=(2.0, 0.0, 0.6), nodes=())
    result = plan_stations(task, Pose2D(0.0, 0.0, 0.0), model, PlanParams())
    stamp = Time(sec=12, nanosec=34)

    plan = plan_to_msg(result, stamp)
    assert plan.header.frame_id == "map"
    assert plan.header.stamp.sec == 12
    assert plan.map_id == "demo"
    assert plan.strategy == "greedy+tsp"
    assert plan.coverage == pytest.approx(1.0)
    assert len(plan.stations) == 1

    station = plan.stations[0]
    assert list(station.node_ids) == []
    assert station.tol_xy == pytest.approx(0.05)
    assert station.tol_yaw == pytest.approx(0.05)
    assert station.nominal_pose.header.frame_id == "map"
    assert station.nominal_pose.pose.position.x == pytest.approx(
        result.stations[0].x)
    assert yaw_from_quaternion(station.nominal_pose.pose.orientation) == \
        pytest.approx(result.stations[0].yaw)
    assert station.staging_pose.pose.position.x == pytest.approx(
        result.stations[0].staging_x)


def test_occupancy_from_msg():
    msg = OccupancyGrid()
    msg.info = MapMetaData()
    msg.info.resolution = 0.5
    msg.info.width = 3
    msg.info.height = 2
    msg.info.origin = Pose()
    msg.info.origin.position.x = -1.0
    msg.info.origin.position.y = -2.0
    msg.info.origin.orientation.w = 1.0
    msg.data = [-1, 0, 100, 0, 0, 0]

    grid = occupancy_from_msg(msg)
    assert grid.data.shape == (2, 3)
    assert grid.resolution == pytest.approx(0.5)
    assert grid.origin == pytest.approx((-1.0, -2.0))
    # 未知格默认按占据
    assert grid.is_free_point(-0.75, -1.75) is False
    assert grid.is_free_point(-0.25, -1.75) is True
