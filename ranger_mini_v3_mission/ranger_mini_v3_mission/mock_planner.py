#!/usr/bin/env python3
"""mock_planner：S2 停靠规划的替身节点（最近站贪心）。

为每个目标点生成一个站位：车头朝向目标，站位在目标前 `standoff` 米处，
预备位姿再沿车头反方向后退 `staging_offset` 米。服务名 `/plan_stations`。
参数值均为假设值，见 config/mock_stack_params.yaml。
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from ranger_mini_v3_interfaces.msg import Station, StationPlan
from ranger_mini_v3_interfaces.srv import PlanStations

from .taskmap_io import quaternion_to_yaw, yaw_to_quaternion


def _pose_stamped(frame_id, stamp, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    z, w = yaw_to_quaternion(yaw)
    pose.pose.orientation.z = z
    pose.pose.orientation.w = w
    return pose


class MockPlanner(Node):
    """最近邻顺序 + 固定 standoff 的站位规划 mock。"""

    def __init__(self):
        super().__init__('mock_planner')
        self.declare_parameter('standoff', 0.5)          # 假设值，米
        self.declare_parameter('tol_xy', 0.05)           # 假设值，米
        self.declare_parameter('tol_yaw', 0.05)          # 假设值，弧度
        self.declare_parameter('staging_offset', 0.6)    # 假设值，米
        self.declare_parameter('service_name', '/plan_stations')

        self._standoff = float(self.get_parameter('standoff').value)
        self._tol_xy = float(self.get_parameter('tol_xy').value)
        self._tol_yaw = float(self.get_parameter('tol_yaw').value)
        self._staging_offset = float(self.get_parameter('staging_offset').value)

        self.create_service(PlanStations,
                            self.get_parameter('service_name').value,
                            self._on_plan)
        self.get_logger().info(
            'mock_planner 就绪：standoff=%.2f staging_offset=%.2f tol=(%.3f, %.3f)'
            % (self._standoff, self._staging_offset, self._tol_xy, self._tol_yaw))

    def _targets(self, task_map):
        """返回 [(node_ids, x, y)]；nodes 为空时用 destination。"""
        targets = []
        for node in task_map.nodes:
            targets.append(((int(node.id),), node.position.x, node.position.y))
        if not targets:
            dest = task_map.destination.position
            targets.append(((), dest.x, dest.y))
        return targets

    def _on_plan(self, request, response):
        task_map = request.task_map
        frame_id = task_map.header.frame_id or 'map'
        stamp = self.get_clock().now().to_msg()

        robot = request.robot_pose.pose
        robot_xy = (robot.position.x, robot.position.y)
        robot_yaw = quaternion_to_yaw(robot.orientation.x, robot.orientation.y,
                                      robot.orientation.z, robot.orientation.w)

        remaining = list(self._targets(task_map))
        if not remaining:
            response.success = False
            response.message = 'TaskMap 既没有 nodes 也没有 destination'
            return response

        # 最近站贪心：从机器人当前位置起，每次挑最近的目标点，再以该站位为新的当前位置。
        ordered = []
        cursor = robot_xy
        while remaining:
            best_index = min(
                range(len(remaining)),
                key=lambda i: math.hypot(remaining[i][1] - cursor[0],
                                         remaining[i][2] - cursor[1]))
            node_ids, tx, ty = remaining.pop(best_index)
            dx = tx - cursor[0]
            dy = ty - cursor[1]
            distance = math.hypot(dx, dy)
            if distance > 1e-6:
                heading = math.atan2(dy, dx)
            else:
                heading = robot_yaw
            cos_h, sin_h = math.cos(heading), math.sin(heading)
            nx = tx - self._standoff * cos_h
            ny = ty - self._standoff * sin_h
            sx = nx - self._staging_offset * cos_h
            sy = ny - self._staging_offset * sin_h
            ordered.append({
                'node_ids': node_ids,
                'target': (tx, ty),
                'nominal': (nx, ny, heading),
                'staging': (sx, sy, heading),
            })
            cursor = (nx, ny)

        plan = StationPlan()
        plan.header.frame_id = frame_id
        plan.header.stamp = stamp
        plan.map_id = task_map.map_id
        plan.strategy = 'greedy_nearest_mock'

        n = len(ordered)
        travel = 0.0
        previous = robot_xy
        for index, item in enumerate(ordered, start=1):
            nx, ny, heading = item['nominal']
            sx, sy, _ = item['staging']
            station = Station()
            station.id = index
            station.nominal_pose = _pose_stamped(frame_id, stamp, nx, ny, heading)
            station.tol_xy = self._tol_xy
            station.tol_yaw = self._tol_yaw
            station.staging_pose = _pose_stamped(frame_id, stamp, sx, sy, heading)
            station.node_ids = list(item['node_ids'])
            station.utility = 1.0 / n
            station.coverage = 1.0 / n
            plan.stations.append(station)

            travel += math.hypot(nx - previous[0], ny - previous[1])
            previous = (nx, ny)

        plan.total_travel_m = float(travel)
        plan.coverage = 1.0
        plan.uncovered_node_ids = []

        response.success = True
        response.message = 'ok：%d 站（mock 最近邻）' % n
        response.plan = plan
        self.get_logger().info('规划完成：%d 站，总行程 %.2f m' % (n, travel))
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MockPlanner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
