#!/usr/bin/env python3
"""mock_taskmap：S1 任务地图的替身节点。

- 从 YAML 读任务地图（taskmap_io）；
- `/task_map` 用 transient_local QoS 发布（晚加入的订阅者也能拿到最后一帧）；
- 提供 `GetTaskMap` 服务 `/get_task_map`。

用法：ros2 run ranger_mini_v3_mission mock_taskmap --ros-args \
          -p config_file:=/path/to/destination_example.yaml
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)

try:  # Humble 私有类型；其它版本退化为 RuntimeError，不影响导入
    from rclpy._rclpy_pybind11 import RCLError as _RCLError
except Exception:  # pragma: no cover
    _RCLError = RuntimeError

from ranger_mini_v3_interfaces.msg import TargetPrior, TargetSupportPrior, TaskMap
from ranger_mini_v3_interfaces.srv import GetTaskMap

from .taskmap_io import (TaskMapError, load_support_prior_yaml,
                         load_target_prior_yaml, load_taskmap_yaml,
                         taskmap_to_msg, yaw_to_quaternion)


class MockTaskMap(Node):
    """把一份 YAML 任务地图固定地发布/服务出去。"""

    def __init__(self):
        super().__init__('mock_taskmap')
        self.declare_parameter('config_file', '')
        self.declare_parameter('noise_sigma', 0.0)
        self.declare_parameter('noise_seed', 0)
        self.declare_parameter('topic_name', '/task_map')
        self.declare_parameter('prior_topic', '/target_prior')
        self.declare_parameter('support_prior_topic', '/target_support_prior')
        self.declare_parameter('service_name', '/get_task_map')

        config_file = self.get_parameter('config_file').value
        noise_sigma = float(self.get_parameter('noise_sigma').value)
        noise_seed = int(self.get_parameter('noise_seed').value)
        if not config_file:
            raise RuntimeError('mock_taskmap 需要参数 config_file（任务地图 YAML 路径）')

        try:
            self._data = load_taskmap_yaml(config_file, noise_sigma, noise_seed)
        except TaskMapError as exc:
            raise RuntimeError('加载任务地图失败：%s' % exc)
        self._msg = self._build_msg()

        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._publisher = self.create_publisher(
            TaskMap, self.get_parameter('topic_name').value, qos)
        self._publisher.publish(self._msg)

        self._prior_data = load_target_prior_yaml(config_file)
        self._prior_pub = None
        if self._prior_data is not None:
            self._prior_pub = self.create_publisher(
                TargetPrior, self.get_parameter('prior_topic').value, qos)
            self._prior_pub.publish(self._build_prior_msg())

        # 支撑外廓先验是**可选**的：任务未声明 support_prior 时不发布该话题，
        # 感知侧 100% 走原有拟合路径（向后兼容）。
        self._support_data = load_support_prior_yaml(config_file)
        self._support_pub = None
        if self._support_data is not None:
            self._support_pub = self.create_publisher(
                TargetSupportPrior,
                self.get_parameter('support_prior_topic').value, qos)
            self._support_pub.publish(self._build_support_msg())

        self.create_service(
            GetTaskMap, self.get_parameter('service_name').value, self._on_get_task_map)

        self.get_logger().info(
            'mock_taskmap 就绪：map_id=%s frame=%s nodes=%d（noise_sigma=%.3f）'
            % (self._msg.map_id, self._msg.header.frame_id,
               len(self._msg.nodes), noise_sigma))

    def _build_msg(self):
        msg = taskmap_to_msg(self._data, TaskMap)
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def _build_prior_msg(self):
        p = self._prior_data
        msg = TargetPrior()
        msg.header.frame_id = p['frame_id']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.target_id = p['target_id']
        msg.target_type = int(p['target_type'])
        msg.rough_pose.position.x = p['rough_pose']['x']
        msg.rough_pose.position.y = p['rough_pose']['y']
        msg.rough_pose.position.z = 0.0
        qz, qw = yaw_to_quaternion(p['rough_pose']['yaw'])
        msg.rough_pose.orientation.z = qz
        msg.rough_pose.orientation.w = qw
        msg.size.x = p['size']['x']
        msg.size.y = p['size']['y']
        msg.size.z = p['size']['z']
        msg.z_min = float(p['z_min'])
        msg.z_max = float(p['z_max'])
        return msg

    def _build_support_msg(self):
        s = self._support_data
        msg = TargetSupportPrior()
        msg.header.frame_id = s['frame_id']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.target_id = s['target_id']
        msg.enabled = bool(s['enabled'])
        msg.outer_half_x = float(s['outer_half_x'])
        msg.outer_half_y = float(s['outer_half_y'])
        msg.inner_half_x = float(s['inner_half_x'])
        msg.inner_half_y = float(s['inner_half_y'])
        return msg

    def _on_get_task_map(self, request, response):
        if request.map_id and request.map_id != self._msg.map_id:
            response.success = False
            response.message = '未知 map_id：%s（当前只有 %s）' % (
                request.map_id, self._msg.map_id)
            return response
        # 返回前刷新时间戳；几何内容不变。
        self._msg.header.stamp = self.get_clock().now().to_msg()
        response.success = True
        response.message = 'ok'
        response.task_map = self._msg
        self._publisher.publish(self._msg)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MockTaskMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, _RCLError):
        # 外部 SIGINT 已触发 rcl_shutdown：spin 抛 context invalid 属正常退出
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except _RCLError:
            # 已被信号处理器 shutdown 过，重复调用会抛 "rcl_shutdown already called"
            pass


if __name__ == '__main__':
    main()
