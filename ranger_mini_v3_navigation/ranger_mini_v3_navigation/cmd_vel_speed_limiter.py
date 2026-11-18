#!/usr/bin/env python3
"""cmd_vel 速度限幅节点：Nav2 -> /cmd_vel -> 本节点 -> /cmd_vel_scaled -> 底盘。

为什么需要单独一个节点：
  ``cmd_vel_to_joints.py`` 属于上游的仿真包，不应改动；Nav2 的控制器也没有
  “外部速度比例”接口。把限幅放在两者之间，既能实现真正的 corridor 降速，
  又能在 A/B 中保持同一条控制链（所有臂都经过本节点，只是 scale 不同）。

契约：
  - 订阅 ``/cmd_vel`` (Twist) 与 ``/navigation/speed_scale`` (Float32)；
  - 发布 ``/cmd_vel_scaled`` (Twist)，只缩放 linear.x / angular.z；
  - scale 超过 ``timeout_s`` 没更新则回退 1.0，避免补丁节点死后永久降速；
  - 默认 scale=1.0，即“直通”，不改变 baseline 行为。
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32

from .speed_limit_logic import clamp_scale


class CmdVelSpeedLimiter(Node):

    def __init__(self):
        super().__init__("cmd_vel_speed_limiter")
        # use_sim_time 决定 _now() 的时钟域：仿真 true（跟 /clock）；
        # 实车无 /clock 必须从 launch 传 false，否则 now() 恒为 0，
        # 超时回退逻辑（scale 失联回 1.0）永远不触发。
        # 注意：rclpy 对 use_sim_time 有内置自动声明——直接 declare 会抛
        # ParameterAlreadyDeclaredException、节点启动即死。必须 has_parameter
        # 守卫（2026-11-13 学费：毒掉四臂 5 轮 SR=0 数据）。
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.declare_parameter("input_topic", "/cmd_vel")
        self.declare_parameter("output_topic", "/cmd_vel_scaled")
        self.declare_parameter("scale_topic", "/navigation/speed_scale")
        self.declare_parameter("default_scale", 1.0)
        self.declare_parameter("min_scale", 0.2)
        self.declare_parameter("max_scale", 1.0)
        self.declare_parameter("timeout_s", 5.0)   # 仿真秒

        self.default_scale = clamp_scale(
            self.get_parameter("default_scale").value,
            self.get_parameter("min_scale").value,
            self.get_parameter("max_scale").value)
        self.min_scale = float(self.get_parameter("min_scale").value)
        self.max_scale = float(self.get_parameter("max_scale").value)
        self.timeout_s = float(self.get_parameter("timeout_s").value)
        self._scale = self.default_scale
        self._scale_stamp = None

        self.pub = self.create_publisher(
            Twist, self.get_parameter("output_topic").value, 10)
        self.create_subscription(
            Twist, self.get_parameter("input_topic").value,
            self._on_cmd, 10)
        self.create_subscription(
            Float32, self.get_parameter("scale_topic").value,
            self._on_scale, 10)
        self.get_logger().info(
            f"speed limiter: {self.get_parameter('input_topic').value} -> "
            f"{self.get_parameter('output_topic').value} "
            f"(scale {self.min_scale}-{self.max_scale})")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scale(self, msg):
        self._scale = clamp_scale(msg.data, self.min_scale, self.max_scale)
        self._scale_stamp = self._now()

    def _effective_scale(self):
        if self._scale_stamp is None:
            return self.default_scale
        if self._now() - self._scale_stamp > self.timeout_s:
            return self.default_scale
        return self._scale

    def _on_cmd(self, msg):
        s = self._effective_scale()
        out = Twist()
        out.linear.x = float(msg.linear.x) * s
        out.angular.z = float(msg.angular.z) * s
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelSpeedLimiter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
