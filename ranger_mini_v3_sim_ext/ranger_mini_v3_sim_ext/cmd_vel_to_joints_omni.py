#!/usr/bin/env python3
"""支持四轮正切原地自转与横移 (linear.y) 的仿真底盘速度转换节点。

相比上游 cmd_vel_to_joints.py 的三点改进：
1. 原地旋转采用四轮精确切向角 (±42°)，消除 ±90° 侧滑摩擦卡滞；
2. 看门狗采用 ROS 时钟 (兼容 use_sim_time 低实时率软件渲染)，避免 0.5s 墙钟误触发；
3. 零速停车时仅归零轮速、保持当前舵角，避免微调/自转间隙四轮反复回零摆动。
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray

from .omni_kinematics import compute_omni_4ws


class CmdVelToJointsOmni(Node):
    """订阅 ``/cmd_vel``，计算 4WS 转向角与轮速并下发 Gazebo 控制器。"""

    def __init__(self):
        super().__init__("cmd_vel_to_joints_omni")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("cmd_timeout_s", 1.0)
        self.pub_steer = self.create_publisher(
            Float64MultiArray, "/steering_position_controller/commands", 10
        )
        self.wheel_joints = [
            "fl_wheel_joint",
            "fr_wheel_joint",
            "rl_wheel_joint",
            "rr_wheel_joint",
        ]
        self.pub_wheels = [
            self.create_publisher(
                Float64, f"/model/ranger_mini_v3/joint/{j}/cmd_vel", 10
            )
            for j in self.wheel_joints
        ]
        self._last_steers = [0.0, 0.0, 0.0, 0.0]
        self._last_cmd_s = self._now_s()
        self._motion_active = False
        self.create_subscription(
            Twist,
            self.get_parameter("cmd_vel_topic").value,
            self._on_cmd,
            10,
        )
        self.create_timer(0.1, self._watchdog)
        self.get_logger().info("cmd_vel_to_joints_omni 就绪（切向自转 + 仿真时钟看门狗 + 可选横移）")

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def send_zero(self, reset_steer: bool = False):
        if reset_steer:
            self._last_steers = [0.0, 0.0, 0.0, 0.0]
            self.pub_steer.publish(Float64MultiArray(data=self._last_steers))
        for pub in self.pub_wheels:
            pub.publish(Float64(data=0.0))

    def _watchdog(self):
        now_s = self._now_s()
        if now_s <= 0.0:
            return
        timeout_s = float(self.get_parameter("cmd_timeout_s").value)
        if self._motion_active and (now_s - self._last_cmd_s) > timeout_s:
            self.send_zero(reset_steer=False)
            self._motion_active = False

    def _on_cmd(self, msg: Twist):
        now_s = self._now_s()
        if now_s > 0.0:
            self._last_cmd_s = now_s
        steers, omegas = compute_omni_4ws(
            msg.linear.x, msg.linear.y, msg.angular.z
        )
        moving = any(abs(o) > 1e-4 for o in omegas)
        self._motion_active = moving
        if moving:
            self._last_steers = list(steers)
            self.pub_steer.publish(Float64MultiArray(data=self._last_steers))
        for pub, omega in zip(self.pub_wheels, omegas):
            pub.publish(Float64(data=float(omega)))


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToJointsOmni()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.send_zero(reset_steer=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
