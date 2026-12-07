#!/usr/bin/env python3
"""无头假底盘：响应 /cmd_vel、发布 map->base_link TF 与真值 /odom、提供 navigate_to_pose。

用途：没有 Gazebo/Nav2 时联调 docking_node（真控制器 + 真序列机）与 mission_manager。
- /cmd_vel：只积分 linear.x 与 angular.z，忽略 linear.y（与仿真底盘链路一致）。
- TF map->base_link：真值 + 高斯噪声（参数 est_sigma_xy/est_sigma_yaw），模拟 AMCL 估计误差。
- /odom：无噪声真值，坐标系 map（与 docking_node 的自估分开，评测只用这一路）。
- navigate_to_pose：按 nav_speed 直线滑行到目标，落点带高斯残差，模拟 Nav2 到 staging 的结果。
不模拟障碍、碰撞、延迟之外的任何动力学；不能替代 Gazebo 实验。
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

import random

from .fake_base_logic import (NoisyEstimator, clamp, glide_pose,
                              goal_with_error, step_unicycle, wrap_angle)


def _yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FakeBase(Node):
    def __init__(self):
        super().__init__('fake_base')
        self.declare_parameter('initial_pose', [0.0, 0.0, 0.0])
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('max_vx', 1.0)             # 假设值
        self.declare_parameter('max_wz', 1.5)             # 假设值
        self.declare_parameter('cmd_timeout_s', 0.5)      # 超时无指令 → 停车，同仿真看门狗
        self.declare_parameter('est_sigma_xy', 0.0)       # TF 估计噪声（AMCL 量级 0.07–0.14）
        self.declare_parameter('est_sigma_yaw', 0.0)
        self.declare_parameter('nav_speed', 0.5)          # 假设值：模拟 Nav2 滑行速度
        self.declare_parameter('nav_goal_sigma_xy', 0.05)   # 假设值：Nav2 到点残差
        self.declare_parameter('nav_goal_sigma_yaw', 0.05)
        self.declare_parameter('nav_fail', False)         # true = navigate_to_pose 一律失败
        self.declare_parameter('seed', 0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', '')         # 非空时发 map->odom 与 odom->base_link 两级 TF
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        p = lambda n: self.get_parameter(n).value
        ip = [float(v) for v in p('initial_pose')]
        if len(ip) != 3:
            raise RuntimeError('initial_pose 必须是 [x, y, yaw]')
        self._pose = tuple(ip)
        self._lock = threading.Lock()
        self._vx = 0.0
        self._wz = 0.0
        self._last_cmd = time.monotonic()
        self._busy_nav = False
        self._rng = random.Random(int(p('seed')) + 1)
        self._est = NoisyEstimator(p('est_sigma_xy'), p('est_sigma_yaw'), int(p('seed')))

        self._map = p('map_frame')
        self._odom = str(p('odom_frame') or '').strip()
        self._base = p('base_frame')
        self._dt = 1.0 / float(p('rate_hz'))
        cb = ReentrantCallbackGroup()
        self._tf_pub = TransformBroadcaster(self)
        self._odom_pub = self.create_publisher(Odometry, p('odom_topic'), 10)
        self.create_subscription(Twist, p('cmd_vel_topic'), self._on_cmd, 10,
                                 callback_group=cb)
        self.create_timer(self._dt, self._tick, callback_group=cb)
        self._nav = ActionServer(
            self, NavigateToPose, 'navigate_to_pose',
            execute_callback=self._exec_nav,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda h: CancelResponse.ACCEPT,
            callback_group=cb)
        self.get_logger().info('fake_base 就绪：初始位姿=%s est_sigma_xy=%.3f' % (
            self._pose, p('est_sigma_xy')))

    def _on_cmd(self, msg):
        with self._lock:
            self._vx = clamp(msg.linear.x, self.get_parameter('max_vx').value)
            self._wz = clamp(msg.angular.z, self.get_parameter('max_wz').value)
            self._last_cmd = time.monotonic()      # linear.y 被忽略（见文件头）

    def _tick(self):
        with self._lock:
            if self._busy_nav:
                pose = self._pose
            else:
                if time.monotonic() - self._last_cmd > self.get_parameter('cmd_timeout_s').value:
                    self._vx = 0.0
                    self._wz = 0.0
                self._pose = step_unicycle(self._pose, self._vx, self._wz, self._dt)
                pose = self._pose
            vx, wz = self._vx, self._wz
        self._publish(pose, vx, wz)

    def _publish(self, pose, vx, wz):
        stamp = self.get_clock().now().to_msg()
        est = self._est.estimate(pose)
        if self._odom:
            # map -> odom 携带 AMCL 级估计偏置；odom -> base_link 为真值里程计
            tf_mo = TransformStamped()
            tf_mo.header.stamp = stamp
            tf_mo.header.frame_id = self._map
            tf_mo.child_frame_id = self._odom
            dyaw = wrap_angle(est[2] - pose[2])
            cd, sd = math.cos(dyaw), math.sin(dyaw)
            tf_mo.transform.translation.x = est[0] - (cd * pose[0] - sd * pose[1])
            tf_mo.transform.translation.y = est[1] - (sd * pose[0] + cd * pose[1])
            tf_mo.transform.rotation.z = math.sin(dyaw / 2.0)
            tf_mo.transform.rotation.w = math.cos(dyaw / 2.0)
            self._tf_pub.sendTransform(tf_mo)

            tf_ob = TransformStamped()
            tf_ob.header.stamp = stamp
            tf_ob.header.frame_id = self._odom
            tf_ob.child_frame_id = self._base
            tf_ob.transform.translation.x = pose[0]
            tf_ob.transform.translation.y = pose[1]
            tf_ob.transform.rotation.z = math.sin(pose[2] / 2.0)
            tf_ob.transform.rotation.w = math.cos(pose[2] / 2.0)
            self._tf_pub.sendTransform(tf_ob)
        else:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._map
            tf.child_frame_id = self._base
            tf.transform.translation.x = est[0]
            tf.transform.translation.y = est[1]
            tf.transform.rotation.z = math.sin(est[2] / 2.0)
            tf.transform.rotation.w = math.cos(est[2] / 2.0)
            self._tf_pub.sendTransform(tf)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self._odom or self._map
        od.child_frame_id = self._base
        od.pose.pose.position.x = pose[0]
        od.pose.pose.position.y = pose[1]
        od.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
        od.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
        od.twist.twist.linear.x = vx
        od.twist.twist.angular.z = wz
        self._odom_pub.publish(od)

    def _exec_nav(self, goal_handle):
        p = lambda n: self.get_parameter(n).value
        g = goal_handle.request.pose.pose
        goal = (g.position.x, g.position.y, _yaw_from_quat(g.orientation))
        result = NavigateToPose.Result()
        with self._lock:
            if self._busy_nav:
                goal_handle.abort()
                return result
            self._busy_nav = True
            start = self._pose
        try:
            if p('nav_fail'):
                goal_handle.abort()
                return result
            end = goal_with_error(goal, p('nav_goal_sigma_xy'), p('nav_goal_sigma_yaw'), self._rng)
            dist = math.hypot(end[0] - start[0], end[1] - start[1])
            dur = max(0.2, dist / max(1e-3, float(p('nav_speed'))))
            t0 = time.monotonic()
            while True:
                frac = (time.monotonic() - t0) / dur
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return result
                with self._lock:
                    self._pose = glide_pose(start, end, frac)
                if frac >= 1.0:
                    break
                time.sleep(0.02)
            goal_handle.succeed()
            return result
        finally:
            with self._lock:
                self._busy_nav = False
                self._vx = 0.0
                self._wz = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = FakeBase()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
