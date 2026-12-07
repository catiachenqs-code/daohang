#!/usr/bin/env python3
"""给在线 slam_toolbox 喂一份合成数据（不需要 Gazebo）：/scan + odom->base_link + base_link->雷达。

用途：只做启动与参数核对。slam_toolbox 有些参数（如 max_laser_range）要收到第一帧
扫描后才声明，没有数据流就查不到；喂入后即可核对它们是否吃到了 yaml 的值。
场景是边长 6 m 的方形空房间，机器人静止在中心，纯属构造数据，不对应任何真实场地。
用法：python3 wsl_slam_feed_scan.py [雷达frame] [雷达x偏移]   （默认 rslidar、0.41）
"""
import math
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

HALF = 3.0          # 方形房间半边长，米（构造值）
N_BEAMS = 360


def room_range(angle, half, lidar_x):
    """从 (lidar_x, 0) 沿 angle 射向方形房间四壁的距离。"""
    c, s = math.cos(angle), math.sin(angle)
    best = float("inf")
    if abs(c) > 1e-9:
        t = ((half if c > 0 else -half) - lidar_x) / c
        if t > 0:
            best = min(best, t)
    if abs(s) > 1e-9:
        t = (half if s > 0 else -half) / s
        if t > 0:
            best = min(best, t)
    return best


class Feeder(Node):
    def __init__(self, scan_frame, lidar_x):
        super().__init__("slam_feed_scan")
        self._frame = scan_frame
        self._pub = self.create_publisher(LaserScan, "/scan", 10)
        self._tf = TransformBroadcaster(self)
        static = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = "base_link"
        st.child_frame_id = scan_frame
        st.transform.translation.x = lidar_x
        st.transform.rotation.w = 1.0
        static.sendTransform(st)
        inc = 2.0 * math.pi / N_BEAMS
        self._ranges = [room_range(-math.pi + i * inc, HALF, lidar_x)
                        for i in range(N_BEAMS)]
        self._inc = inc
        self.create_timer(0.1, self._tick)

    def _tick(self):
        stamp = self.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        tf.transform.rotation.w = 1.0
        self._tf.sendTransform(tf)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self._frame
        scan.angle_min = -math.pi
        scan.angle_max = -math.pi + (N_BEAMS - 1) * self._inc
        scan.angle_increment = self._inc
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = 0.1
        scan.range_max = 20.0
        scan.ranges = [float(r) for r in self._ranges]
        self._pub.publish(scan)


def main():
    frame = sys.argv[1] if len(sys.argv) > 1 else "rslidar"
    lidar_x = float(sys.argv[2]) if len(sys.argv) > 2 else 0.41
    rclpy.init()
    node = Feeder(frame, lidar_x)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
