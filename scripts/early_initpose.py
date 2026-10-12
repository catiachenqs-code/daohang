#!/usr/bin/env python3
"""向 AMCL 发出生点初值 (2.3, 2.4, yaw=π/2)，持续 3 秒（解锁 map->odom）。"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    rclpy.init()
    n = rclpy.create_node("early_initpose")
    n.set_parameters([rclpy.parameter.Parameter(
        "use_sim_time", rclpy.Parameter.Type.BOOL, True)])
    pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    m = PoseWithCovarianceStamped()
    m.header.frame_id = "map"
    m.pose.pose.position.x = 2.3
    m.pose.pose.position.y = 2.4
    m.pose.pose.orientation.z = math.sin(math.pi / 4)
    m.pose.pose.orientation.w = math.cos(math.pi / 4)
    end = time.time() + 3
    while time.time() < end:
        m.header.stamp = n.get_clock().now().to_msg()
        pub.publish(m)
        rclpy.spin_once(n, timeout_sec=0.2)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
