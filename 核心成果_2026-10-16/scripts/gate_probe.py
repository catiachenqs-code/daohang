#!/usr/bin/env python3
"""常驻式栈门禁探针（替代逐次 ros2 CLI 轮询——CLI 每次冷发现会间歇哑火）。

流程：等 amcl ACTIVE → 发出生点初值（解锁 map→odom）→ 等 bt_navigator ACTIVE
→ 打印 GATE_OK 退出 0。超时退出 1。
用法: python3 gate_probe.py [超时秒，默认 240]
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.node import Node


def main():
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 240.0
    rclpy.init()
    n = Node("gate_probe")
    n.set_parameters([rclpy.parameter.Parameter(
        "use_sim_time", rclpy.Parameter.Type.BOOL, True)])

    amcl_cli = n.create_client(GetState, "/amcl/get_state")
    bt_cli = n.create_client(GetState, "/bt_navigator/get_state")
    initpub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

    def state_of(cli):
        if not cli.service_is_ready():
            return ""
        fut = cli.call_async(GetState.Request())
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 3.0:
            rclpy.spin_until_future_complete(n, fut, timeout_sec=0.2)
        if not fut.done():
            return ""
        return {1: "unconfigured", 2: "inactive", 3: "active",
                4: "finalized"}.get(fut.result().current_state.id, "?")

    m = PoseWithCovarianceStamped()
    m.header.frame_id = "map"
    m.pose.pose.position.x = 2.3
    m.pose.pose.position.y = 2.4
    m.pose.pose.orientation.z = math.sin(math.pi / 4)
    m.pose.pose.orientation.w = math.cos(math.pi / 4)
    m.pose.covariance[0] = 0.05
    m.pose.covariance[7] = 0.05
    m.pose.covariance[35] = 0.03

    t0 = time.monotonic()
    sent = False
    amcl_s = bt_s = ""
    while time.monotonic() - t0 < timeout:
        amcl_s = state_of(amcl_cli)
        if amcl_s == "active" and not sent:
            for _ in range(3):
                m.header.stamp = n.get_clock().now().to_msg()
                initpub.publish(m)
                time.sleep(0.3)
            sent = True
            print("INITPOSE_SENT", flush=True)
        bt_s = state_of(bt_cli)
        if amcl_s == "active" and bt_s == "active":
            print("GATE_OK", flush=True)
            rclpy.shutdown()
            return 0
        time.sleep(2.0)
    print(f"GATE_TIMEOUT amcl={amcl_s} bt={bt_s}", flush=True)
    rclpy.shutdown()
    return 1


if __name__ == "__main__":
    sys.exit(main())
