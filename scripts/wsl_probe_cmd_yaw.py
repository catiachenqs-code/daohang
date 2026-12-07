#!/usr/bin/env python3
"""Probe cmd_vel vs ground-truth yaw/position over a window (docking diagnostics).

Prints one line per second: commanded vx/wz, measured gt yaw, yaw rate, xy.
Useful to tell "controller not commanding rotation" apart from
"base commanded but not rotating" (steering/skid/latency).

Usage (inside WSL, ROS env + domain sourced):
    python3 wsl_probe_cmd_yaw.py [seconds]
"""
from __future__ import annotations

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

window = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0

rclpy.init()
node = rclpy.create_node("cmd_yaw_probe")
state = {"vx": 0.0, "wz": 0.0, "yaw": None, "x": 0.0, "y": 0.0, "t": None, "prev": None}


def q2yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def on_cmd(m: Twist):
    state["vx"] = m.linear.x
    state["wz"] = m.angular.z


def on_out(m: Twist):
    state["out_vx"] = m.linear.x
    state["out_wz"] = m.angular.z


def on_gt(m: Odometry):
    p = m.pose.pose.position
    state["x"], state["y"] = p.x, p.y
    state["yaw"] = q2yaw(m.pose.pose.orientation)


node.create_subscription(Twist, "/cmd_vel_raw", on_cmd, 20)
node.create_subscription(Twist, "/cmd_vel", on_out, 20)
node.create_subscription(Odometry, "/ground_truth/odom", on_gt, 20)

t_end = time.monotonic() + window
next_print = time.monotonic()
prev = None
print("t_wall  raw_vx  raw_wz  out_vx  out_wz  gt_yaw  dyaw/s  x  y")
while time.monotonic() < t_end:
    rclpy.spin_once(node, timeout_sec=0.02)
    now = time.monotonic()
    if now >= next_print:
        next_print += 1.0
        yaw = state["yaw"]
        rate = float("nan")
        if yaw is not None and prev is not None:
            d = math.atan2(math.sin(yaw - prev[1]), math.cos(yaw - prev[1]))
            rate = d / max(1e-6, now - prev[0])
        if yaw is not None:
            prev = (now, yaw)
        print(f"{now - t_end + window:6.1f}  {state['vx']:+.3f}  {state['wz']:+.3f}  "
              f"{state['out_vx']:+.3f}  {state['out_wz']:+.3f}  "
              f"{'n/a' if yaw is None else f'{yaw:+.3f}'}  {rate:+.3f}  "
              f"{state['x']:+.3f}  {state['y']:+.3f}")
node.destroy_node()
rclpy.try_shutdown()
