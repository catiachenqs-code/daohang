#!/usr/bin/env python3
"""Measure Gazebo real-time factor (RTF) from /clock by regressing sim time on wall time.

Why: sampling /clock twice with `ros2 topic echo --once` includes CLI startup
latency (~0.5-1 s) in the wall interval, which under-reports RTF. This probe
subscribes once, records (wall, sim) pairs over a fixed window, and reports the
least-squares slope = sim seconds per wall second.

Usage (inside WSL, ROS env sourced):
    python3 wsl_clock_rtf.py [window_seconds]
"""
from __future__ import annotations

import sys
import time

import rclpy
from rosgraph_msgs.msg import Clock

window = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0

rclpy.init()
node = rclpy.create_node("clock_rtf_probe")
samples: list[tuple[float, float]] = []


def on_clock(msg: Clock) -> None:
    samples.append((time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9))


node.create_subscription(Clock, "/clock", on_clock, 50)
t_end = time.monotonic() + window
while time.monotonic() < t_end:
    rclpy.spin_once(node, timeout_sec=0.05)
node.destroy_node()
rclpy.try_shutdown()

if len(samples) < 3:
    print(f"clock_samples={len(samples)} (insufficient)")
    sys.exit(1)

# least squares slope of sim vs wall
n = len(samples)
tw = [s[0] for s in samples]
ts = [s[1] for s in samples]
mw = sum(tw) / n
ms = sum(ts) / n
num = sum((a - mw) * (b - ms) for a, b in samples)
den = sum((a - mw) ** 2 for a in tw)
rtf = num / den if den else float("nan")

span_wall = tw[-1] - tw[0]
span_sim = ts[-1] - ts[0]
print(f"clock_samples={n} window={window:.1f}s wall_span={span_wall:.2f}s "
      f"sim_span={span_sim:.2f}s rtf_ls={rtf:.3f} rtf_endpoint={span_sim / span_wall:.3f}")
print(f"clock_msg_rate_hz={n / span_wall:.1f} sim_first={ts[0]:.2f} sim_last={ts[-1]:.2f}")
