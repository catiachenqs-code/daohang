#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
echo "=== /scan 发布者与QoS ==="
timeout 10 ros2 topic info /scan -v 2>&1 | grep -E "Publisher count|Reliability|Durability" | head -6
echo ""
echo "=== hz 显式 best_effort ==="
timeout 15 ros2 topic hz /scan --qos-reliability best_effort --window 5 2>&1 | head -1
echo ""
echo "=== scan_raw (桥接原始) hz ==="
timeout 15 ros2 topic hz /scan_raw --window 5 2>&1 | head -1
