#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
echo "=== /scan 速率 ==="
timeout 15 ros2 topic hz /scan --window 5 2>&1 | head -1
pkill -f rviz2 2>/dev/null
echo "rviz2 已关闭，CPU 让给 SLAM"
