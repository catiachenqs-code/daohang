#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
echo "=== 进程 ==="
pgrep -af "patrol|online_async|cmd_vel_to_joints" | awk '{print $1, $3, $4}' | head -4
echo ""
echo "=== 机器人当前位置 ==="
timeout 8 ros2 topic echo /ground_truth/odom --once 2>/dev/null | grep -A4 "position:" | head -5
echo ""
echo "=== /cmd_vel 频率（车在被驱动吗） ==="
timeout 8 ros2 topic hz /cmd_vel --window 5 2>&1 | head -1
echo ""
echo "=== /map 存在吗 ==="
timeout 8 ros2 topic list 2>/dev/null | grep -x "/map" || echo "(无)"
echo ""
echo "=== 负载 ==="
uptime
