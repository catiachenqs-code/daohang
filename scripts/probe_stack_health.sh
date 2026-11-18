#!/bin/bash
# 批次栈健康诊断（2026-11-13）：RViz 空白的根因定位
source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
echo "== lifecycle =="
echo -n "amcl: "; timeout -k 2 6 ros2 lifecycle get /amcl 2>/dev/null | head -1
echo -n "map_server: "; timeout -k 2 6 ros2 lifecycle get /map_server 2>/dev/null | head -1
echo -n "bt_navigator: "; timeout -k 2 6 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1
echo "== map→odom TF（3 秒内是否有） =="
timeout -k 2 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -E "Translation|does not exist" | head -2
echo "== /map 是否真有消息（10 秒） =="
timeout -k 2 10 ros2 topic echo /map --once --no-arr 2>/dev/null | head -3
echo "== rviz 日志里的根因行 =="
grep -iE "does not exist|no map|error" /tmp/viewer_rviz.log 2>/dev/null | grep -v "SHM" | head -4
