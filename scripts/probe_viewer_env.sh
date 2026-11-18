#!/bin/bash
# 观察窗诊断（2026-11-13）：批次栈的话题在不在 + 地图/时钟是否流动
source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
echo "== 关键话题 =="
ros2 topic list 2>/dev/null | grep -E "^/map$|^/clock$|^/scan$|^/amcl_pose$|^/tf$" | sort
echo "== /map 元数据 =="
timeout -k 2 10 ros2 topic echo /map --once --no-arr 2>/dev/null | head -6
echo "== /clock 频率(2s) =="
timeout -k 2 4 ros2 topic hz /clock 2>/dev/null | head -2
