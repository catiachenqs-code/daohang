#!/bin/bash
# 机器人动没动（2026-11-13）：odom 两次采样 + 当前轮状态
source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
echo "== odom 采样 1（5 秒前） =="
timeout -k 2 8 ros2 topic echo /odom --once --no-arr --field pose.pose.position 2>/dev/null | head -3
sleep 5
echo "== odom 采样 2（现在） =="
timeout -k 2 8 ros2 topic echo /odom --once --no-arr --field pose.pose.position 2>/dev/null | head -3
echo "== 当前轮 console.log 尾 =="
LOG=$(ls -t /mnt/d/导航/experiments/four_arm/*/run_*/console.log 2>/dev/null | head -1)
echo "$LOG"
tail -3 "$LOG" 2>/dev/null | cut -c1-100
echo "== four_arm.log 尾 =="
tail -2 /tmp/four_arm.log 2>/dev/null | cut -c1-90
