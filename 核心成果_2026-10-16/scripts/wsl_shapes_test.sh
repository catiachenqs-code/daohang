#!/bin/bash
# 空世界对照：shapes.sdf 裸跑（无我们世界/机器人/ROS桥），定位 VM 层 vs 世界层
pkill -9 -f "ign gazebo" 2>/dev/null
sleep 2
source /opt/ros/humble/setup.bash
cd /tmp
setsid ign gazebo -s -r shapes.sdf > /tmp/shapes.log 2>&1 &
sleep 20
CPU=$(ps aux | grep "[i]gn gazebo" | head -1 | awk '{print $3}')
echo "shapes 世界 server CPU = ${CPU}%"
timeout -k 2 6 ign topic -e /clock --num 1 2>&1 | grep -m1 "sim_time\|sec" || echo "CLOCK_DEAD"
pkill -9 -f "shapes.sdf"
echo SHAPES_TEST_DONE
