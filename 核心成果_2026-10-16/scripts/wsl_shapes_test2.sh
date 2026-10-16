#!/bin/bash
# shapes 世界健康复查：ign 原生话题列表 + /stats 数据流 + CPU 基线
pkill -9 -f "ign gazebo" 2>/dev/null
sleep 2
source /opt/ros/humble/setup.bash
cd /tmp
setsid ign gazebo -s -r shapes.sdf > /tmp/shapes.log 2>&1 &
sleep 15
echo "--- 话题列表 ---"
timeout -k 2 8 ign topic -l 2>&1 | head -8
echo "--- /stats 一条 ---"
timeout -k 2 8 ign topic -e /stats --num 1 2>&1 | grep -m2 "sim_time\|real_time" || echo STATS_DEAD
CPU=$(ps aux | grep "[i]gn gazebo" | head -1 | awk '{print $3}')
echo "server CPU = ${CPU}%"
pkill -9 -f "shapes.sdf"
echo SHAPES2_DONE
