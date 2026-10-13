#!/bin/bash
# 仪器校准：ign topic -e /stats 的完整裸输出（不过滤）
pkill -9 -f "ign gazebo" 2>/dev/null
sleep 2
source /opt/ros/humble/setup.bash
cd /tmp
setsid ign gazebo -s -r shapes.sdf > /tmp/shapes.log 2>&1 &
sleep 15
echo "--- ign topic -i /stats（话题信息）---"
timeout -k 2 8 ign topic -i /stats 2>&1 | head -8
echo "--- ign topic -e /stats 裸输出前 12 行 ---"
timeout -k 2 8 ign topic -e -t /stats -n 1 2>&1 | head -12
echo "--- 退出码: $? ---"
pkill -9 -f shapes.sdf
echo RAW_DONE
