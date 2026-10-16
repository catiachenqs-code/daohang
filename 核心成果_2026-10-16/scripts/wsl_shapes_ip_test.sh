#!/bin/bash
# IGN_IP 回环覆盖实验：数据面是否被"通告地址失效"卡死
export IGN_IP=127.0.0.1
pkill -9 -f "ign gazebo" 2>/dev/null
sleep 2
source /opt/ros/humble/setup.bash
cd /tmp
setsid ign gazebo -s -r shapes.sdf > /tmp/shapes.log 2>&1 &
sleep 15
echo "--- IGN_IP=127.0.0.1 下 /stats ---"
timeout -k 2 8 ign topic -e /stats --num 1 2>&1 | grep -m2 "sim_time\|real_time" || echo STATS_DEAD
pkill -9 -f shapes.sdf
echo IP_TEST_DONE
