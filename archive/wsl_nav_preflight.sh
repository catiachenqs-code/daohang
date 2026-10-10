#!/bin/bash
# Nav2 首跑预检：清掉与导航冲突的遗留进程，验仿真活着，同步 SPL 代码
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

echo "=== 1) 清理与导航冲突的遗留 ==="
pkill -f async_slam_toolbox 2>/dev/null && echo "slam_toolbox 已杀（避免抢 map->odom）" || echo "slam_toolbox 本就不在"
pkill -f cmd_vel_to_joints 2>/dev/null && echo "旧 cmd_vel 转换器已杀" || echo "无旧转换器"
pkill -f patrol.py 2>/dev/null; pkill -f map_saver 2>/dev/null
sleep 2

echo "=== 2) 仿真健康检查 ==="
timeout 10 ros2 topic hz /scan_raw --window 3 2>&1 | head -1
timeout 8 ros2 topic echo /clock --once 2>/dev/null | grep -m1 sec

echo "=== 3) 同步 SPL 版 eval_metrics ==="
cp /mnt/d/导航/ranger_mini_v3_navigation/ranger_mini_v3_navigation/eval_metrics.py \
   ~/ranger_ws/src/ranger_mini_v3_navigation/ranger_mini_v3_navigation/
cd ~/ranger_ws && colcon build --packages-select ranger_mini_v3_navigation 2>&1 | tail -1
source install/setup.bash

echo "=== 4) 真值当前位置（给 AMCL 初值用） ==="
timeout 8 ros2 topic echo /ground_truth/odom --once 2>/dev/null | grep -A5 "position:\|orientation:" | head -12
echo "PREFLIGHT_DONE"
