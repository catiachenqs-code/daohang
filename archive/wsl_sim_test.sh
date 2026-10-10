#!/bin/bash
# 仿真冒烟测试：无头启动 → 等 75s → 查话题/频率/控制器 → 收尾
cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

timeout 150 ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
LAUNCH_PID=$!

sleep 75

echo "=== 话题 ==="
timeout 10 ros2 topic list 2>/dev/null | grep -E "scan|odom|clock|tf|joint_states" || echo "(无相关话题)"
echo ""
echo "=== /scan 频率 ==="
timeout 12 ros2 topic hz /scan --window 5 2>&1 | head -2
echo ""
echo "=== 控制器 ==="
timeout 10 ros2 control list_controllers 2>/dev/null || echo "(查询失败)"
echo ""
echo "=== sim.log 尾部 ==="
tail -15 /tmp/sim.log
echo ""
echo "=== SMOKE_DONE ==="
wait $LAUNCH_PID 2>/dev/null
