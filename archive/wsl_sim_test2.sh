#!/bin/bash
# 冒烟测试 v2：带 WSL 环境修复
#   1) IGN_GAZEBO_SYSTEM_PLUGIN_PATH -> ign_ros2_control 插件可被找到
#   2) LIBGL_ALWAYS_SOFTWARE=1 -> 绕开 WSLg 的 d3d12 半支持，用 llvmpipe 软件渲染
cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe

timeout 150 ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim2.log 2>&1 &
LAUNCH_PID=$!

sleep 80

echo "=== 话题 ==="
timeout 10 ros2 topic list 2>/dev/null | grep -E "scan|odom|clock|tf|joint_states" || echo "(无相关话题)"
echo ""
echo "=== /scan 频率 ==="
timeout 12 ros2 topic hz /scan --window 5 2>&1 | head -2
echo ""
echo "=== 控制器 ==="
timeout 10 ros2 control list_controllers 2>/dev/null || echo "(查询失败)"
echo ""
echo "=== 错误检查 ==="
grep -icE "error|fail|abort|Unimplemented" /tmp/sim2.log | xargs echo "错误行数:"
echo ""
echo "=== sim2.log 尾部 ==="
tail -8 /tmp/sim2.log
echo ""
echo "=== SMOKE2_DONE ==="
kill $LAUNCH_PID 2>/dev/null
wait $LAUNCH_PID 2>/dev/null
