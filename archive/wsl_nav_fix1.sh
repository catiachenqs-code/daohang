#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

echo "=== 1) 重编 nav2 包（让地图进 install） ==="
cd ~/ranger_ws && colcon build --packages-select ranger_mini_v3_nav2 2>&1 | tail -1
source install/setup.bash
ls install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/maps/

echo ""
echo "=== 2) 清理幽灵 scenario_runner ==="
pkill -f scenario_runner 2>/dev/null && echo "已清" || echo "无活进程（仅DDS残影）"

echo ""
echo "=== 3) 手动跑 controller_server 拿具体报错 ==="
timeout 12 /opt/ros/humble/lib/nav2_controller/controller_server \
    --ros-args --params-file ~/ranger_ws/src/ranger_mini_v3_nav2/config/nav2_params.yaml \
    -r /tf:=tf -r /tf_static:=tf_static -r cmd_vel:=cmd_vel_nav 2>&1 | grep -iE "exception|error|parameter|died|terminate" | head -6
echo "FIX1_DONE"
