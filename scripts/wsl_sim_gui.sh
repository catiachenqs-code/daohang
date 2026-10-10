#!/bin/bash
# 起仿真（无头 Gazebo + WSLg 弹 RViz 传感器视图），nohup 保持后台运行
pkill -f "laboratory_sim.launch" 2>/dev/null
pkill -f "ign gazebo" 2>/dev/null
pkill -f "gz sim" 2>/dev/null
sleep 2

cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}

nohup ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=true enable_cameras:=false \
    > /tmp/sim_gui.log 2>&1 &
echo "LAUNCHED pid=$!"
