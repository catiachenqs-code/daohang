#!/bin/bash
# 彻底脱离会话的仿真启动：setsid+nohup，进程不随 wsl.exe 客户端退出而死
# （后台任务 10 分钟超时杀不掉它；WSL 虚拟机因进程存活而保活）
pkill -f "laboratory_sim.launch" 2>/dev/null
pkill -f "ign gazebo" 2>/dev/null
pkill -f "navigation.launch" 2>/dev/null
pkill -f rviz2 2>/dev/null
sleep 2

cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}

setsid nohup ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 < /dev/null &
echo "SIM_DETACHED pid=$!"
