#!/bin/bash
# 真·GUI 仿真对照实验：带 Gazebo 窗口起仿真（无导航无补丁），
# 排查"无头服务器 CPU 空转"是否 GUI 模式独有。日志 /tmp/sim_gui_test.log
exec > /tmp/sim_gui_test.log 2>&1
cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}

echo "[$(date +%H:%M:%S)] 起 GUI 仿真..."
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=true start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
sleep 5
for i in $(seq 1 40); do
    sleep 5
    c=$(ps aux | grep "[i]gn gazebo" | grep -v gui | head -1 | awk '{print $3}')
    t=$(timeout -k 2 4 ros2 topic echo /clock --once --field clock.sec 2>/dev/null)
    echo "[$(date +%H:%M:%S)] server_cpu=${c}% sim_sec=${t:-DEAD}"
    [ -n "$t" ] && [ "$i" -ge 8 ] && { echo GUI_SIM_HEALTHY; exit 0; }
done
echo GUI_SIM_STILL_SPIRALS
