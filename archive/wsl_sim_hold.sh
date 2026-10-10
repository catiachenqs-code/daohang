#!/bin/bash
# 常驻版：起仿真（RViz via WSLg），然后本会话不退出——
# 只要本进程活着，wsl.exe 客户端就活着，WSL 虚拟机就不会被回收。
pkill -f "laboratory_sim.launch" 2>/dev/null
pkill -f "ign gazebo" 2>/dev/null
pkill -f "gz sim" 2>/dev/null
pkill -f rviz2 2>/dev/null
sleep 2

cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}

ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=true enable_cameras:=false \
    > /tmp/sim_gui.log 2>&1 &
LAUNCH_PID=$!
echo "LAUNCHED pid=$LAUNCH_PID, holding session..."

# 保持会话：每 30s 报一次仿真是否存活
while kill -0 $LAUNCH_PID 2>/dev/null; do
    sleep 30
done
echo "SIM_DIED at $(date)"
tail -10 /tmp/sim_gui.log
