#!/bin/bash
# 无头二分实验：用 GUI 对照的裸环境跑无头（不加 LIBGL/UDPv4/LOCALHOST），
# 定位"无头空转"的触发者是 env 还是 headless 渲染本身。
exec > /tmp/headless_bisect.log 2>&1
cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
# 注意：刻意不 export LIBGL_ALWAYS_SOFTWARE / FASTDDS_* / ROS_LOCALHOST_ONLY
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}

echo "[$(date +%H:%M:%S)] 裸环境无头仿真..."
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 40); do
    sleep 5
    c=$(ps aux | grep "[i]gn gazebo" | head -1 | awk '{print $3}')
    t=$(timeout -k 2 4 ros2 topic echo /clock --once --field clock.sec 2>/dev/null | tail -1)
    echo "[$(date +%H:%M:%S)] server_cpu=${c}% sim_sec=${t:-DEAD}"
    [ -n "$t" ] && [ "$i" -ge 8 ] && { echo BARE_HEADLESS_HEALTHY; exit 0; }
done
echo BARE_HEADLESS_STILL_SPIRALS
