#!/bin/bash
# W2 最小化隔离测试：仿真 + lifelong，不加巡逻不加事件。
# 目标：确定 slam_toolbox 在 lifelong 模式下能否稳定运行 5 分钟。
exec > /tmp/lifelong_minimal.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "[$(date +%H:%M:%S)] 清场"
pkill -f "laboratory_sim.launch"; pkill -f "[i]gn gazebo"
pkill -f async_slam_toolbox; sleep 3

echo "[$(date +%H:%M:%S)] 起仿真"
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
echo "仿真就绪"

echo "[$(date +%H:%M:%S)] 起 lifelong 建图（不加巡逻）"
setsid ros2 launch ranger_mini_v3_nav2 slam_lifelong.launch.py rviz:=false \
    > /tmp/lifelong.log 2>&1 &
LIFELONG_LAUNCH_PID=$!

# 每 30 秒查一次 slam_toolbox 进程状态 + 内存
for i in $(seq 1 10); do
    sleep 30
    ALIVE=$(pgrep -cf slam_toolbox 2>/dev/null || echo 0)
    MEM=$(ps aux | grep "[s]lam_toolbox" | awk '{print $6/1024}' | head -1)
    MAP_HZ=$(timeout -k 2 5 ros2 topic hz /map --window 2 2>&1 | head -1)
    echo "[$(date +%H:%M:%S)] i=$i alive=$ALIVE mem=${MEM:-0}MB map=${MAP_HZ:-DEAD}"
    if [ "$ALIVE" = "0" ]; then
        echo "!!! slam_toolbox 死了（i=$i，约 ${i}×30s）"
        tail -5 /tmp/lifelong.log
        echo "MINIMAL_FAIL"
        exit 1
    fi
done
echo "[$(date +%H:%M:%S)] 5 分钟存活，SLAM 稳定"
echo "MINIMAL_PASS"
