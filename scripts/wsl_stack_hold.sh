#!/bin/bash
# 仿真+导航 一体常驻编排器（由 Windows 隐藏窗口的 wsl.exe 持有）
# 日志：/tmp/stack.log（编排器）/tmp/sim.log /tmp/nav.log
pkill -f "laboratory_sim.launch" 2>/dev/null
pkill -f "navigation.launch" 2>/dev/null
pkill -f "ign gazebo" 2>/dev/null
pkill -f rviz2 2>/dev/null
pkill -f cmd_vel_to_joints 2>/dev/null
pkill -f async_slam_toolbox 2>/dev/null
sleep 3

cd ~/ranger_ws
# WSL2 的 /dev/shm + FastDDS SHM 传输会留僵尸端口锁（幽灵服务/秒拒根因之一）→ 纯 UDP
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# WSL2 vEthernet 上 FastDDS 服务响应会丢包（lifecycle 卡死根因）→ 强制 loopback
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}

echo "[$(date +%H:%M:%S)] 启动仿真..." | tee /tmp/stack.log
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
SIM_PID=$!

# 等仿真出激光（最多150s）——用会退出的 echo --once 探测
SCAN_OK=0
for i in $(seq 1 30); do
    sleep 5
    if timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1; then
        SCAN_OK=1; break
    fi
done
[ "$SCAN_OK" = "1" ] && echo "[$(date +%H:%M:%S)] 仿真就绪" | tee -a /tmp/stack.log || echo "[$(date +%H:%M:%S)] 仿真超时！" | tee -a /tmp/stack.log

# 启动导航栈；AMCL 生命周期没激活（Humble/FastDDS 启动竞态）则重启重试
nav_up() {
    for i in $(seq 1 30); do
        sleep 2
        st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null)
        case "$st" in *active*) return 0;; esac
    done
    return 1
}

NAV_PID=""
NAV_TRY=0
MAX_NAV_TRY=3
while [ "$NAV_TRY" -lt "$MAX_NAV_TRY" ]; do
    NAV_TRY=$((NAV_TRY+1))
    echo "[$(date +%H:%M:%S)] 启动导航栈 (第 $NAV_TRY/$MAX_NAV_TRY 次)..." | tee -a /tmp/stack.log
    setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=true \
        > /tmp/nav.log 2>&1 &
    NAV_PID=$!
    if nav_up; then
        echo "[$(date +%H:%M:%S)] 导航栈就绪 (amcl=$st)" | tee -a /tmp/stack.log
        break
    fi
    echo "[$(date +%H:%M:%S)] 导航栈未就绪 (amcl=$st)，5s 后重启" | tee -a /tmp/stack.log
    kill "$NAV_PID" 2>/dev/null
    pkill -f "navigation.launch" 2>/dev/null
    pkill -f rviz2 2>/dev/null
    pkill -f cmd_vel_to_joints 2>/dev/null
    sleep 5
done

# 常驻：两边都活着就等，任一死亡则记录并退出
while true; do
    sleep 30
    SIM_OK=$(kill -0 $SIM_PID 2>/dev/null && echo 1 || echo 0)
    NAV_OK=$(kill -0 $NAV_PID 2>/dev/null && echo 1 || echo 0)
    echo "[$(date +%H:%M:%S)] sim=$SIM_OK nav=$NAV_OK" >> /tmp/stack.log
    if [ "$SIM_OK" = "0" ] || [ "$NAV_OK" = "0" ]; then
        echo "[$(date +%H:%M:%S)] 组件死亡，编排器退出" >> /tmp/stack.log
        break
    fi
done
