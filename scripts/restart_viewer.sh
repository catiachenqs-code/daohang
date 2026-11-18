#!/bin/bash
# 重开 RViz 观察窗（2026-11-13）：
#   ① 与批次完全一致的 DDS 环境（UDPv4 + 本机回环，绕开烂掉的 SHM 锁）
#   ② 软渲染两件套（llvmpipe，绝不碰 GPU）
#   ③ nav2 默认视图配置（地图/路径/代价地图/机器人全显示）
pkill -9 -f "[r]viz2"
sleep 2
source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
setsid ros2 run rviz2 rviz2 \
    -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz \
    --ros-args -p use_sim_time:=true > /tmp/viewer_rviz.log 2>&1 &
sleep 12
echo "rviz_procs=$(pgrep -cf rviz2)"
echo "== rviz 日志尾 =="
grep -vE "^$" /tmp/viewer_rviz.log 2>/dev/null | tail -4
echo "== /map 订阅者数（≥2 说明 rviz 已订上） =="
timeout -k 2 8 ros2 topic info /map 2>/dev/null | grep -A1 "Subscription count" | head -3
