#!/bin/bash
# 导航栈启动（脱离会话）：map_server+AMCL+Nav2 全家 + cmd_vel转换器 + RViz
cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe

setsid nohup ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=true \
    > /tmp/nav.log 2>&1 < /dev/null &
echo "NAV_DETACHED pid=$!"
