#!/bin/bash
# 诊断 2：验证 --ros-args -p 写法能把参数真正送进 scenario_runner（dry_run 不动世界）
exec > /tmp/diag_pkgprefix.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1

SCEN_DIR=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/scenarios
echo "SCEN_DIR=[$SCEN_DIR]"
echo "--- --ros-args -p dry_run 版本 ---"
timeout -k 5 90 ros2 run ranger_mini_v3_navigation scenario_runner \
    --ros-args -p scenario_file:=$SCEN_DIR/pile_lifelong_scan.yaml \
    -p dry_run:=true 2>&1 | head -15
echo "DIAG2_DONE"
