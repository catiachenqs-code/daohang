#!/bin/bash
# 双节点点火验证（2026-11-13，修 use_sim_time 双重声明后）：
# 每个节点裸启动 5 秒，出现 "异常/启动失败" 即 FAIL；正常应进入运行或静默退出。
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1

test_node() {  # $1=可执行名 $2=窗口秒数
    out=$(timeout -k 2 "$2" ros2 run ranger_mini_v3_navigation "$1" \
        --ros-args -r __node:=ignite_"$1" 2>&1)
    if echo "$out" | grep -q "ParameterAlreadyDeclaredException"; then
        echo "FAIL $1: use_sim_time 双重声明仍存在"
    elif echo "$out" | grep -qi "Traceback"; then
        echo "FAIL $1: 启动抛异常"
        echo "$out" | grep -A2 Traceback | head -4
    else
        echo "PASS $1（无异常退出）"
    fi
}

test_node cmd_vel_speed_limiter 5
test_node change_costmap_patcher 5
