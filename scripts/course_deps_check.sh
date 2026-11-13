#!/bin/bash
# 教程命令依赖体检（2026-11-13）：P 章里用到的包在本机是否都在
for p in teleop_twist_keyboard rqt_graph rqt_plot ros2controlcli ros2ctl \
         tf2_tools nav2_map_server pointcloud_to_laserscan \
         pointcloud_to_laserscan_node nav2_amcl nav2_bt_navigator \
         nav2_controller nav2_planner nav2_smoother nav2_behaviors; do
    if [ -d "/opt/ros/humble/share/$p" ]; then
        echo "OK      $p"
    else
        echo "MISSING $p"
    fi
done
echo ---
ros2 pkg executables teleop_twist_keyboard 2>/dev/null || echo "(teleop 无包)"
ros2 pkg executables pointcloud_to_laserscan 2>/dev/null || echo "(p2l 无包)"
