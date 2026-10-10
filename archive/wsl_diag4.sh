#!/bin/bash
echo "=== launch 树进程 ==="
pgrep -af "ros2 launch|simulation_supervisor|scan_republisher|ground_truth_odom|parameter_bridge" | head -6
echo ""
echo "=== 全部话题 ==="
source /opt/ros/humble/setup.bash
timeout 10 ros2 topic list 2>/dev/null | head -15
echo ""
echo "=== sim_gui.log 尾部 ==="
tail -12 /tmp/sim_gui.log
echo ""
echo "=== 渲染/传感器崩溃迹象 ==="
grep -iE "ogre|render|sensor|abort|exception" /tmp/sim_gui.log | tail -6
