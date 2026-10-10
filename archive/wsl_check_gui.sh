#!/bin/bash
echo "=== rviz2 进程数 ==="
pgrep -fc rviz2 || echo 0
echo "=== gazebo 进程 ==="
pgrep -af "ign gazebo|gz sim" | head -2
echo "=== 仿真节点错误数 ==="
grep -ciE "\[ERROR\]" /tmp/sim_gui.log || true
echo "=== rviz 在日志中的行 ==="
grep -iE "rviz" /tmp/sim_gui.log | head -5
echo "=== /scan 频率 ==="
source /opt/ros/humble/setup.bash 2>/dev/null
timeout 10 ros2 topic hz /scan --window 3 2>&1 | head -1
