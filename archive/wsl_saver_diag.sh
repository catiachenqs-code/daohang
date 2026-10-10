#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
echo "=== map_saver 进程 ==="
pgrep -af map_saver | head -3 || echo "(无)"
echo ""
echo "=== /map 能收到吗（best_effort+transient 试探） ==="
timeout 12 ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable 2>/dev/null | head -6 || echo "(transient_local 收不到)"
echo ""
echo "=== /map 发布者 QoS ==="
timeout 8 ros2 topic info /map -v 2>/dev/null | grep -E "Publisher count|Reliability|Durability" | head -4
