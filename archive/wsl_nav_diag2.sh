#!/bin/bash
echo "=== controller_server 相关 ==="
grep -iE "controller_server" /tmp/nav.log | tail -8
echo ""
echo "=== amcl 相关 ==="
grep -iE "amcl" /tmp/nav.log | tail -10
echo ""
echo "=== 错误/崩溃行 ==="
grep -iE "error|died|failed|exception" /tmp/nav.log | grep -v "Errno" | tail -10
echo ""
echo "=== 完整节点列表 ==="
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
timeout 10 ros2 node list 2>/dev/null
