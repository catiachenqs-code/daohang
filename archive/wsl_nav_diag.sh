#!/bin/bash
echo "=== VM 启动时间 ==="
uptime -s; uptime
echo ""
echo "=== 相关进程 ==="
pgrep -af "laboratory_sim|ign gazebo|navigation.launch|rviz2" | head -6 || echo "(全没了)"
echo ""
echo "=== /tmp/nav.log 尾部 ==="
tail -15 /tmp/nav.log 2>/dev/null || echo "(不存在)"
echo ""
echo "=== /tmp/sim.log 尾部 ==="
tail -6 /tmp/sim.log 2>/dev/null || echo "(不存在)"
