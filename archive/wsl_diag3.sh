#!/bin/bash
echo "=== rviz 相关进程 ==="
ps aux | grep -i rviz | grep -v grep || echo "(rviz2 进程不存在)"
echo ""
echo "=== sim_gui.log 里 rviz 相关 ==="
grep -iE "rviz" /tmp/sim_gui.log | head -10 || echo "(日志无 rviz 字样)"
echo ""
echo "=== 仿真主进程还在吗 ==="
ps aux | grep -E "ign gazebo|gz sim|simulation_supervisor" | grep -v grep | awk '{print $11, $12, $13}' | head -5 || echo "(仿真进程不在了)"
echo ""
echo "=== DISPLAY / WAYLAND ==="
echo "DISPLAY=$DISPLAY WAYLAND_DISPLAY=$WAYLAND_DISPLAY XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR"
ls /mnt/wslg 2>/dev/null | head -5
