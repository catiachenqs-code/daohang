#!/bin/bash
echo "=== Gazebo/supervisor 相关行 ==="
grep -inE "supervisor|gz sim|ign gazebo|SIMULATION_GUARD|render|EGL|ogre|opengl|libGL|segfault|Aborted" /tmp/sim.log | head -20
echo ""
echo "=== 日志头 40 行（启动段）==="
head -40 /tmp/sim.log
echo ""
echo "=== 检查 EGL/软件渲染库是否安装 ==="
dpkg -l 2>/dev/null | grep -iE "libegl|libgl1-mesa|libglx-mesa0|libosmesa|mesa-utils" | awk '{print $2, $3}' | head -8
echo "---"
ls /usr/lib/x86_64-linux-gnu/libEGL* 2>/dev/null || echo "无 libEGL"
