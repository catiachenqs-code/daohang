#!/bin/bash
# 夜批状态探针（2026-11-12）：守则四——复杂命令走脚本文件，防 wsl 中继吃 $/引号
D=/mnt/d/导航
echo "== 夜批进程 =="
pgrep -af "night_1111" | grep -v "pgrep" || echo "(无 night_1111 匹配)"
echo "== 冒烟/巡逻进程 =="
pgrep -c gazebo
pgrep -cf "patrol.py" || echo "patrol=0"
echo "== patrol1 最新心跳与新鲜度 =="
tail -2 /tmp/patrol1.log 2>/dev/null
stat -c "%n mtime: %y" /tmp/patrol1.log /tmp/night_1111.log 2>/dev/null
echo "== night log 尾 3 行 =="
tail -3 /tmp/night_1111.log 2>/dev/null
echo "== state.txt =="
cat "$D/experiments/2026-11-11_夜批/state.txt" 2>/dev/null || echo "(空)"
echo "== smoke log 尾 2 行 =="
tail -2 /tmp/lifelong_smoke.log 2>/dev/null
echo "== 当前时间 =="
date "+%F %T"
