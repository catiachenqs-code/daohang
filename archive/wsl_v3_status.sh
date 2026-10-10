#!/bin/bash
echo "=== v3脚本相关进程 ==="
pgrep -af "map_saver|map3|patrol|bash /mnt" | head -5 || echo "(无)"
echo ""
echo "=== lab 地图文件时间戳 ==="
ls -la /home/<user>/lab*.pgm 2>/dev/null
echo ""
echo "=== bash 里 v3 脚本还活着吗 ==="
pgrep -af "wsl_slam_map3" || echo "(脚本进程不在了)"
