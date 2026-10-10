#!/bin/bash
echo "=== /tmp/slam.log 尾部 ==="
tail -15 /tmp/slam.log 2>/dev/null || echo "(文件不存在)"
echo ""
echo "=== /tmp/cmdvel.log 尾部 ==="
tail -5 /tmp/cmdvel.log 2>/dev/null || echo "(文件不存在)"
echo ""
echo "=== 清理巡逻残余 ==="
pkill -f patrol.py 2>/dev/null; pkill -f cmd_vel_to_joints 2>/dev/null; pkill -f online_async 2>/dev/null
sleep 1
echo "已清理"
