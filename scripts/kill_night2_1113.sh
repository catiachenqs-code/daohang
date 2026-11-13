#!/bin/bash
# 夜批 v2 处置（2026-11-13 晨）：心跳 88 分钟断档 + 门禁空转 = VM 冻结/高龄病
# 处置：杀 v2 编排树 → Windows 侧 wsl --shutdown → 重拉（可重入）
echo "== 杀前 =="
pgrep -af "night2_1112" | grep -v pgrep || echo "(无 v2 进程)"
pgrep -cf "wsl_four_arm" || true
for p in $(pgrep -f "wsl_night2_1112"); do kill -9 "$p" && echo "killed $p"; done
for p in $(pgrep -f "wsl_four_arm"); do kill -9 "$p" && echo "killed $p"; done
for p in $(pgrep -f "wsl_matrix_run"); do kill -9 "$p" && echo "killed $p"; done
sleep 2
pkill -9 -f "[i]gn gazebo"; pkill -9 -f "[n]avigation.launch"
pkill -9 -f "[l]aboratory_sim"; pkill -9 -f "[a]sync_slam_toolbox"
pkill -9 -f "[p]atrol.py"; pkill -9 -f "[c]md_vel_to_joints"
pkill -9 -f "[e]val_runner"; pkill -9 -f "ros2 [b]ag"
sleep 2
echo "== 杀后 =="
pgrep -af "night2_1112" | grep -v pgrep || echo "(v2 已清)"
pgrep -cf "wsl_four_arm" || true
echo KILL2_DONE
