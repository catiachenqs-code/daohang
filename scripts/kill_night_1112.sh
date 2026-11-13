#!/bin/bash
# 2026-11-12 晨处置：杀夜批编排树 + 残栈（VM 高龄 DDS 病，杀后整机重启）
# 守则：杀进程前后各数一遍；pkill 用 [x] 括号；复杂命令走脚本文件
echo "== 杀前盘点 =="
echo "night_procs=$(pgrep -cf night_1111)"
pgrep -af "night_1111" | grep -v pgrep || true
echo "four_arm_procs=$(pgrep -cf four_arm)"
echo "stack_procs=$(pgrep -cf 'ign gazebo')/$(pgrep -cf 'navigation.launch')/$(pgrep -cf 'async_slam_toolbox')/$(pgrep -cf 'patrol.py')"

echo "== 杀编排器（PID 精确打击） =="
for p in $(pgrep -f "wsl_night_1111"); do kill -9 "$p" && echo "killed $p"; done
for p in $(pgrep -f "wsl_four_arm"); do kill -9 "$p" && echo "killed $p"; done
for p in $(pgrep -f "wsl_matrix_run"); do kill -9 "$p" && echo "killed $p"; done
sleep 2

echo "== 杀残栈（模式打击） =="
pkill -9 -f "[i]gn gazebo" && echo gazebo_killed
pkill -9 -f "[n]avigation.launch" && echo nav_killed
pkill -9 -f "[l]aboratory_sim" && echo sim_killed
pkill -9 -f "[a]sync_slam_toolbox" && echo slam_killed
pkill -9 -f "[p]atrol.py" && echo patrol_killed
pkill -9 -f "[c]md_vel_to_joints" && echo cmdvel_killed
pkill -9 -f "[e]val_runner" && echo eval_killed
pkill -9 -f "[s]cenario_runner" && echo scen_killed
pkill -9 -f "[c]hange_costmap_patcher" && echo patcher_killed
pkill -9 -f "ros2 [b]ag" && echo bag_killed
sleep 2

echo "== 杀后盘点（应为 0） =="
echo "night_procs=$(pgrep -cf night_1111)"
echo "four_arm_procs=$(pgrep -cf four_arm)"
echo "stack_procs=$(pgrep -cf 'ign gazebo')/$(pgrep -cf 'navigation.launch')/$(pgrep -cf 'async_slam_toolbox')"
pgrep -af "ros2|python3" | grep -v pgrep | head -5 || echo "(无 ros2/python3 残留)"
echo KILL_DONE
