#!/usr/bin/env bash
# 派工单 #7：编译 + 门禁 + 仅跑 case_1 平放（独立会话，从 INIT 起步）
set -u
cd /mnt/d/导航 || exit 1
rm -f scripts/tmp_compare_lock.sh
bash scripts/wsl_build_new_pkgs.sh ranger_mini_v3_targetperception 2>&1 | tail -1
bash scripts/wsl_gate_check.sh 2>&1 | grep -E "passed|failed|skipped|问题|sha256|n_files"
pkill -9 -f "[g]zserver"; pkill -9 -f "[r]os2 "; sleep 2; rm -f /dev/shm/fastrtps_* 2>/dev/null
M=/mnt/d/导航/AIMemory/m2_runs
C=/mnt/d/导航/ranger_mini_v3_mission/config
TASK_SPECS="$C/target_flat_task.yaml|4.00|1.85|0.00|0.58|0.58" \
  bash scripts/wsl_m2_1_verify_run.sh $M/m2_1_fix7 > $M/m2_1_fix7_run.log 2>&1
echo "case1_rc=$?"
pkill -9 -f "[g]zserver"; pkill -9 -f "[r]os2 "
echo "=== 指标"
grep -E "truth_anchor_err_pos|truth_anchor_err_yaw|anchor_err_pos|perception_err_pos|stations_succeeded|stations_planned|true_reach|cm_speed|failure_name|\"attempts\"" $M/m2_1_fix7_run.log | tr -d " " | tr "\n" " "; echo
echo "=== Traceback（非零项）"
grep -c "Traceback" $M/m2_1_fix7/*.log $M/m2_1_fix7/*/*.log 2>/dev/null | grep -v ":0"
echo "=== 四笔账"
python3 scripts/m2_error_decompose.py $M/m2_1_fix7/case_1_target_flat_task $M/m2_1_fix7 2>&1 | tail -4 | cut -c1-170
grep -E "目标锁定" $M/m2_1_fix7/targetperception.log | cut -c60-160
