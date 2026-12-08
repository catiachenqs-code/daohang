#!/usr/bin/env bash
# 审查补丁（低速门控前移 / 跨目标串扰 / 取消洪泛 / final_pose 坐标系 / support 外廓）落地后
# 回归：仅单跑 1 轮干净的 case_1（平放网片），独立 Gazebo 会话。
set +u
D=/mnt/d/导航
OUT="$D/AIMemory/m2_runs/m2_1_p12c"
export TASK_SPECS="$D/ranger_mini_v3_mission/config/target_flat_task.yaml|4.00|1.85|0.00|0.58|0.58"
echo "start=$(date -Is) out=$OUT"
bash "$D/scripts/wsl_m2_1_verify_run.sh" "$OUT"
rc=$?
echo "end=$(date -Is) rc=$rc"
exit $rc
