#!/usr/bin/env bash
# 派工单 #12（收口项 reach_margin_m 落地后）：仅单跑 1 轮干净的 case_1（平放网片），
# 独立 Gazebo 会话。输出目录 m2_1_p12b，保留 m2_1_p12 作为"补站候选为空"的证据。
set +u
D=/mnt/d/导航
OUT="$D/AIMemory/m2_runs/m2_1_p12b"
export TASK_SPECS="$D/ranger_mini_v3_mission/config/target_flat_task.yaml|4.00|1.85|0.00|0.58|0.58"
echo "start=$(date -Is) out=$OUT"
bash "$D/scripts/wsl_m2_1_verify_run.sh" "$OUT"
rc=$?
echo "end=$(date -Is) rc=$rc"
exit $rc
