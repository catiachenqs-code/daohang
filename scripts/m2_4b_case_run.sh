#!/usr/bin/env bash
# 总调度放行执行单｜M2-4b 全向横移精对准对照（与 M2-4a 同任务/同先验，仅 lateral_enabled:=true）。
set +u
D=/mnt/d/导航
OUT="$D/AIMemory/m2_runs/m2_4b_p1"
export TASK_SPECS="$D/ranger_mini_v3_mission/config/target_flat_task_m2_4.yaml|4.00|1.85|0.00|0.58|0.58"
export LATERAL_ENABLED=true
echo "start=$(date -Is) out=$OUT lateral=$LATERAL_ENABLED"
bash "$D/scripts/wsl_m2_1_verify_run.sh" "$OUT"
rc=$?
echo "end=$(date -Is) rc=$rc"
exit $rc
