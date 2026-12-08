#!/usr/bin/env bash
# 总调度放行执行单｜M2-4a 扰动先验闭环（case_1 平放 + 0.30 m/+15° 先验，默认差速 lateral_enabled=false）。
set +u
D=/mnt/d/导航
OUT="$D/AIMemory/m2_runs/m2_4a_p1"
export TASK_SPECS="$D/ranger_mini_v3_mission/config/target_flat_task_m2_4.yaml|4.00|1.85|0.00|0.58|0.58"
export LATERAL_ENABLED=false
echo "start=$(date -Is) out=$OUT lateral=$LATERAL_ENABLED"
bash "$D/scripts/wsl_m2_1_verify_run.sh" "$OUT"
rc=$?
echo "end=$(date -Is) rc=$rc"
exit $rc
