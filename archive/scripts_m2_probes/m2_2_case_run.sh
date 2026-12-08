#!/usr/bin/env bash
# 总调度放行执行单｜M2-2 矮台车多站闭环（32 节点），独立 Gazebo 会话。
# 世界：laboratory_rebar_table.sdf；任务：target_rebar_table_task.yaml（不声明 support_prior）。
set +u
D=/mnt/d/导航
OUT="$D/AIMemory/m2_runs/m2_2_p1"
export WORLD_FILE="$HOME/ranger_ws/install/ranger_mini_v3_sim_ext/share/ranger_mini_v3_sim_ext/worlds/laboratory_rebar_table.sdf"
export TASK_SPECS="$D/ranger_mini_v3_mission/config/target_rebar_table_task.yaml|3.60|1.85|0.00|1.60|0.80"
export LATERAL_ENABLED=false
echo "start=$(date -Is) out=$OUT world=$(basename "$WORLD_FILE") lateral=$LATERAL_ENABLED"
bash "$D/scripts/wsl_m2_1_verify_run.sh" "$OUT"
rc=$?
echo "end=$(date -Is) rc=$rc"
exit $rc
