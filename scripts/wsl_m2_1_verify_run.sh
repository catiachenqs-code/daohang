#!/usr/bin/env bash
# M2-1 双用例复验（case_1 平放 + case_2 竖放），产物落 D 盘，避免 WSL 重启清 /tmp。
set +u
D=/mnt/d/导航
OUT_DIR="${1:-/mnt/d/导航/AIMemory/m2_runs/m2_1_fix}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-62}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
OUT="$OUT_DIR" bash "$D/scripts/wsl_m2_gazebo_verify.sh"
rc=$?
echo "m2_1_verify_rc=$rc out=$OUT_DIR"
exit $rc
