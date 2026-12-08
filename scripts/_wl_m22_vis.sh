#!/usr/bin/env bash
# #14 第 1 项：M2-2 零观测离线可见性核查（只读，不跑 Gazebo）
# 用法：bash scripts/_wl_m22_vis.sh [base_z]
set -uo pipefail
cd /mnt/d/导航 || exit 1
BZ="${1:-0.31}"
python3 scripts/m2_2_offline_visibility_check.py --base-z "$BZ" \
  --out "/mnt/d/导航/AIMemory/m2_2_offline_visibility_bz${BZ}.json" \
  > "/mnt/d/导航/AIMemory/m2_2_offline_visibility_bz${BZ}.log" 2>&1
echo "rc=$? base_z=$BZ"
tail -n 250 "/mnt/d/导航/AIMemory/m2_2_offline_visibility_bz${BZ}.log"
