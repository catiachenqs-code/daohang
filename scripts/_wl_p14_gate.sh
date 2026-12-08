#!/usr/bin/env bash
# 派工单 #14 门禁：全量单测 + 参数审计 + 受保护包指纹（不跑 Gazebo）
set -uo pipefail
cd /mnt/d/导航 || exit 1
set +u
source /opt/ros/humble/setup.bash
source "$HOME/ranger_ws/install/setup.bash"
set -u

echo "===== [1/3] 全量单测（wsl_gate_check.sh）====="
bash scripts/wsl_gate_check.sh 2>&1 | tail -n 40
echo "gate_rc=$?"

echo
echo "===== [2/3] 参数一致性审计 ====="
python3 scripts/audit_param_consistency.py > /mnt/d/导航/AIMemory/p14_param_audit.md 2>&1
echo "audit_rc=$?"
tail -n 20 /mnt/d/导航/AIMemory/p14_param_audit.md

echo
echo "===== [3/3] 受保护包指纹 ====="
bash scripts/wsl_fingerprint_now.sh 2>&1 | tail -n 20
echo "fp_rc=$?"
