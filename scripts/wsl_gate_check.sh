#!/usr/bin/env bash
# 五包单测 + 参数审计 + 受保护包指纹（门禁一键复跑）
set +u
source /opt/ros/humble/setup.bash
source "$HOME/ranger_ws/install/setup.bash"
total=0
for p in ranger_mini_v3_targetperception ranger_mini_v3_stationplan ranger_mini_v3_docking ranger_mini_v3_mission ranger_mini_v3_sim_ext; do
  cd "$HOME/ranger_ws/src/$p" || exit 1
  out=$(python3 -m pytest test -q -p no:cacheprovider 2>&1 | tail -1)
  echo "$p : $out"
done
cd /mnt/d/导航 || exit 1
echo "--- audit"
python3 scripts/audit_param_consistency.py 2>&1 | tail -2
echo "--- fingerprint"
bash scripts/wsl_fingerprint_now.sh 2>&1 | head -3
