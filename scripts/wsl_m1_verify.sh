#!/usr/bin/env bash
# M1 代码端全量验证脚本（在隔离工作区 WS=/tmp/m1_ws 内构建并测试，不干扰 ~/ranger_ws 中正在运行的四臂仿真）。
set +u

D=/mnt/d/导航
export WS="${WS:-/tmp/m1_ws}"
export WS_SETUP="$WS/install/setup.bash"
export MAKEFLAGS="${MAKEFLAGS:--j2}"
export COLCON_WORKERS="${COLCON_WORKERS:-1}"
export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

OUT="${OUT:-/tmp/m1_verify}"
rm -rf "$OUT"
mkdir -p "$OUT"

echo "=== [1/4] 校验评测包指纹（必须保持 ddbf574aaccc / 16 文件）==="
bash "$D/scripts/wsl_fingerprint_now.sh" | tee "$OUT/fingerprint_before.txt"
grep -qE "sha256_12 +ddbf574aaccc" "$OUT/fingerprint_before.txt" || { echo "指纹异常！"; exit 1; }
grep -qE "n_files +16" "$OUT/fingerprint_before.txt" || { echo "文件数异常！"; exit 1; }

echo "=== [2/4] 隔离工作区构建 ($WS) ==="
rm -rf "$WS"
mkdir -p "$WS/src"
nice -n 15 bash "$D/scripts/wsl_build_new_pkgs.sh" \
  ranger_mini_v3_interfaces \
  ranger_mini_v3_targetperception \
  ranger_mini_v3_stationplan \
  ranger_mini_v3_docking \
  ranger_mini_v3_mission \
  ranger_mini_v3_sim_ext | tee "$OUT/build.log"
grep -q "build_rc=0" "$OUT/build.log" || { echo "构建失败"; cat /tmp/build_new.log; exit 1; }

source /opt/ros/humble/setup.bash
source "$WS_SETUP"

echo "=== [3/4] 五包全量 pytest（含 ROS 接口与适配层，要求 0 skipped / 0 failed）==="
PYTEST_PKGS="ranger_mini_v3_targetperception ranger_mini_v3_stationplan ranger_mini_v3_docking ranger_mini_v3_mission ranger_mini_v3_sim_ext"
FAIL=0
for pkg in $PYTEST_PKGS; do
  echo "--- pytest $pkg ---"
  (cd "$D/$pkg" && python3 -m pytest test -q) | tee "$OUT/pytest_${pkg}.log"
  rc=${PIPESTATUS[0]}
  if [ "$rc" != "0" ] || grep -q "skipped" "$OUT/pytest_${pkg}.log"; then
    echo "[FAIL] $pkg pytest rc=$rc 或出现 skipped"
    FAIL=1
  fi
done
[ "$FAIL" = "0" ] || exit 1

echo "=== [4/4] 四条无 Gazebo ROS 冒烟链路（独立 Domain ID 53..56）==="
# 4.1 mock
ROS_DOMAIN_ID=53 OUT="$OUT/smoke_mock" bash "$D/ranger_mini_v3_mission/test/smoke_ros.sh" >"$OUT/smoke_mock.log" 2>&1
python3 - "$OUT/smoke_mock/reports" <<'PY' || exit 1
import glob, json, sys
p = sorted(glob.glob(sys.argv[1] + '/*.json'))[-1]
r = json.load(open(p, encoding='utf-8'))
print('smoke_mock:', r['completed'], r['stations_planned'], r['stations_succeeded'])
assert r['completed'] and r['stations_succeeded'] >= 1
PY

# 4.2 real_chain (P1 无相对源回归)
ROS_DOMAIN_ID=54 OUT="$OUT/smoke_real" bash "$D/ranger_mini_v3_mission/test/smoke_real_chain.sh" >"$OUT/smoke_real.log" 2>&1
python3 - "$OUT/smoke_real/reports" <<'PY' || exit 1
import glob, json, sys
p = sorted(glob.glob(sys.argv[1] + '/*.json'))[-1]
r = json.load(open(p, encoding='utf-8'))
print('smoke_real:', r['completed'], r['stations_planned'], r['stations_succeeded'])
assert r['completed'] and r['stations_succeeded'] >= 1
PY

# 4.3 L2->L3->L4->L5 完整闭环 + 盲区锁定 + 假机械臂补站
ROS_DOMAIN_ID=55 OUT="$OUT/smoke_l2_l5" bash "$D/ranger_mini_v3_mission/test/smoke_l2_l5_chain.sh" >"$OUT/smoke_l2_l5.log" 2>&1
python3 - "$OUT/smoke_l2_l5/reports" <<'PY' || exit 1
import glob, json, sys
paths = sorted(glob.glob(sys.argv[1] + '/*.json'))
assert paths, 'smoke_l2_l5 未生成 JSON 报告'
r = json.load(open(paths[-1], encoding='utf-8'))
print('smoke_l2_l5:', r['completed'], 'planned=', r['stations_planned'],
      'succeeded=', r['stations_succeeded'], 'replans=', r.get('replan_count'),
      'unreachable=', r.get('unreachable_node_ids'))
assert r['completed'] is True, f"L2-L5 未完成: {r}"
assert r.get('replan_count', 0) == 1, f"应触发 1 次补站: {r}"
assert r['stations_succeeded'] >= 2
assert r.get('unreachable_node_ids', [1]) == []
PY

# 4.4 T5 collision_monitor 安全激活与 3D 点云停车拦截
ROS_DOMAIN_ID=56 OUT="$OUT/smoke_cm" bash "$D/ranger_mini_v3_sim_ext/test/smoke_collision_monitor.sh" | tee "$OUT/smoke_cm.log"
[ "${PIPESTATUS[0]}" = "0" ] || { echo "collision_monitor 冒烟失败"; exit 1; }
grep -q "free_vx=" "$OUT/smoke_cm.log" || { echo "collision_monitor 冒烟失败"; exit 1; }

echo "=== 复核评测包指纹 ==="
bash "$D/scripts/wsl_fingerprint_now.sh" | tee "$OUT/fingerprint_after.txt"
grep -q "ddbf574aaccc" "$OUT/fingerprint_after.txt" || { echo "指纹变化！"; exit 1; }

echo "ALL_M1_VERIFICATIONS_PASSED"
