#!/usr/bin/env bash
# 一键 mock 冒烟（执行安排 P5）：构建 → 四包单测 → mock 链路 → 真模块链路 → 汇总表。
#
# 用法（Windows 侧）：
#   MSYS_NO_PATHCONV=1 wsl -d Ubuntu-22.04 -- bash /mnt/d/导航/scripts/wsl_mock_chain_smoke.sh
# 常用开关：
#   SKIP_BUILD=1   跳过 colcon build（已构建过时省 2 分钟）
#   SKIP_SMOKE=1   只跑构建 + 单测
#   PYTEST=1       只跑单测（等价 SKIP_BUILD=1 SKIP_SMOKE=1 之外的组合）
#
# 不依赖 Gazebo / Nav2 / 仿真时钟：两个冒烟脚本都用假底盘或 mock 节点。
# 全程约 6–8 分钟。日志在 /tmp/mock_chain_smoke/。
#
# 退出码：0 = 全部步骤通过；1 = 有步骤失败（汇总表标 FAIL，逐项给出日志路径）。
set +u

D=/mnt/d/导航
WS="${WS:-$HOME/ranger_ws}"
OUT=${OUT:-/tmp/mock_chain_smoke}
BUILD_LOG=$OUT/build.log
mkdir -p "$OUT"

PKGS="ranger_mini_v3_interfaces ranger_mini_v3_targetperception ranger_mini_v3_stationplan ranger_mini_v3_docking ranger_mini_v3_mission ranger_mini_v3_sim_ext"
TEST_PKGS="ranger_mini_v3_interfaces ranger_mini_v3_targetperception ranger_mini_v3_stationplan ranger_mini_v3_docking ranger_mini_v3_mission ranger_mini_v3_sim_ext"

NAMES=()
STATUS=()
DETAIL=()
FAILED=0

record() {  # record 名称 状态 说明
  NAMES+=("$1"); STATUS+=("$2"); DETAIL+=("$3")
  [ "$2" = "FAIL" ] && FAILED=1
}

hr() { printf '%s\n' "------------------------------------------------------------"; }

# ─────────────────────────────────────────────────────────── 1. 构建
if [ "${SKIP_BUILD:-0}" = "1" ]; then
  record "colcon build" "SKIP" "SKIP_BUILD=1"
else
  echo "[1/4] 构建新包 …"
  WS="$WS" bash "$D/scripts/wsl_build_new_pkgs.sh" >"$BUILD_LOG" 2>&1
  rc=$?
  built=$(grep -c "Finished <<<" "$BUILD_LOG" 2>/dev/null || true)
  built=${built:-0}
  if [ "$rc" = "0" ] && [ "$built" -ge 6 ]; then
    record "colcon build" "OK" "$built 个包，日志 $BUILD_LOG"
  else
    record "colcon build" "FAIL" "rc=$rc，Finished=$built，见 $BUILD_LOG"
    grep -E "error:|Failed" "$BUILD_LOG" | head -5
  fi
fi

# 构建后必须重新 source，否则 ros2 run 找不到新装的可执行文件
source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export ROS_LOCALHOST_ONLY=1

# ─────────────────────────────────────────────────────────── 2. 单测
if [ "${SKIP_TESTS:-0}" = "1" ]; then
  record "pytest 四包" "SKIP" "SKIP_TESTS=1"
else
  echo "[2/4] 四包单测 …"
  for pkg in $TEST_PKGS; do
    dir="$D/$pkg/test"
    log="$OUT/pytest_${pkg}.log"
    if [ ! -d "$dir" ]; then
      record "pytest $pkg" "SKIP" "无 test 目录"
      continue
    fi
    ( cd "$D/$pkg" && python3 -m pytest test -q ) >"$log" 2>&1
    rc=$?
    line=$(grep -oE "[0-9]+ (passed|failed|error)" "$log" | tr '\n' ' ')
    if [ "$rc" = "0" ]; then
      record "pytest $pkg" "OK" "${line:-无输出}"
    else
      record "pytest $pkg" "FAIL" "${line:-无输出}，见 $log"
      tail -15 "$log"
    fi
  done
fi

# ─────────────────────────────────────────────────────────── 3/4. 冒烟
# 冒烟脚本自身不返回可靠退出码，判据看报告 JSON：有计划站且成功站数 > 0。
smoke_report() {  # smoke_report 目录
  python3 - "$1" <<'PY'
import glob, json, sys
paths = sorted(glob.glob(sys.argv[1] + '/*.json'))
if not paths:
    print('NO_REPORT')
    raise SystemExit(0)
report = json.load(open(paths[-1], encoding='utf-8'))
planned = int(report.get('stations_planned', 0) or 0)
succeeded = int(report.get('stations_succeeded', 0) or 0)
entries = report.get('results', []) or []
truth = sum(1 for e in entries if e.get('truth_anchor_err_pos') is not None)
print('reports=%d planned=%d succeeded=%d truth=%d/%d completed=%s abort=%s'
      % (len(paths), planned, succeeded, truth, len(entries),
         report.get('completed'), report.get('abort_reason') or '-'))
PY
}

run_smoke() {  # run_smoke 名称 脚本 输出目录 环境变量...
  local name="$1"; shift
  local script="$1"; shift
  local dir="$1"; shift
  local log="$OUT/smoke_${name}.log"
  echo "    跑 $name …"
  ( env OUT="$dir" "$@" bash "$script" ) >"$log" 2>&1
  local line
  line=$(smoke_report "$dir/reports")
  if printf '%s' "$line" | grep -q "succeeded=0"; then
    record "冒烟 $name" "FAIL" "$line，见 $log"
    tail -15 "$log"
  elif printf '%s' "$line" | grep -q "NO_REPORT"; then
    record "冒烟 $name" "FAIL" "没有生成报告，见 $log"
    tail -15 "$log"
  else
    record "冒烟 $name" "OK" "$line"
  fi
}

if [ "${SKIP_SMOKE:-0}" != "1" ]; then
  export WS_SETUP="$WS/install/setup.bash"
fi

if [ "${SKIP_SMOKE:-0}" = "1" ]; then
  record "冒烟 mock 链路" "SKIP" "SKIP_SMOKE=1"
  record "冒烟 真模块链路" "SKIP" "SKIP_SMOKE=1"
else
  echo "[3/4] mock 链路冒烟（假规划/假对接）…"
  run_smoke mock "$D/ranger_mini_v3_mission/test/smoke_ros.sh" \
    "$OUT/smoke_mock" ROS_DOMAIN_ID=43

  echo "[4/4] 真模块链路冒烟（真 stationplan + 真 docking + 假底盘）…"
  run_smoke real "$D/ranger_mini_v3_mission/test/smoke_real_chain.sh" \
    "$OUT/smoke_real" ROS_DOMAIN_ID=44
fi

# ─────────────────────────────────────────────────────────── 汇总
hr
printf '%-24s %-6s %s\n' "步骤" "状态" "说明"
hr
for i in "${!NAMES[@]}"; do
  printf '%-24s %-6s %s\n' "${NAMES[$i]}" "${STATUS[$i]}" "${DETAIL[$i]}"
done
hr

if [ "${SKIP_SMOKE:-0}" != "1" ] && [ -d "$OUT/smoke_real/reports" ]; then
  echo "真模块链路的报告汇总（scripts/summarize_mission_reports.py）："
  python3 "$D/scripts/summarize_mission_reports.py" "$OUT/smoke_real/reports" || true
  hr
fi

echo "日志目录：$OUT"
if [ "$FAILED" = "1" ]; then
  echo "结果：有步骤失败（见上表）"
  exit 1
fi
echo "结果：全部通过"
exit 0
