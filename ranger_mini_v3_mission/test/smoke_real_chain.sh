#!/usr/bin/env bash
# 真模块链路冒烟（无 Gazebo/Nav2）：
#   fake_base（假底盘 + 带噪声 TF + 真值 /odom + navigate_to_pose）
#   + mock_taskmap + stationplan_node（真 S2）+ docking_node（真 S3）+ mission_manager
# 检查 /mission/report 与 JSON 报告，打印站数、成功数、真值误差。
# 前提：四个新包已用 scripts/wsl_build_new_pkgs.sh 构建并安装。
# 用法：ROS_DOMAIN_ID=44 ROS_LOCALHOST_ONLY=1 bash test/smoke_real_chain.sh
# 可调环境变量：CONFIG（任务地图 YAML）、EST_SIGMA（TF 估计噪声，默认 0.08）、
#   START（初始位姿，默认 "2.3, 2.4, 0.0"）、NAV_FAIL（true=staging 一律失败）。
set +u
source /opt/ros/humble/setup.bash
source "${WS_SETUP:-$HOME/ranger_ws/install/setup.bash}"

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-44}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

OUT="${OUT:-/tmp/real_chain_smoke}"
CONFIG="${CONFIG:-$PKG_DIR/config/destination_example.yaml}"
EST_SIGMA="${EST_SIGMA:-0.08}"
START="${START:-2.3, 2.4, 0.0}"
NAV_FAIL="${NAV_FAIL:-false}"
SP_PARAMS="$(ros2 pkg prefix ranger_mini_v3_stationplan)/share/ranger_mini_v3_stationplan/config/stationplan.yaml"
DK_PARAMS="$(ros2 pkg prefix ranger_mini_v3_docking)/share/ranger_mini_v3_docking/config/docking.yaml"
rm -rf "$OUT"
mkdir -p "$OUT"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT

ros2 run ranger_mini_v3_mission fake_base --ros-args \
  -p "initial_pose:=[$START]" -p est_sigma_xy:="$EST_SIGMA" -p est_sigma_yaw:=0.02 \
  -p nav_fail:="$NAV_FAIL" >"$OUT/fake_base.log" 2>&1 &
PIDS+=($!)
ros2 run ranger_mini_v3_mission mock_taskmap --ros-args \
  -p config_file:="$CONFIG" >"$OUT/taskmap.log" 2>&1 &
PIDS+=($!)
ros2 run ranger_mini_v3_stationplan stationplan_node --ros-args \
  --params-file "$SP_PARAMS" >"$OUT/stationplan.log" 2>&1 &
PIDS+=($!)
# 无 /clock：use_sim_time 必须覆盖为 false（后出现的 -p 优先）
ros2 run ranger_mini_v3_docking docking_node --ros-args \
  --params-file "$DK_PARAMS" -p use_sim_time:=false >"$OUT/docking.log" 2>&1 &
PIDS+=($!)
# 派工单 #18 第 2 项：mission_manager 默认 cmd_vel_topic=/cmd_vel_raw（方案 B）。
# 本冒烟链路没有 collision_monitor，零速联锁直发 /cmd_vel 才能到 fake_base。
ros2 run ranger_mini_v3_mission mission_manager --ros-args \
  -p report_dir:="$OUT/reports" -p max_retries:=1 -p truth_topic:=/odom \
  -p cmd_vel_topic:=/cmd_vel \
  >"$OUT/manager.log" 2>&1 &
PIDS+=($!)

sleep 6
timeout "${REPORT_TIMEOUT:-150}" ros2 topic echo /mission/report --once \
  --qos-durability transient_local >"$OUT/report.txt" 2>&1 &
ECHO_PID=$!
sleep 2
timeout 20 ros2 service call /mission/start std_srvs/srv/Trigger "{}" \
  >"$OUT/start.txt" 2>&1 || true
wait "$ECHO_PID" 2>/dev/null || true

echo "== start =="; grep -E "success|message" "$OUT/start.txt" | head -3
echo "== report（节选）=="
grep -E "completed|stations_planned|stations_succeeded|plan_coverage|total_duration_s|failure_reason|success:" \
  "$OUT/report.txt" | head -14
echo "== JSON 报告 =="
ls "$OUT/reports" 2>/dev/null
for f in "$OUT"/reports/*.json; do [ -f "$f" ] && python3 -m json.tool "$f" | head -50; done
echo "== 日志里的错误/告警 =="
grep -hE "ERROR|Traceback|Exception" "$OUT"/*.log | head -10 || true
