#!/usr/bin/env bash
# ROS 冒烟：起 three_stage_mock 的四个节点（可直接 python3 -m，无需 colcon build），
# 调 /mission/start，检查 /mission/report 与 JSON 报告。结束杀进程。
# 用法：ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 bash test/smoke_ros.sh
set +u
source /opt/ros/humble/setup.bash
source "${WS_SETUP:-$HOME/ranger_ws/install/setup.bash}"

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PKG_DIR"
export PYTHONPATH="$PKG_DIR:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-43}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

OUT="${OUT:-/tmp/mission_smoke}"
CONFIG="${CONFIG:-$PKG_DIR/config/destination_example.yaml}"
rm -rf "$OUT"
mkdir -p "$OUT"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT

python3 -m ranger_mini_v3_mission.mock_taskmap --ros-args \
  -p config_file:="$CONFIG" >"$OUT/taskmap.log" 2>&1 &
PIDS+=($!)
python3 -m ranger_mini_v3_mission.mock_planner >"$OUT/planner.log" 2>&1 &
PIDS+=($!)
python3 -m ranger_mini_v3_mission.mock_docker --ros-args \
  -p mode:=instant >"$OUT/docker.log" 2>&1 &
PIDS+=($!)
MANAGER_ARGS=(-p 'fallback_robot_pose:=[2.3, 2.4, 0.0]'
              -p report_dir:="$OUT/reports" -p max_retries:=1)
TRUTH="${TRUTH:-0}"
if [ "$TRUTH" = "1" ]; then
  MANAGER_ARGS+=(-p truth_topic:=/odom_truth)
  ros2 topic pub -r 20 /odom_truth nav_msgs/msg/Odometry \
    "{header: {frame_id: odom}, pose: {pose: {position: {x: 3.1, y: 2.95, z: 0.0}, orientation: {z: 0.2955, w: 0.9553}}}}" \
    >"$OUT/truth.log" 2>&1 &
  PIDS+=($!)
fi
python3 -m ranger_mini_v3_mission.mission_manager --ros-args \
  "${MANAGER_ARGS[@]}" >"$OUT/manager.log" 2>&1 &
PIDS+=($!)

sleep 5
timeout 20 ros2 topic echo /mission/report --once \
  --qos-durability transient_local >"$OUT/report.txt" 2>&1 &
ECHO_PID=$!
sleep 2
timeout 20 ros2 service call /mission/start std_srvs/srv/Trigger "{}" \
  >"$OUT/start.txt" 2>&1 || true
sleep 8
wait "$ECHO_PID" 2>/dev/null || true

echo "=== START ==="
cat "$OUT/start.txt"
echo "=== REPORT ==="
cat "$OUT/report.txt"
echo "=== JSON FILES ==="
ls -1 "$OUT/reports" 2>/dev/null || true
cat "$OUT/reports/"*.json 2>/dev/null || true
if [ "$TRUTH" = "1" ]; then
  echo "=== TRUTH CHECK ==="
  python3 - "$OUT/reports" <<'PY'
import glob
import json
import sys

path = sorted(glob.glob(sys.argv[1] + '/*.json'))[-1]
report = json.load(open(path, encoding='utf-8'))
values = [entry['truth_anchor_err_pos'] for entry in report['results']]
print('truth_anchor_err_pos:', values)
assert values and all(value is not None for value in values), '真值误差缺失'
print('truth check OK')
PY
fi
echo "=== MANAGER LOG ==="
tail -20 "$OUT/manager.log"
echo "=== PLANNER LOG ==="
tail -5 "$OUT/planner.log"
echo "=== DOCKER LOG ==="
tail -5 "$OUT/docker.log"
