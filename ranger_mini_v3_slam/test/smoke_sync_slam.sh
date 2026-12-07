#!/usr/bin/env bash
# 冒烟：启动 slam_sync.launch.py，喂合成 /scan 与 TF，核对
#   1. 关键参数的生效值（minimum_travel_distance、max_laser_range 等）；
#   2. /map 有发布；
#   3. TF map->odom 存在。
# 不需要 Gazebo。合成场景是边长 6 m 的方形空房间，机器人静止，只验证"启动与接线"，
# 不验证建图质量，更不能说明漂移问题。
# 用法：ROS_DOMAIN_ID=54 ROS_LOCALHOST_ONLY=1 bash test/smoke_sync_slam.sh
set +u
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FEED="$HERE/../../scripts/wsl_slam_feed_scan.py"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-54}" ROS_LOCALHOST_ONLY=1
OUT=/tmp/slam_sync_smoke
rm -rf "$OUT"; mkdir -p "$OUT"

PIDS=()
cleanup() { for p in "${PIDS[@]:-}"; do kill "$p" 2>/dev/null; done; wait 2>/dev/null; }
trap cleanup EXIT

ros2 launch ranger_mini_v3_slam slam_sync.launch.py use_sim_time:=false rviz:=false \
  >"$OUT/launch.log" 2>&1 &
PIDS+=($!)
for i in $(seq 1 40); do
  ros2 node list 2>/dev/null | grep -q '^/slam_toolbox$' && break
  sleep 0.5
done
python3 "$FEED" >"$OUT/feed.log" 2>&1 &
PIDS+=($!)
sleep 6

echo "== 节点 =="; ros2 node list 2>/dev/null | grep -E "slam_toolbox" | head -3
echo "== 生效参数 =="
for k in minimum_travel_distance minimum_travel_heading max_laser_range ceres_trust_strategy \
         map_update_interval mode scan_topic; do
  printf '  %-28s %s\n' "$k" "$(ros2 param get /slam_toolbox $k 2>&1 | tail -1)"
done
echo "== /map =="
timeout 15 ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable \
  2>&1 | grep -E "^  (width|height|resolution)|frame_id" | head -5
echo "== TF map -> odom =="
timeout 8 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -E "Translation|Rotation|Exception|Invalid|frame" | head -3
echo "== 启动日志中的错误 =="
grep -aE "ERROR|Traceback|FATAL" "$OUT/launch.log" | head -5 || true
echo "(检查结束)"
