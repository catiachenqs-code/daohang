#!/usr/bin/env bash
# M2-1 单用例诊断跑：先起 Gazebo/Nav2 链路，等 /depth/points 稳定后再起点云采样器，
# 最后跑 wsl_m2_gazebo_verify.sh（仅 flat 用例）。
# 注意：采样器必须在 wsl_m2_gazebo_verify.sh 的 `rm -rf /dev/shm/fastrtps*` 之后再启动，
# 否则其 DDS transport 会被清理掉、收不到任何帧（实测首轮 0 帧的根因）。
# 用法: bash wsl_m2_capture_run.sh [out_dir] [capture_dir] [start_delay_s]
set +u
D=/mnt/d/导航
OUT_DIR="${1:-/tmp/m2_p1}"
# 采样帧直接落 D 盘：WSL 重启会清空 /tmp，前一轮 53 帧证据已因此丢失。
CAP_DIR="${2:-/mnt/d/导航/AIMemory/m2_runs/m2_1_diag_p1/cloud}"
START_DELAY="${3:-75}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-62}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source "$HOME/ranger_ws/install/setup.bash"

pkill -9 -f "[w]sl_cloud_capture.py" 2>/dev/null || true
rm -rf "$CAP_DIR"; mkdir -p "$CAP_DIR"

OUT="$OUT_DIR" \
TASK_SPECS="$D/ranger_mini_v3_mission/config/target_flat_task.yaml|4.00|1.85|0.00|0.58|0.58" \
  bash "$D/scripts/wsl_m2_gazebo_verify.sh" &
VER=$!

sleep "$START_DELAY"
setsid python3 "$D/scripts/wsl_cloud_capture.py" --out "$CAP_DIR" --period 0.5 \
  > "$CAP_DIR.log" 2>&1 &
CAP=$!

wait "$VER"; rc=$?

kill -INT -- -"$CAP" 2>/dev/null || kill -INT "$CAP" 2>/dev/null || true
sleep 2
kill -9 -- -"$CAP" 2>/dev/null || true
echo "capture_run_rc=$rc frames=$(ls "$CAP_DIR" | grep -c npz)"
exit $rc
