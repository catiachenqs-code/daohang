#!/bin/bash
# 导出 slam_toolbox 节点实际声明的全部参数，用来核对 yaml 里的键是否真实存在。
# slam_toolbox 对 yaml 里未声明的键静默忽略，拼错参数名不会报错，所以必须核对。
# 用法：bash wsl_slam_param_probe.sh <可执行名> <输出文件>
#   例：bash wsl_slam_param_probe.sh sync_slam_toolbox_node /tmp/sync_params.yaml
EXE="${1:-sync_slam_toolbox_node}"
OUT="${2:-/tmp/slam_params.yaml}"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-51}" ROS_LOCALHOST_ONLY=1
ros2 run slam_toolbox "$EXE" >/tmp/slam_probe_node.log 2>&1 &
PID=$!
for i in $(seq 1 30); do
  ros2 node list 2>/dev/null | grep -q '^/slam_toolbox$' && break
  sleep 0.5
done
sleep 1
ros2 param dump /slam_toolbox > "$OUT" 2>/tmp/slam_probe_dump.err
kill "$PID" 2>/dev/null; wait "$PID" 2>/dev/null
echo "[$EXE] 参数行数: $(wc -l < "$OUT")  -> $OUT"
