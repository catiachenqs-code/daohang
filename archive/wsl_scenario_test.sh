#!/bin/bash
# 场景包校准：dry_run -> 真跑 pile_light -> 事件日志 + Gazebo 实体查询验证
cd ~/ranger_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

echo "=== 0) 仿真时钟在走吗 ==="
timeout 10 ros2 topic echo /clock --once 2>/dev/null | head -3 || { echo "时钟没有！仿真未运行"; exit 1; }

echo ""
echo "=== 1) dry_run 校验剧本 ==="
timeout 30 ros2 run ranger_mini_v3_navigation scenario_runner --ros-args \
  -p scenario_file:=/home/<user>/ranger_ws/src/ranger_mini_v3_navigation/scenarios/pile_light.yaml \
  -p dry_run:=true 2>&1 | tail -8

echo ""
echo "=== 2) 真跑 pile_light（spawn t=20, move t=60, hold 60s sim） ==="
timeout 420 ros2 launch ranger_mini_v3_navigation scenario.launch.py \
  scenario_file:=/home/<user>/ranger_ws/src/ranger_mini_v3_navigation/scenarios/pile_light.yaml 2>&1 | grep -E "EVENT|剧本|ERROR|error" | tail -12

echo ""
echo "=== 3) 事件日志 ==="
LATEST=$(ls -t ~/ranger_nav_change_logs/*.jsonl 2>/dev/null | head -1)
echo "文件: $LATEST"
cat "$LATEST" 2>/dev/null
echo "--- summary ---"
cat "${LATEST%.jsonl}.summary.yaml" 2>/dev/null

echo ""
echo "=== 4) Gazebo 场景实体（找 pile_extra_1） ==="
ign service -s /world/laboratory/scene/info --reqtype gz.msgs.Empty --reptype gz.msgs.Scene \
  --timeout 5000 --req "" 2>&1 | grep -E "^\s*name:" | head -20
echo "=== SCENARIO_TEST_DONE ==="
