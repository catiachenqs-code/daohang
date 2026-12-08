#!/usr/bin/env bash
# L2->L3->L4->L5 完整码端链路冒烟（无 Gazebo）：
#   fake_base (map->odom + odom->base_link)
#   + 合成点云发布器 (/depth/points, 当车距目标 < 1.2 m 时进入盲区停发以测锁定推算)
#   + targetperception_node (/docking/relative_pose + TF odom->target)
#   + mock_taskmap (target_flat_task.yaml + /target_prior)
#   + stationplan_node (target 系规划)
#   + docking_node (docking_l2.yaml + /arm/stowed 联锁)
#   + fake_arm_node (fail_once_node_ids=[2] 触发 1 次补站)
#   + mission_manager
set +u
source /opt/ros/humble/setup.bash
WS_SETUP="${WS_SETUP:-$HOME/ranger_ws/install/setup.bash}"
[ -f "$WS_SETUP" ] && source "$WS_SETUP"

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-55}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

OUT="${OUT:-/tmp/l2_l5_chain_smoke}"
CONFIG="${CONFIG:-$PKG_DIR/config/target_flat_task.yaml}"
TP_PARAMS="$(ros2 pkg prefix ranger_mini_v3_targetperception)/share/ranger_mini_v3_targetperception/config/targetperception.yaml"
SP_PARAMS="$(ros2 pkg prefix ranger_mini_v3_stationplan)/share/ranger_mini_v3_stationplan/config/stationplan.yaml"
DK_PARAMS="$(ros2 pkg prefix ranger_mini_v3_docking)/share/ranger_mini_v3_docking/config/docking_l2.yaml"

rm -rf "$OUT"
mkdir -p "$OUT"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT

# 1) 启动假底盘（map->odom + odom->base_link），初始在 (2.3, 1.9, 0.0)，真目标在 odom (4.0, 1.85, 0.05)
ros2 run ranger_mini_v3_mission fake_base --ros-args \
  -p "initial_pose:=[2.3, 1.9, 0.0]" -p odom_frame:=odom \
  -p est_sigma_xy:=0.06 -p est_sigma_yaw:=0.01 \
  >"$OUT/fake_base.log" 2>&1 &
PIDS+=($!)

# 2) 内联合成点云发布器：在 odom 系发布 rebar_flat 点云（车距 < 1.10 m 停发，验证盲区锁定）
python3 - <<'PY' >"$OUT/synth_cloud.log" 2>&1 &
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Odometry
from ranger_mini_v3_targetperception.cloud_ops import pack_xyz_to_pointcloud2_fields
from ranger_mini_v3_targetperception.synthetic import make_flat_mesh_points

class SynthCloudPub(Node):
    def __init__(self):
        super().__init__('synth_cloud_pub')
        self._pub = self.create_publisher(PointCloud2, '/depth/points', 10)
        self._robot_xy = (2.3, 1.9)
        self._target = (4.0, 1.85, 0.05)
        self._pts = make_flat_mesh_points(self._target, noise_sigma=0.004, seed=3)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_timer(0.1, self._tick)

    def _on_odom(self, msg):
        self._robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _tick(self):
        dist = math.hypot(self._robot_xy[0] - self._target[0], self._robot_xy[1] - self._target[1])
        if dist < 1.10:
            return  # 模拟近处传感器盲区，停发点云
        blob, count, step = pack_xyz_to_pointcloud2_fields(self._pts)
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.height = 1
        msg.width = count
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = step
        msg.row_step = step * count
        msg.data = blob
        msg.is_dense = True
        self._pub.publish(msg)

rclpy.init()
node = SynthCloudPub()
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
PY
PIDS+=($!)

# 3) L2 目标感知
ros2 run ranger_mini_v3_targetperception targetperception_node --ros-args \
  --params-file "$TP_PARAMS" -p use_sim_time:=false -p cloud_stride:=1 \
  >"$OUT/targetperception.log" 2>&1 &
PIDS+=($!)

# 4) TaskMap + TargetPrior
ros2 run ranger_mini_v3_mission mock_taskmap --ros-args \
  -p config_file:="$CONFIG" >"$OUT/taskmap.log" 2>&1 &
PIDS+=($!)

# 5) L3 站位规划
ros2 run ranger_mini_v3_stationplan stationplan_node --ros-args \
  --params-file "$SP_PARAMS" >"$OUT/stationplan.log" 2>&1 &
PIDS+=($!)

# 6) L4 精确对接（使用 docking_l2.yaml；无 collision_monitor 时直连 /cmd_vel）
ros2 run ranger_mini_v3_docking docking_node --ros-args \
  --params-file "$DK_PARAMS" -p use_sim_time:=false -p cmd_vel_topic:=/cmd_vel \
  >"$OUT/docking.log" 2>&1 &
PIDS+=($!)

# 7) L5 假机械臂（节点 2 首次回报够不着，触发 1 次补站后成功）
ros2 run ranger_mini_v3_mission fake_arm_node --ros-args \
  -p work_duration_s:=0.3 -p "fail_once_node_ids:=[2]" >"$OUT/fake_arm.log" 2>&1 &
PIDS+=($!)

# 8) MissionManager
# 派工单 #18 第 2 项：mission_manager 默认 cmd_vel_topic=/cmd_vel_raw（方案 B）。
# 本冒烟链路**没有 collision_monitor**，零速联锁必须直发 /cmd_vel 才能到 fake_base。
ros2 run ranger_mini_v3_mission mission_manager --ros-args \
  -p report_dir:="$OUT/reports" -p max_retries:=1 -p max_replans:=2 \
  -p work_action:=/work_at_station -p truth_topic:=/odom \
  -p cmd_vel_topic:=/cmd_vel \
  >"$OUT/manager.log" 2>&1 &
PIDS+=($!)

# 等待 L2 锁定 odom->target 后再启动任务
sleep 6
timeout -k 2 "${REPORT_TIMEOUT:-120}" ros2 topic echo /mission/report --once \
  --qos-durability transient_local >"$OUT/report.txt" 2>&1 &
ECHO_PID=$!
sleep 2
timeout -k 2 20 ros2 service call /mission/start std_srvs/srv/Trigger "{}" \
  >"$OUT/start.txt" 2>&1 || true
wait "$ECHO_PID" 2>/dev/null || true

echo "== JSON 报告 =="
for f in "$OUT"/reports/*.json; do [ -f "$f" ] && python3 -m json.tool "$f"; done
echo "== 日志里的错误/告警 =="
grep -hE "ERROR|Traceback|Exception" "$OUT"/*.log | head -15 || true
