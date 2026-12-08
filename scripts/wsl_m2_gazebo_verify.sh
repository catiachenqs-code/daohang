#!/usr/bin/env bash
# M2 Gazebo 仿真闭环通用验证脚本：
#   sim_world.launch.py (支持切换 laboratory.sdf / laboratory_rebar_table.sdf / laboratory_recessed_supports.sdf)
#   + nav2_safe.launch.py (AMCL + 3D costmap overlay + collision_monitor + depth_points + cmd_vel_to_joints)
#   + L2->L3->L4->L5 完整任务链路 + Gazebo 真值位姿误差/最小安全间隙/真值可达覆盖率独立核算
set +u

D=/mnt/d/导航
WS="${WS:-$HOME/ranger_ws}"
OUT="${OUT:-/tmp/m2_gazebo_verify}"
rm -rf "$OUT"
mkdir -p "$OUT"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-62}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
export DISPLAY="${DISPLAY:-:0}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}"
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export LP_NUM_THREADS=8
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
rm -rf /dev/shm/fastrtps*
ros2 daemon stop >/dev/null 2>&1 || true

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

DEFAULT_WORLD="$(ros2 pkg prefix ranger_mini_v3_gazebo)/share/ranger_mini_v3_gazebo/worlds/laboratory.sdf"
WORLD_FILE="${WORLD_FILE:-$DEFAULT_WORLD}"
SPAWN_X="${SPAWN_X:-2.3}"
SPAWN_Y="${SPAWN_Y:-2.4}"
SPAWN_YAW="${SPAWN_YAW:-1.5708}"
INIT_X="${INIT_X:-2.3}"
INIT_Y="${INIT_Y:-2.4}"
INIT_YAW="${INIT_YAW:-1.5708}"
USE_OMNI_BASE="${USE_OMNI_BASE:-true}"
# 全向横移精对准已由总调度拍板转正（M2-4b 实测胜出），默认 true；
# 差速对照显式 LATERAL_ENABLED=false（如 scripts/m2_4a_case_run.sh）。
# 注意：本变量会**覆盖** docking_l2.yaml 的 lateral_enabled，两者必须同向。
LATERAL_ENABLED="${LATERAL_ENABLED:-true}"
# 感知锁定严格门控（派工单 #15 拍板 true）：对接成功但感知从未锁定 → 拒收该站。
# 注意：mission_manager 启动时**不带 --params-file**，real_stack_params.yaml 的同名键
# 在实跑里不生效，必须在这里显式下发，否则拍板的严格门控等于没开。
REQUIRE_PERCEPTION_LOCK="${REQUIRE_PERCEPTION_LOCK:-true}"
ENABLE_3D_COSTMAP="${ENABLE_3D_COSTMAP:-true}"
OCCLUDE_AXIS="${OCCLUDE_AXIS:-}"          # 可选: "x_gt" 或 "y_gt" 半遮挡点云过滤
OCCLUDE_CUTOFF="${OCCLUDE_CUTOFF:-0.0}"   # odom 系裁剪阈值
FAIL_ONCE_NODES="${FAIL_ONCE_NODES:-}"    # 可选: 例如 "2" 触发机械臂不可达补站

# 任务列表：格式 "config_yaml|true_x|true_y|true_yaw|size_x|size_y"
DEFAULT_SPECS="$D/ranger_mini_v3_mission/config/target_flat_task.yaml|4.00|1.85|0.00|0.58|0.58 $D/ranger_mini_v3_mission/config/target_vertical_task.yaml|2.80|4.75|0.00|0.58|0.04"
TASK_SPECS="${TASK_SPECS:-$DEFAULT_SPECS}"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do
    kill -- -"$pid" 2>/dev/null || kill "$pid" 2>/dev/null || true
  done
  pkill -9 -f '[i]gn gazebo' 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT

echo "=== [1/5] 启动 Gazebo (world=$(basename "$WORLD_FILE")) ==="
setsid ros2 launch ranger_mini_v3_sim_ext sim_world.launch.py \
  world_file:="$WORLD_FILE" \
  start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=true \
  spawn_x:="$SPAWN_X" spawn_y:="$SPAWN_Y" spawn_yaw:="$SPAWN_YAW" \
  >"$OUT/gazebo.log" 2>&1 &
PIDS+=($!)

for _ in $(seq 1 50); do
  if timeout -k 2 3 ros2 topic list 2>/dev/null | grep -q "^/odom$"; then
    break
  fi
  sleep 1
done
timeout -k 2 20 ros2 topic echo /odom --once >/dev/null 2>&1 || {
  echo "[FAIL] Gazebo /odom 未就绪"; tail -40 "$OUT/gazebo.log"; exit 1;
}

echo "=== [2/5] 启动 nav2_safe.launch.py (omni=$USE_OMNI_BASE, 3d_costmap=$ENABLE_3D_COSTMAP) ==="
setsid ros2 launch ranger_mini_v3_sim_ext nav2_safe.launch.py \
  use_sim_time:=true rviz:=false \
  use_omni_base:="$USE_OMNI_BASE" \
  enable_3d_costmap:="$ENABLE_3D_COSTMAP" \
  >"$OUT/nav2_safe.log" 2>&1 &
PIDS+=($!)

wait_active() {
  local node="$1"
  # 注意：本机 WSL2 + llvmpipe 高负载下，ros2 CLI 冷发现需 ~20 s，
  # 原来的 `timeout 4` 会在发现完成前就被 SIGTERM，导致节点明明已
  # active 却连续 50 次判"未激活"。改为 --no-daemon --spin-time 5
  # + 20 s 外层超时，发现过程可预测；迭代 24 次上限约 8 min。
  for _ in $(seq 1 24); do
    local st
    st=$(timeout -k 2 20 ros2 lifecycle get --no-daemon --spin-time 5 "$node" 2>/dev/null || true)
    if echo "$st" | grep -q "^active"; then
      echo "$node -> $st"
      return 0
    fi
    sleep 1
  done
  echo "[FAIL] $node 未在超时内激活"
  return 1
}

wait_active /amcl || { tail -40 "$OUT/nav2_safe.log"; exit 1; }

echo "=== [3/5] 发送 AMCL 初始位姿 ($INIT_X, $INIT_Y, $INIT_YAW) 解锁 map->odom 并等待 Nav2/碰撞监控就绪 ==="
python3 - "$INIT_X" "$INIT_Y" "$INIT_YAW" <<'PY' >"$OUT/initpose.log" 2>&1
import math, sys, time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

x, y, yaw = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
rclpy.init()
node = rclpy.create_node('initpose_sender')
pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.pose.pose.position.x = x
msg.pose.pose.position.y = y
msg.pose.pose.orientation.z = math.sin(0.5 * yaw)
msg.pose.pose.orientation.w = math.cos(0.5 * yaw)
cov = [0.0] * 36
cov[0] = 0.04
cov[7] = 0.04
cov[35] = 0.02
msg.pose.covariance = cov

# 先等 publisher 与 AMCL 的订阅完成匹配再发。高负载（llvmpipe 软渲染）下
# DDS 发现实测需 10–20 s，原先只连发 4 次共 1.6 s 就退出，消息会全部丢在
# 匹配之前 → AMCL 永不发布 map->odom → global_costmap 激活超时 → 整链卡死。
t0 = time.monotonic()
while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 30.0:
    rclpy.spin_once(node, timeout_sec=0.1)
print(f'initpose: subscribers={pub.get_subscription_count()} '
      f'after {time.monotonic() - t0:.1f}s', flush=True)
for _ in range(10):
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(0.4)
node.destroy_node()
rclpy.try_shutdown()
PY

wait_active /bt_navigator || { tail -40 "$OUT/nav2_safe.log"; exit 1; }
wait_active /collision_monitor || { tail -40 "$OUT/nav2_safe.log"; exit 1; }

timeout -k 2 15 python3 - <<'PY' || { echo "[FAIL] /depth/points 校验失败"; tail -30 "$OUT/nav2_safe.log"; exit 1; }
import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

rclpy.init()
node = Node('depth_points_probe')
got = []
node.create_subscription(PointCloud2, '/depth/points', lambda m: got.append((m.header.frame_id, m.width * m.height)), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < 10.0 and not got:
    rclpy.spin_once(node, timeout_sec=0.1)
node.destroy_node()
rclpy.try_shutdown()
print('depth_points_probe:', got[0] if got else None)
assert got and got[0][1] > 0
PY

CLOUD_TOPIC="/depth/points"
if [ -n "$OCCLUDE_AXIS" ]; then
  echo "=== [3b] 启用点云局部遮挡滤波器 ($OCCLUDE_AXIS @ $OCCLUDE_CUTOFF) ==="
  CLOUD_TOPIC="/depth/points_occluded"
  setsid python3 - "$OCCLUDE_AXIS" "$OCCLUDE_CUTOFF" <<'PY' >"$OUT/occluder.log" 2>&1 &
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener
from ranger_mini_v3_targetperception.cloud_ops import unpack_pointcloud2_xyz, pack_xyz_to_pointcloud2_fields
from ranger_mini_v3_targetperception.se2 import transform_to_matrix44, transform_points_3d

axis_mode = sys.argv[1]
cutoff = float(sys.argv[2])

class CloudOccluder(Node):
    def __init__(self):
        super().__init__('cloud_occluder', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(PointCloud2, '/depth/points_occluded', qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/depth/points', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        try:
            pts = unpack_pointcloud2_xyz(msg, stride_step=2)
            if pts.shape[0] == 0:
                return
            tf = self.tf_buf.lookup_transform('odom', msg.header.frame_id, Time(), timeout=Duration(seconds=0.05))
            t, q = tf.transform.translation, tf.transform.rotation
            mat = transform_to_matrix44(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
            pts_odom = transform_points_3d(pts, mat)
            if abs(float(t.z)) < 0.15:
                pts_odom = pts_odom.copy()
                pts_odom[:, 2] += 0.31
            if axis_mode == 'x_gt':
                keep = pts_odom[:, 0] <= cutoff
            elif axis_mode == 'x_lt':
                keep = pts_odom[:, 0] >= cutoff
            elif axis_mode == 'y_gt':
                keep = pts_odom[:, 1] <= cutoff
            else:
                keep = np.ones(pts_odom.shape[0], dtype=bool)
            kept = pts_odom[keep]
            blob, count, step = pack_xyz_to_pointcloud2_fields(kept)
            out = PointCloud2()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = 'odom'
            out.height = 1
            out.width = count
            out.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            out.is_bigendian = False
            out.point_step = step
            out.row_step = step * count
            out.data = blob
            out.is_dense = True
            self.pub.publish(out)
        except Exception:
            pass

rclpy.init()
n = CloudOccluder()
try:
    rclpy.spin(n)
finally:
    n.destroy_node()
    rclpy.try_shutdown()
PY
  PIDS+=($!)
  sleep 2
fi

TP_PARAMS="$(ros2 pkg prefix ranger_mini_v3_targetperception)/share/ranger_mini_v3_targetperception/config/targetperception.yaml"
SP_PARAMS="$(ros2 pkg prefix ranger_mini_v3_stationplan)/share/ranger_mini_v3_stationplan/config/stationplan.yaml"
DK_PARAMS="$(ros2 pkg prefix ranger_mini_v3_docking)/share/ranger_mini_v3_docking/config/docking_l2.yaml"
LAB_MAP="$D/ranger_mini_v3_nav2/maps/lab.yaml"

setsid ros2 run ranger_mini_v3_targetperception targetperception_node --ros-args \
  --params-file "$TP_PARAMS" -p use_sim_time:=true -p cloud_topic:="$CLOUD_TOPIC" \
  >"$OUT/targetperception.log" 2>&1 &
PIDS+=($!)

setsid ros2 run ranger_mini_v3_stationplan stationplan_node --ros-args \
  --params-file "$SP_PARAMS" -p use_sim_time:=true -p map_yaml:="$LAB_MAP" \
  >"$OUT/stationplan.log" 2>&1 &
PIDS+=($!)

setsid ros2 run ranger_mini_v3_docking docking_node --ros-args \
  --params-file "$DK_PARAMS" -p use_sim_time:=true -p lateral_enabled:="$LATERAL_ENABLED" \
  >"$OUT/docking.log" 2>&1 &
PIDS+=($!)

ARM_EXTRA_ARGS=()
if [ -n "$FAIL_ONCE_NODES" ]; then
  ARM_EXTRA_ARGS=(-p "fail_once_node_ids:=[$FAIL_ONCE_NODES]")
fi
setsid ros2 run ranger_mini_v3_mission fake_arm_node --ros-args \
  -p work_duration_s:=0.6 -p use_sim_time:=true "${ARM_EXTRA_ARGS[@]}" \
  >"$OUT/fake_arm.log" 2>&1 &
PIDS+=($!)

sleep 3

IDX=0
for SPEC in $TASK_SPECS; do
  IDX=$((IDX + 1))
  IFS='|' read -r CONFIG TX TY TYAW SX SY <<< "$SPEC"
  CASE_NAME="case_${IDX}_$(basename "$CONFIG" .yaml)"
  CASE_DIR="$OUT/$CASE_NAME"
  mkdir -p "$CASE_DIR/reports"
  echo "=== [4/5] 运行用例 $CASE_NAME ($CONFIG, true=($TX,$TY,$TYAW)) ==="

  # 计算 T_{target <- world} 固定真值变换供 mission_manager 核算真值停靠误差
  INV_TF=$(python3 -c "import math; tx,ty,tyaw=$TX,$TY,$TYAW; c,s=math.cos(tyaw),math.sin(tyaw); print(f'[{-c*tx - s*ty:.6f}, {s*tx - c*ty:.6f}, {-tyaw:.6f}]')")

  setsid ros2 run ranger_mini_v3_mission mock_taskmap --ros-args \
    -p config_file:="$CONFIG" -p use_sim_time:=true >"$CASE_DIR/taskmap.log" 2>&1 &
  TM_PID=$!

  setsid ros2 run ranger_mini_v3_mission mission_manager --ros-args \
    -p report_dir:="$CASE_DIR/reports" -p max_retries:=1 -p max_replans:=2 \
    -p work_action:=/work_at_station -p truth_topic:=/ground_truth/odom \
    -p "truth_to_station_frame_tf:=$INV_TF" \
    -p require_perception_lock:="$REQUIRE_PERCEPTION_LOCK" \
    -p dock_timeout_s:=150.0 -p use_sim_time:=true >"$CASE_DIR/manager.log" 2>&1 &
  MM_PID=$!

  # 启动真值轨迹与安全间隙采样器
  setsid python3 - "$CASE_DIR/telemetry.json" "$CONFIG" "$TX" "$TY" "$TYAW" "$SX" "$SY" <<'PY' >"$CASE_DIR/telemetry.log" 2>&1 &
import json, math, signal, sys, time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
try:  # Humble 起提供；老版本 rclpy 无此枚举时退回默认行为（信号仍在 init 之后注册，仍归我们处理）
    from rclpy.signals import SignalHandlerOptions
except ImportError:  # pragma: no cover
    SignalHandlerOptions = None
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from std_msgs.msg import Bool, Float32

out_json, cfg_path = sys.argv[1], sys.argv[2]
tx, ty, tyaw, sx, sy = [float(x) for x in sys.argv[3:8]]

def q2yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

def poly_box_dist_2d(rx, ry, ryaw, bx, by, byaw, b_hx, b_hy):
    # 机械臂收起包络 (base_link: x in [-0.42, 0.45], y in [-0.35, 0.35]) 到目标矩形的精确 2D 表面最小间隙
    # 在两多边形边上高密采样顶点计算有符号最小距离（<0 表示重叠碰撞）
    u_pts = np.linspace(-0.42, 0.45, 25)
    v_pts = np.linspace(-0.35, 0.35, 21)
    edge_r = np.vstack([
        np.column_stack([u_pts, np.full_like(u_pts, -0.35)]),
        np.column_stack([u_pts, np.full_like(u_pts,  0.35)]),
        np.column_stack([np.full_like(v_pts, -0.42), v_pts]),
        np.column_stack([np.full_like(v_pts,  0.45), v_pts]),
    ])
    cr, sr = math.cos(ryaw), math.sin(ryaw)
    wx = rx + cr * edge_r[:, 0] - sr * edge_r[:, 1]
    wy = ry + sr * edge_r[:, 0] + cr * edge_r[:, 1]
    # 变到目标局部系
    cb, sb = math.cos(byaw), math.sin(byaw)
    dx, dy = wx - bx, wy - by
    lx =  cb * dx + sb * dy
    ly = -sb * dx + cb * dy
    qx = np.abs(lx) - b_hx
    qy = np.abs(ly) - b_hy
    outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
    inside = np.minimum(np.maximum(qx, qy), 0.0)
    d1 = float(np.min(outside + inside))

    # 反向：目标边采样到车包络局部系
    bu = np.linspace(-b_hx, b_hx, 25)
    bv = np.linspace(-b_hy, b_hy, 21)
    edge_b = np.vstack([
        np.column_stack([bu, np.full_like(bu, -b_hy)]),
        np.column_stack([bu, np.full_like(bu,  b_hy)]),
        np.column_stack([np.full_like(bv, -b_hx), bv]),
        np.column_stack([np.full_like(bv,  b_hx), bv]),
    ])
    bwx = bx + cb * edge_b[:, 0] - sb * edge_b[:, 1]
    bwy = by + sb * edge_b[:, 0] + cb * edge_b[:, 1]
    rdx, rdy = bwx - rx, bwy - ry
    rlx =  cr * rdx + sr * rdy
    rly = -sr * rdx + cr * rdy
    # 车包络中心 x=0.015, hx=0.435; y=0, hy=0.35
    rqx = np.abs(rlx - 0.015) - 0.435
    rqy = np.abs(rly) - 0.35
    rout = np.hypot(np.maximum(rqx, 0.0), np.maximum(rqy, 0.0))
    rin = np.minimum(np.maximum(rqx, rqy), 0.0)
    d2 = float(np.min(rout + rin))
    return min(d1, d2)

class Telemetry(Node):
    def __init__(self):
        super().__init__('m2_telemetry')
        self.min_clearance_m = 999.0
        self.gt_samples = 0
        self.last_gt = None
        self.work_gt_poses = []
        self.arm_stowed = True
        self.locked_ever = False
        self.max_conf = 0.0
        self.last_tp = None
        self.cmd_raw_cnt = 0
        self.cmd_out_cnt = 0
        self.cm_interventions = 0
        self.last_raw_vx = 0.0
        # 误差拆解遥测（派工单 #6）：GT / 里程计 / 相对位姿三路时序，按仿真时钟戳对齐
        self.s_gt = []      # (t, x, y, yaw)  world 系真值
        self.s_odom = []    # (t, x, y, yaw)  里程计
        self.s_rel = []     # (t, frame, x, y, yaw) /docking/relative_pose

        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/docking/relative_pose', self.on_rel, 20)
        self.create_subscription(Bool, '/arm/stowed', self.on_arm, 10)
        self.create_subscription(Bool, '/target_perception/locked', self.on_lock, 10)
        self.create_subscription(Float32, '/target_perception/confidence', self.on_conf, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/target_perception/target_pose', self.on_tp, 10)
        self.create_subscription(Twist, '/cmd_vel_raw', self.on_raw, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_out, 20)

    def on_gt(self, m):
        p = m.pose.pose.position
        yaw = q2yaw(m.pose.pose.orientation)
        self.last_gt = (float(p.x), float(p.y), float(yaw))
        self.gt_samples += 1
        self.s_gt.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                          float(p.x), float(p.y), float(yaw)))
        d = poly_box_dist_2d(p.x, p.y, yaw, tx, ty, tyaw, 0.5 * sx, 0.5 * sy)
        if d < self.min_clearance_m:
            self.min_clearance_m = d

    def on_odom(self, m):
        p = m.pose.pose.position
        self.s_odom.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                            float(p.x), float(p.y), float(q2yaw(m.pose.pose.orientation))))

    def on_rel(self, m):
        p = m.pose.pose.position
        self.s_rel.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                           str(m.header.frame_id), float(p.x), float(p.y),
                           float(q2yaw(m.pose.pose.orientation))))

    def on_arm(self, m):
        prev = self.arm_stowed
        self.arm_stowed = bool(m.data)
        if prev and not self.arm_stowed and self.last_gt is not None:
            self.work_gt_poses.append(self.last_gt)

    def on_lock(self, m):
        if m.data:
            self.locked_ever = True

    def on_conf(self, m):
        if m.data > self.max_conf:
            self.max_conf = float(m.data)

    def on_tp(self, m):
        p = m.pose.pose.position
        self.last_tp = (float(p.x), float(p.y), float(q2yaw(m.pose.pose.orientation)))

    def on_raw(self, m):
        self.cmd_raw_cnt += 1
        self.last_raw_vx = float(m.linear.x)

    def on_out(self, m):
        self.cmd_out_cnt += 1
        if abs(self.last_raw_vx) > 0.02 and abs(float(m.linear.x)) + 0.01 < abs(self.last_raw_vx):
            self.cm_interventions += 1

stop = False
def _sig(*_):
    global stop
    stop = True

# 注意：rclpy.init() 默认以 SignalHandlerOptions.ALL 安装 SIGINT/SIGTERM 处理函数，
# 会覆盖先注册的自定义 handler，导致 stop 永不置位、spin_once 抛
# ExternalShutdownException 而跳过下方写盘逻辑（telemetry.json 缺失的根因）。
# 因此显式关闭 rclpy 的信号接管，再把自定义 handler 注册在 init 之后，双保险。
if SignalHandlerOptions is not None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
else:
    rclpy.init()
signal.signal(signal.SIGTERM, _sig)
signal.signal(signal.SIGINT, _sig)
node = Telemetry()
while rclpy.ok() and not stop:
    try:
        rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        break

# 先落一份最小结果：即使后面的统计或 yaml 解析抛异常，telemetry.json 也不会缺失
with open(out_json, 'w', encoding='utf-8') as _f:
    json.dump({'partial': True, 'gt_samples': node.gt_samples,
               'note': 'spin loop exited; full summary pending'},
              _f, ensure_ascii=False, indent=2)

# 用真值停靠站位计算节点真实可达覆盖率
cfg = yaml.safe_load(open(cfg_path, encoding='utf-8'))
nodes = cfg.get('nodes', [])
poses = node.work_gt_poses or ([node.last_gt] if node.last_gt else [])
covered_ids = set()
ct, st_a = math.cos(tyaw), math.sin(tyaw)
for rx, ry, ryaw in poses:
    ax = rx + 0.25 * math.cos(ryaw)
    ay = ry + 0.25 * math.sin(ryaw)
    az = 0.32  # Gazebo base_link z ≈ 0.32 m, arm_offset_z = 0.0 -> 节点 z 定义在地面高度系（target 原点 z=0）
    for nd in nodes:
        pos = nd['position']
        wx = tx + ct * float(pos['x']) - st_a * float(pos['y'])
        wy = ty + st_a * float(pos['x']) + ct * float(pos['y'])
        wz = float(pos['z'])
        r_horiz = math.hypot(wx - ax, wy - ay)
        dz = wz - 0.0  # stationplan 中 reach_z 相对 arm_offset_z=0.0 校验 pos.z
        if 0.40 <= r_horiz <= 1.15 and -0.20 <= dz <= 1.30:
            covered_ids.add(int(nd['id']))

tp_err_pos = tp_err_yaw_deg = None
if node.last_tp is not None:
    tp_err_pos = math.hypot(node.last_tp[0] - tx, node.last_tp[1] - ty)
    dyaw = math.fmod(node.last_tp[2] - tyaw + math.pi, 2.0 * math.pi)
    if dyaw <= 0:
        dyaw += 2.0 * math.pi
    tp_err_yaw_deg = math.degrees(abs(dyaw - math.pi))

summary = {
    'gt_samples': node.gt_samples,
    'min_stowed_arm_clearance_m': round(node.min_clearance_m, 4) if node.min_clearance_m < 900 else None,
    'perception_locked': node.locked_ever,
    'perception_max_confidence': round(node.max_conf, 4),
    'perception_target_pose_odom': node.last_tp,
    'perception_err_pos_m': round(tp_err_pos, 4) if tp_err_pos is not None else None,
    'perception_err_yaw_deg': round(tp_err_yaw_deg, 3) if tp_err_yaw_deg is not None else None,
    'work_station_gt_poses': poses,
    'true_reachable_nodes': len(covered_ids),
    'total_nodes': len(nodes),
    'true_reach_coverage': round(len(covered_ids) / max(1, len(nodes)), 4),
    'cmd_vel_raw_msgs': node.cmd_raw_cnt,
    'cmd_vel_out_msgs': node.cmd_out_cnt,
    'cm_speed_reductions': node.cm_interventions,
}
with open(out_json, 'w', encoding='utf-8') as f:
    json.dump(summary, f, ensure_ascii=False, indent=2)

# 三路时序落盘，供四笔账拆解（锁定偏差 / odom 漂移 / 对接估计误差 / 约定差异）
def _arr(rows, cols):
    return np.array([[r[c] for c in cols] for r in rows], dtype=float) if rows else np.zeros((0, len(cols)))
try:
    np.savez(out_json.replace('.json', '_series.npz'),
             gt=_arr(node.s_gt, (0, 1, 2, 3)), odom=_arr(node.s_odom, (0, 1, 2, 3)),
             rel=_arr(node.s_rel, (0, 2, 3, 4)),
             rel_frames=np.array([r[1] for r in node.s_rel], dtype=str),
             truth_target=np.array([tx, ty, tyaw], dtype=float))
except Exception as _exc:  # 落盘失败不影响主结果
    print('series dump failed:', _exc)
node.destroy_node()
rclpy.try_shutdown()
PY
  TEL_PID=$!

  sleep 4
  # 墙钟上限按实测实时率反推：RTF≈0.44 时，单站（导航+对接+作业）约 125 s 墙钟，
  # 双站（初始站 + 补站）实测约 250–300 s。原 220 s 会在补站途中把用例判成
  # "被外部取消"。放宽到 900 s；任务本身的超时仍由 mission_manager/docking 内部
  # 的 sim-time 参数约束，这里只加墙钟余量。
  timeout -k 2 900 ros2 topic echo /mission/report --once \
    --qos-durability transient_local >"$CASE_DIR/report.txt" 2>&1 &
  ECHO_PID=$!
  sleep 2
  timeout -k 2 15 ros2 service call /mission/start std_srvs/srv/Trigger "{}" \
    >"$CASE_DIR/start.txt" 2>&1 || true
  wait "$ECHO_PID" 2>/dev/null || true

  timeout -k 2 5 ros2 service call /mission/cancel std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
  sleep 1
  kill -INT -- -"$TEL_PID" 2>/dev/null || kill -INT "$TEL_PID" 2>/dev/null || true
  wait "$TEL_PID" 2>/dev/null || true
  kill -- -"$MM_PID" 2>/dev/null || kill "$MM_PID" 2>/dev/null || true
  kill -- -"$TM_PID" 2>/dev/null || kill "$TM_PID" 2>/dev/null || true
  sleep 2

  echo "--- $CASE_NAME mission report ---"
  for f in "$CASE_DIR"/reports/*.json; do [ -f "$f" ] && python3 -m json.tool "$f"; done
  echo "--- $CASE_NAME telemetry ---"
  [ -f "$CASE_DIR/telemetry.json" ] && cat "$CASE_DIR/telemetry.json"
done

echo "=== [5/5] M2 批次运行结束 ==="
