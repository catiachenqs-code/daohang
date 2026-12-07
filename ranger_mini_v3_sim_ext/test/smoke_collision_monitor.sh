#!/usr/bin/env bash
# T5 安全节点冒烟（无 Gazebo）：
#   验证 collision_monitor.launch.py 能正常启动并激活（active），
#   空旷区透传 /cmd_vel_raw -> /cmd_vel，PolygonStop 内出现 3D 点云障碍时立刻降为零速。
set +u
source /opt/ros/humble/setup.bash
WS_SETUP="${WS_SETUP:-$HOME/ranger_ws/install/setup.bash}"
[ -f "$WS_SETUP" ] && source "$WS_SETUP"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-56}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

OUT="${OUT:-/tmp/collision_monitor_smoke}"
rm -rf "$OUT"
mkdir -p "$OUT"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT

ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --yaw 0 --pitch 0 --roll 0 \
  --frame-id odom --child-frame-id base_link >"$OUT/tf.log" 2>&1 &
PIDS+=($!)

ros2 launch ranger_mini_v3_sim_ext collision_monitor.launch.py \
  use_sim_time:=false autostart:=true >"$OUT/cm.log" 2>&1 &
PIDS+=($!)

# 等待 lifecycle_manager 激活 collision_monitor
ACTIVE=""
for _ in $(seq 1 20); do
  ACTIVE=$(timeout -k 2 5 ros2 lifecycle get /collision_monitor 2>/dev/null || true)
  if echo "$ACTIVE" | grep -q "^active"; then
    break
  fi
  sleep 0.5
done
echo "lifecycle=$ACTIVE"
echo "$ACTIVE" | grep -q "^active" || { echo "collision_monitor 未激活"; cat "$OUT/cm.log"; exit 1; }

# 用 rclpy 同时发自由/障碍点云、/scan 和 /cmd_vel_raw，校验 /cmd_vel 透传与停车拦截
python3 - <<'PY' >"$OUT/probe.log" 2>&1
import struct, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, PointCloud2, PointField

class Probe(Node):
    def __init__(self):
        super().__init__('cm_probe')
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.pc_pub = self.create_publisher(PointCloud2, '/depth/points', qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.latest_out = None
        self.create_subscription(Twist, '/cmd_vel', self._on_out, 10)

    def _on_out(self, msg):
        self.latest_out = msg.linear.x

    def pub_inputs(self, obstacle_in_stop: bool):
        now = self.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'base_link'
        scan.angle_min = -1.5
        scan.angle_max = 1.5
        scan.angle_increment = 0.3
        scan.range_min = 0.1
        scan.range_max = 10.0
        scan.ranges = [5.0] * 11
        self.scan_pub.publish(scan)

        pts = [(0.35, 0.0, 0.21)] * 5 if obstacle_in_stop else [(4.0, 0.0, 0.21)] * 5
        blob = b''.join(struct.pack('<fff', *p) for p in pts)
        pc = PointCloud2()
        pc.header.stamp = now
        pc.header.frame_id = 'base_link'
        pc.height = 1
        pc.width = len(pts)
        pc.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        pc.is_bigendian = False
        pc.point_step = 12
        pc.row_step = 12 * len(pts)
        pc.data = blob
        pc.is_dense = True
        self.pc_pub.publish(pc)

        cmd = Twist()
        cmd.linear.x = 0.20
        self.cmd_pub.publish(cmd)

rclpy.init()
node = Probe()
free_vx = None
stop_vx = None
try:
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        node.pub_inputs(False)
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.latest_out is not None and node.latest_out > 0.15:
            free_vx = node.latest_out
            break
    t1 = time.monotonic()
    while time.monotonic() - t1 < 2.0:
        node.pub_inputs(True)
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.latest_out is not None and abs(node.latest_out) < 1e-4:
            stop_vx = node.latest_out
            break
    print(f"free_vx={free_vx} stop_vx={stop_vx}")
    assert free_vx is not None and free_vx > 0.15, f"空旷透传失败: {free_vx}"
    assert stop_vx is not None and abs(stop_vx) < 1e-4, f"障碍停车失败: {stop_vx}"
finally:
    node.destroy_node()
    rclpy.try_shutdown()
PY
cat "$OUT/probe.log"
