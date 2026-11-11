#!/bin/bash
# M2 验证（2026-11-11 夜批第 2 阶段）：地图回写管道 + AMCL 编舞首次上机。
# 验证链：
#   Test A  amcl-pause → AMCL inactive → amcl-resume → active + 初值重发
#           （"map→odom 唯一发布权交接"往返可用）
#   Test B  save 当前图 → hot-load（/map_server/load_map, result=0）→
#           amcl-resume-gt → /map 已换装
#   导航证明 m2_probe 单目标 SUCCEEDED（eval_run 自带门禁+初值）
# 判定：TEST A/B 全过 且 summary success_rate==1.0 → M2_VERIFY_PASS
# 退出码：0=PASS 3=编排失败（夜批据此决定是否跳过 M3/M4）
exec > /tmp/m2_verify.log 2>&1
D=/mnt/d/导航
RELOAD=$D/scripts/wsl_map_reload.sh
OUT=$D/experiments/2026-11-11_夜批/m2_verify
mkdir -p "$OUT"
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "=== 1) 清场 ==="
pkill -f "laboratory_sim.launch"; pkill -f "navigation.launch"; pkill -f "[i]gn gazebo"
pkill -f rviz2; pkill -f "[c]md_vel_to_joints"; pkill -f async_slam_toolbox
pkill -f "[c]hange_costmap_patcher"; rm -rf /dev/shm/fastrtps*; sleep 3

echo "=== 2) 仿真 + cmd_vel_to_joints ==="
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
setsid ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
sleep 2

echo "=== 3) 导航栈（默认 lab 地图，AMCL 门禁重试 ≤2） ==="
NAV_OK=0
for try in 1 2; do
    setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=false \
        > /tmp/nav.log 2>&1 &
    NP=$!
    for i in $(seq 1 30); do
        sleep 2
        st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | head -1)
        case "$st" in active*) NAV_OK=1; break;; esac
    done
    [ "$NAV_OK" = "1" ] && break
    echo "nav 未就绪($st)，重启重试"
    kill $NP 2>/dev/null; pkill -f "navigation.launch"; pkill -f "[c]md_vel_to_joints"; sleep 5
done
[ "$NAV_OK" = "1" ] || { echo "NAV_STACK_FAIL"; exit 3; }
bt=$(timeout -k 2 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
case "$bt" in active*) ;; *) echo "BT_NOT_ACTIVE($bt)"; exit 3;; esac

echo "=== 4) 出生点初值 ==="
python3 - <<'EOF'
import rclpy, time
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init()
n = rclpy.create_node('initpose_spawn')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time',
                                            rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
time.sleep(1.0)
for _ in range(2):
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x = 2.3
    m.pose.pose.position.y = 2.4
    m.pose.pose.orientation.z = 0.3826834
    m.pose.pose.orientation.w = 0.9238795
    pub.publish(m)
    time.sleep(0.5)
print('SPAWN_INITPOSE_SENT')
rclpy.shutdown()
EOF
sleep 3

echo "=== 5) Test A：AMCL 暂停/恢复往返 ==="
bash "$RELOAD" amcl-pause; tail -2 /tmp/map_reload.log
grep -q "AMCL_PAUSED" /tmp/map_reload.log || { echo "TEST_A_PAUSE_FAIL"; exit 3; }
bash "$RELOAD" amcl-resume; tail -3 /tmp/map_reload.log
grep -q "AMCL_ACTIVE" /tmp/map_reload.log && grep -q "INITPOSE_SENT" /tmp/map_reload.log \
    || { echo "TEST_A_RESUME_FAIL"; exit 3; }
echo "TEST_A_OK"

echo "=== 6) Test B：存图 → 热换图 → 真值初值恢复 ==="
bash "$RELOAD" save /home/<user>/lab_m2_test; tail -1 /tmp/map_reload.log
grep -q "SAVE_OK" /tmp/map_reload.log || { echo "TEST_B_SAVE_FAIL"; exit 3; }
bash "$RELOAD" hot-load /home/<user>/lab_m2_test; tail -2 /tmp/map_reload.log
grep -q "HOT_LOAD_OK" /tmp/map_reload.log || { echo "TEST_B_HOTLOAD_FAIL"; exit 3; }
bash "$RELOAD" amcl-resume-gt; tail -3 /tmp/map_reload.log
grep -q "INITPOSE_SENT" /tmp/map_reload.log || {
    echo "resume-gt 失败，退回出生点初值"
    bash "$RELOAD" amcl-resume
    grep -q "INITPOSE_SENT" /tmp/map_reload.log || { echo "TEST_B_RESUME_FAIL"; exit 3; }
}
sleep 5
echo "TEST_B_OK"

echo "=== 7) 导航证明：m2_probe 单目标（eval_run 自带门禁） ==="
TASK=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/tasks/m2_probe.yaml
bash "$D/scripts/wsl_eval_run.sh" "$TASK" "$OUT"

echo "=== 8) 判定 + 归档 ==="
SUM=$(ls -t "$OUT"/*.summary.yaml 2>/dev/null | head -1)
SR=$(python3 -c "import yaml; print(yaml.safe_load(open('$SUM'))['success_rate'])" 2>/dev/null)
echo "summary=$SUM success_rate=$SR"
cp /tmp/m2_verify.log /tmp/map_reload.log /tmp/eval_run.log /tmp/nav.log \
   /tmp/sim.log /tmp/cmdvel.log "$OUT/" 2>/dev/null
if [ "$SR" = "1.0" ] && grep -q "TEST_A_OK" /tmp/m2_verify.log \
   && grep -q "TEST_B_OK" /tmp/m2_verify.log; then
    echo "M2_VERIFY_PASS"
    exit 0
fi
echo "M2_VERIFY_FAIL"
exit 3
