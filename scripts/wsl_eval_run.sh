#!/bin/bash
# 评测编排器（由 Windows 隐藏窗口的 wsl.exe 持有）：
#   初值(读真值→/initialpose) → [可选场景注入] → eval_runner → 结果落盘
# 用法: bash wsl_eval_run.sh <task_yaml> <output_dir> [scenario_yaml]
# 日志: /tmp/eval_run.log（本脚本 + eval_runner 输出）
# 注意：不能用 set -u——ROS 的 setup.bash 依赖未定义变量（AMENT_TRACE_SETUP_FILES）
exec > /tmp/eval_run.log 2>&1
TASK="$1"; OUT="$2"; SCEN="${3:-}"

source /opt/ros/humble/setup.bash
# WSL2 的 /dev/shm + FastDDS SHM 传输会留僵尸端口锁（幽灵服务/秒拒根因之一）→ 纯 UDP
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# WSL2 vEthernet 上 FastDDS 服务响应会丢包（lifecycle 卡死根因）→ 强制 loopback
export ROS_LOCALHOST_ONLY=1
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe

# 把关①：AMCL 必须已激活（lifecycle 竞态会让它卡在未激活态，此时导航必败）
READY=0
for i in $(seq 1 30); do
    st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null)
    case "$st" in *active*) READY=1; break;; esac
    sleep 2
done
if [ "$READY" != "1" ]; then
    echo "NAV_NOT_READY: amcl state='$st'（重启栈后再试）"
    exit 2
fi
# 把关②：bt_navigator 必须已激活（动作服务在节点构造时就存在，未激活照样秒拒目标
# ——查 lifecycle 而不是 action list，2026-10-10 矩阵 5 轮全灭的根因）
BT_OK=0
for i in $(seq 1 60); do
    bt=$(timeout -k 2 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
    case "$bt" in active*) BT_OK=1; break;; esac   # 前缀匹配，防 inactive 误判
    sleep 2
done
if [ "$BT_OK" != "1" ]; then
    echo "NAV_NOT_READY: bt_navigator state='$bt'"
    exit 2
fi
echo "[$(date +%H:%M:%S)] AMCL + bt_navigator 均 active，发初值"

echo "[$(date +%H:%M:%S)] 1) 读真值 → /initialpose"
python3 - <<'EOF'
import rclpy, time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

rclpy.init()
n = rclpy.create_node('initpose_setter')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time',
                                            rclpy.Parameter.Type.BOOL, True)])
gt = {}
n.create_subscription(Odometry, '/ground_truth/odom',
                      lambda m: gt.update(x=m.pose.pose.position.x,
                                          y=m.pose.pose.position.y,
                                          q=m.pose.pose.orientation), 10)
end = time.time() + 10
while time.time() < end and 'x' not in gt:
    rclpy.spin_once(n, timeout_sec=0.2)
if 'x' not in gt:
    print('GT_FAIL'); rclpy.shutdown(); raise SystemExit(1)
print(f"真值: ({gt['x']:.3f}, {gt['y']:.3f})")
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.header.stamp = n.get_clock().now().to_msg()
msg.pose.pose.position.x = gt['x']
msg.pose.pose.position.y = gt['y']
msg.pose.pose.orientation = gt['q']
msg.pose.covariance[0] = 0.05; msg.pose.covariance[7] = 0.05
msg.pose.covariance[35] = 0.03
pub.publish(msg)
time.sleep(1.0)
pub.publish(msg)
print('INITPOSE_SENT x2')
rclpy.shutdown()
EOF
if [ $? -ne 0 ]; then echo "INITPOSE_FAILED"; exit 1; fi

SCEN_PID=""
if [ -n "$SCEN" ]; then
    echo "[$(date +%H:%M:%S)] 2) 场景注入: $SCEN"
    ros2 run ranger_mini_v3_navigation scenario_runner --ros-args \
        -p scenario_file:="$SCEN" > /tmp/scenario_run.log 2>&1 &
    SCEN_PID=$!
    sleep 10   # 让第一批事件进图再开始导航
else
    sleep 8    # AMCL 收敛
fi

# W2 轻档补丁（第 4 参 = 实验臂；none/缺省 = 不启动 patcher）
#   none      无补丁（对照）
#   blind     盲补：所有 material_pile 事件都标
#   suppress  仅语义抑制：off_path 不标 / corridor 不标（旧 semantic）
#   slow      语义抑制 + corridor 降速（/navigation/speed_scale -> 限幅节点）
# 兼容旧调用：patcher == suppress
ARM="${4:-none}"
PATCHER_PID=""
STRAT=""
case "$ARM" in
    none|"") STRAT="" ;;
    patcher|suppress|semantic) STRAT="semantic" ;;
    blind) STRAT="blind" ;;
    slow|semantic_slow) STRAT="semantic_slow" ;;
    *) echo "UNKNOWN_ARM: $ARM"; exit 2 ;;
esac
if [ -n "$STRAT" ]; then
    echo "[$(date +%H:%M:%S)] 2.5) patcher ON arm=$ARM strategy=$STRAT"
    setsid ros2 run ranger_mini_v3_navigation change_costmap_patcher --ros-args \
        -p strategy:="$STRAT" \
        -p enable_tiering:=false \
        -p publish_empty:=true \
        -p corridor_speed_scale:=0.5 \
        > /tmp/patcher.log 2>&1 &
    PATCHER_PID=$!
    sleep 2
fi

echo "[$(date +%H:%M:%S)] 3) eval_runner: $TASK -> $OUT"
ros2 run ranger_mini_v3_navigation eval_runner --ros-args \
    -p task_file:="$TASK" -p output_dir:="$OUT"

[ -n "$SCEN_PID" ] && kill "$SCEN_PID" 2>/dev/null
[ -n "$PATCHER_PID" ] && kill "$PATCHER_PID" 2>/dev/null
pkill -f "[c]hange_costmap_patcher" 2>/dev/null
echo "EVAL_RUN_DONE"
