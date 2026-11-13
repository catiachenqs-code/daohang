#!/bin/bash
# 课程练习专用启动器（2026-11-13）：仿真(GUI) + 导航栈 + RViz，
# 供在 RViz 里手动点目标点练习（对照课程 P01-P08 的实操）。
# 与实验编排的区别：不录包、不评测、不写 experiments/ 目录。
# 夜批互斥守卫：夜批/四臂在跑时拒绝启动（两边开场清理会互杀）。
# 用法（在 Ubuntu 终端里）：bash /mnt/d/导航/scripts/wsl_course_practice.sh
# 退出：Ctrl-C（脚本会清理它自己启动的仿真/导航进程）。
exec > >(tee /tmp/course_practice.log) 2>&1
D=/mnt/d/导航
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}

echo "=== 0) 夜批互斥检查 ==="
if pgrep -f "night2_1112|wsl_four_arm|wsl_matrix_run" >/dev/null; then
    echo "拒绝启动：夜批/四臂批次正在运行（会互相杀进程）。"
    echo "等实验收账后再来；进度可看: bash $D/scripts/night_status.sh"
    exit 2
fi
echo "无夜批占用，继续。"

cleanup() {
    echo
    echo "=== 清理：停掉本次启动的仿真/导航 ==="
    pkill -f "laboratory_sim.launch"
    pkill -f "[i]gn gazebo"
    pkill -f "navigation.launch"
    pkill -f rviz2
    pkill -f "[c]md_vel_to_joints"
    pkill -f async_slam_toolbox
    exit 0
}
trap cleanup INT TERM

pkill -f "laboratory_sim.launch" 2>/dev/null
pkill -f "[i]gn gazebo" 2>/dev/null
pkill -f "navigation.launch" 2>/dev/null
pkill -f rviz2 2>/dev/null
sleep 2

echo "=== 1) 起仿真（带 RViz 传感器视图，Gazebo 保持无头） ==="
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=true enable_cameras:=false \
    > /tmp/practice_sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
echo "仿真就绪"

echo "=== 2) 起导航栈（自动带 RViz + cmd_vel_to_joints） ==="
setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=true \
    > /tmp/practice_nav.log 2>&1 &
NAV_OK=0
for i in $(seq 1 40); do
    sleep 2
    st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | head -1)
    case "$st" in active*) NAV_OK=1; break;; esac
done
if [ "$NAV_OK" != "1" ]; then
    echo "导航栈未就绪（amcl=$st）。看 /tmp/practice_nav.log；先退出重试。"
    read -r -p "按回车退出..." _
    cleanup
fi
bt=$(timeout -k 2 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
case "$bt" in active*) ;; *) echo "警告：bt_navigator=$bt（可能还需几秒，RViz 里稍后再试）";; esac

echo "=== 3) 发出生点初值（AMCL 无初值不发 map→odom） ==="
python3 - <<'EOF'
import rclpy, time
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init()
n = rclpy.create_node('practice_initpose')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time',
                                            rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
time.sleep(1.0)
for _ in range(3):
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x = 2.3
    m.pose.pose.position.y = 2.4
    m.pose.pose.orientation.z = 0.3826834
    m.pose.pose.orientation.w = 0.9238795
    pub.publish(m)
    time.sleep(0.3)
print('INITPOSE_SENT')
rclpy.shutdown()
EOF
sleep 3

cat <<'TIP'
============================================================
 练习就绪（RViz 窗口应已弹出）：
 1. 工具栏选 "2D Goal Pose"（或 Nav2 Goal），在地图上点一个
    绿色箭头的目标位姿 → 机器人开始导航（全局路径绿色/局部红色）。
 2. 想看行为树怎么编排：另开终端 ros2 topic echo /cmd_vel
    能看到速度指令随导航流动。
 3. 观察点：路径规划避障、到点判定、卡住时的恢复行为(转圈/后退)。
 4. 结束练习：回到本窗口按 Ctrl-C（脚本自动清理仿真/导航）。
 日志: /tmp/course_practice.log /tmp/practice_sim.log /tmp/practice_nav.log
============================================================
TIP

wait
