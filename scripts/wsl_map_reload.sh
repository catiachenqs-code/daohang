#!/bin/bash
# 地图回写管道（2026-10-28 新建，中/重档共用缺失基建）：
#   SLAM 产物图 → 热加载进 Nav2 map_server → AMCL 暂停/恢复编舞。
# 全仓库此前零先例（只有"存图+重启整栈换 map: 参数"一条冷路径）。
#
# 用法（每个子命令可单独点火，守则第五节）：
#   wsl_map_reload.sh save <前缀>        map_saver 存图（pgm+yaml）
#   wsl_map_reload.sh hot-load <前缀>    调 /map_server/load_map 热换图
#                                        （nav2_msgs/srv/LoadMap, result==0）
#   wsl_map_reload.sh map-load-time      探针：/map 的 map_load_time
#   wsl_map_reload.sh amcl-pause         AMCL deactivate（SLAM 期间让出
#                                        map→odom 唯一发布权）
#   wsl_map_reload.sh amcl-resume        AMCL activate + 重发出生点初值
#                                        （Humble 铁：无初值不发 map→odom）
#   wsl_map_reload.sh amcl-resume-gt     同上，但初值读当前 /ground_truth/odom
#                                        （扫描结束后机器人不在出生点时用）
#   wsl_map_reload.sh amcl-state         探针：AMCL lifecycle 状态
#
# 编舞铁律（nav2_params/README 口径）：全系统 map→odom 只许一个发布者——
# AMCL 活着时严禁起 slam_toolbox；起 SLAM 前必 amcl-pause，收尾必 amcl-resume。
# 生命周期状态匹配用前缀 active*/inactive*（inactive 含 active 子串）。
exec > /tmp/map_reload.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1

CMD=$1; PREFIX=$2
SPAWN_X=2.3; SPAWN_Y=2.4; SPAWN_YAW=1.5707963

case "$CMD" in
save)
    timeout -k 5 60 ros2 run nav2_map_server map_saver_cli -f "$PREFIX" 2>&1 | tail -1
    ls -la "${PREFIX}.pgm" "${PREFIX}.yaml" >/dev/null 2>&1 \
        && echo "SAVE_OK $PREFIX" || echo "SAVE_FAIL $PREFIX"
    ;;

hot-load)
    # nav2_msgs/srv/LoadMap：请求 map_url（yaml 路径），响应 result 0=成功
    PREFIX="$PREFIX" python3 - <<'PYEOF'
import os, rclpy
from nav2_msgs.srv import LoadMap
rclpy.init()
n = rclpy.create_node('map_hot_loader')
cli = n.create_client(LoadMap, '/map_server/load_map')
if not cli.wait_for_service(timeout_sec=10):
    print('LOADMAP_SERVICE_NOT_FOUND')
    raise SystemExit(1)
req = LoadMap.Request()
req.map_url = os.environ['PREFIX'] + '.yaml'
fut = cli.call_async(req)
import time
t0 = time.monotonic()
while not fut.done() and time.monotonic() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.2)
if not fut.done():
    print('LOADMAP_TIMEOUT')
    raise SystemExit(1)
r = fut.result()
m = r.map.info
print(f'LOADMAP result={r.result} 图幅{m.width}x{m.height} '
      f'load_time={m.map_load_time.sec}.{m.map_load_time.nanosec:09d}')
raise SystemExit(0 if r.result == 0 else 2)
PYEOF
    rc=$?
    [ $rc -eq 0 ] && echo "HOT_LOAD_OK $PREFIX" || echo "HOT_LOAD_FAIL(rc=$rc) $PREFIX → 退路：重启栈换 map:= 参数"
    ;;

map-load-time)
    timeout -k 3 15 ros2 topic echo /map --once --field info.map_load_time 2>/dev/null | head -4
    ;;

amcl-pause)
    timeout -k 3 20 ros2 lifecycle set /amcl deactivate 2>&1 | tail -1
    st=$(timeout -k 3 10 ros2 lifecycle get /amcl 2>/dev/null | head -1)
    case "$st" in inactive*) echo "AMCL_PAUSED($st)";;
        *) echo "AMCL_PAUSE_UNEXPECTED($st)";;
    esac
    ;;

amcl-resume|amcl-resume-gt)
    timeout -k 3 20 ros2 lifecycle set /amcl activate 2>&1 | tail -1
    st=$(timeout -k 3 10 ros2 lifecycle get /amcl 2>/dev/null | head -1)
    case "$st" in active*) echo "AMCL_ACTIVE($st)";;
        *) echo "AMCL_RESUME_UNEXPECTED($st)";;
    esac
    # 初值：无 /initialpose AMCL 不发 map→odom（工程守则五）。
    # amcl-resume-gt = 读当前真值位姿（扫描结束后机器人不在出生点）。
    if [ "$CMD" = "amcl-resume-gt" ]; then
        python3 - <<'PYEOF'
import time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
rclpy.init()
n = rclpy.create_node('initpose_gt')
n.set_parameters([rclpy.parameter.Parameter(
    'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
gt = {}
n.create_subscription(
    Odometry, '/ground_truth/odom',
    lambda m: gt.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y,
                        q=m.pose.pose.orientation), 10)
end = time.time() + 10
while time.time() < end and 'x' not in gt:
    rclpy.spin_once(n, timeout_sec=0.2)
if 'x' not in gt:
    print('GT_FAIL(用 amcl-resume 出生点版兜底)')
    raise SystemExit(1)
print(f"当前真值: ({gt['x']:.3f}, {gt['y']:.3f})")
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
time.sleep(1.0)
for _ in range(3):
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x = gt['x']
    m.pose.pose.position.y = gt['y']
    m.pose.pose.orientation = gt['q']
    pub.publish(m)
    time.sleep(0.3)
print('INITPOSE_SENT x3')
rclpy.shutdown()
PYEOF
    else
        python3 - <<PYEOF
import rclpy, time
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init()
n = rclpy.create_node('initpose_republisher')
n.set_parameters([rclpy.parameter.Parameter(
    'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
time.sleep(1.0)
for _ in range(3):
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x = $SPAWN_X
    m.pose.pose.position.y = $SPAWN_Y
    m.pose.pose.orientation.z = 0.3826834
    m.pose.pose.orientation.w = 0.9238795
    pub.publish(m)
    time.sleep(0.3)
print('INITPOSE_SENT')
rclpy.shutdown()
PYEOF
    fi
    ;;

amcl-state)
    timeout -k 3 10 ros2 lifecycle get /amcl 2>/dev/null | head -1
    ;;

*)
    echo "用法: $0 save|hot-load|map-load-time|amcl-pause|amcl-resume|amcl-state <前缀>"
    exit 1
    ;;
esac
