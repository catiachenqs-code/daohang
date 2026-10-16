#!/bin/bash
# SLAM 建图 v3：自包含（清场→仿真→slam→巡逻 v3[南带横扫]→存图→南墙验证→双份同步）
# 背景：v2 图南墙缺失（底 5 行仅 21 占据格 vs 北墙 305），g3(9.8,1.3) 踩未知区边缘，
# 是东南角 AMCL 退化/任务 abort 的根因。v3 巡逻加 (6.5,0.9)(4.5,0.9)(2.8,1.0) 南带。
exec > /tmp/map_v3.log 2>&1
source /opt/ros/humble/setup.bash
# WSL2 的 /dev/shm + FastDDS SHM 传输会留僵尸端口锁（幽灵服务/秒拒根因之一）→ 纯 UDP
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# WSL2 vEthernet 上 FastDDS 服务响应会丢包（lifecycle 卡死根因）→ 强制 loopback
export ROS_LOCALHOST_ONLY=1
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
cd ~/ranger_ws

echo "=== 0) 清全场（含矩阵/评测/录像残留） ==="
pkill -f "wsl_matrix_run" 2>/dev/null
pkill -9 -f "eval_runner|scenario_runner" 2>/dev/null
pkill -f "ros2 bag record" 2>/dev/null
pkill -f "laboratory_sim.launch" 2>/dev/null
pkill -f "navigation.launch" 2>/dev/null
pkill -f "ign gazebo" 2>/dev/null
pkill -f rviz2 2>/dev/null
pkill -f cmd_vel_to_joints 2>/dev/null
pkill -f async_slam_toolbox 2>/dev/null
sleep 3

echo "=== 1) 起仿真（无头） ==="
ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
SCAN_OK=0
for i in $(seq 1 30); do
    sleep 5
    timeout 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && { SCAN_OK=1; break; }
done
[ "$SCAN_OK" = "1" ] && echo "仿真就绪" || { echo "仿真超时"; exit 1; }

echo "=== 2) 清残留料堆 + 起转换器 + SLAM ==="
ign service -s /world/laboratory/remove --reqtype ignition.msgs.Entity \
    --reptype ignition.msgs.Boolean --timeout 3000 \
    --req 'name: "pile_extra_1" type: MODEL' 2>&1 | head -1
nohup ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
sleep 2
nohup ros2 launch ranger_mini_v3_nav2 slam.launch.py rviz:=false > /tmp/slam.log 2>&1 &
sleep 10
timeout 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "SLAM_UP"

echo "=== 3) 巡逻 v3（含南带横扫+东墙复扫） ==="
cp /mnt/d/导航/scripts/patrol.py ~/patrol.py
# patrol 已知退出死锁（PATROL_DONE 后挂住）→ 后台跑 + 监听完成标记 + 外部收杀
python3 -u ~/patrol.py > /tmp/patrol.log 2>&1 &
PATROL_PID=$!
for i in $(seq 1 300); do
    grep -q "PATROL_DONE" /tmp/patrol.log 2>/dev/null && break
    sleep 5
done
sleep 5   # 末段扫描进图
kill -9 $PATROL_PID 2>/dev/null
echo "--- 巡逻尾部 ---"
tail -6 /tmp/patrol.log

echo "=== 4) 备份 v2 → 存图 v3 ==="
sleep 3
pkill -f patrol.py 2>/dev/null; sleep 1
cp /home/<user>/lab.pgm /home/<user>/lab_v2_backup.pgm 2>/dev/null
cp /home/<user>/lab.yaml /home/<user>/lab_v2_backup.yaml 2>/dev/null
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab 2>&1 | tail -1

echo "=== 5) 墙体验证（东侧断言；南侧开放无边仅记录） ==="
python3 - <<'EOF'
with open('/home/<user>/lab.pgm','rb') as f:
    magic = f.readline()          # P5
    line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split())
    f.readline()                  # maxval
    data = f.read()
origin_x = float(__import__("re").search(r"origin: \[([-\d.]+)",
             open("/home/<user>/lab.yaml").read()).group(1))
east = sum(1 for r in range(h) for c in range(w)
           if data[r*w+c] < 100 and (origin_x + c*0.05) >= 10.9)
rows = [r for r in range(h) for c in range(w)
        if data[r*w+c] < 100 and (origin_x + c*0.05) >= 10.9]
print(f"图幅: {w}x{h}")
print(f"东侧带(x≥10.9)占用格: {east} 个，纵向跨度 {(max(rows)-min(rows))*0.05:.1f}m" if rows else "东侧无墙!")
assert east >= 60, f"东墙太淡（{east}<60），扫描覆盖不足"
south_unk = sum(1 for r in range(h-3, h) for c in range(w) if 100 <= data[r*w+c] < 240)
print(f"南带(底3行)未知格: {south_unk} —— SDF 实证南侧开放无边，未知即真实")
print("墙体验证通过")
EOF

echo "=== 6) 同步到包 src + Windows 主本 ==="
cp /home/<user>/lab.pgm /home/<user>/lab.yaml ~/ranger_ws/src/ranger_mini_v3_nav2/maps/
cp /home/<user>/lab.pgm /home/<user>/lab.yaml /mnt/d/导航/ranger_mini_v3_nav2/maps/
ls -la ~/ranger_ws/src/ranger_mini_v3_nav2/maps/ | grep lab
echo "MAPPING_V3_DONE"
