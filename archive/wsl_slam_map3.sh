#!/bin/bash
# SLAM 建图 v3：东侧贴墙巡逻 → lab_v2 地图 → 东墙验证
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

echo "=== -1) 备份 v1 地图 ==="
cp /home/<user>/lab.pgm /home/<user>/lab_v1.pgm 2>/dev/null
cp /home/<user>/lab.yaml /home/<user>/lab_v1.yaml 2>/dev/null

echo "=== 0) 同步 v2 巡逻器 ==="
cp /mnt/d/导航/scripts/patrol.py ~/patrol.py

echo "=== 1) 清场+转换器+slam ==="
pkill -f cmd_vel_to_joints 2>/dev/null; pkill -f async_slam_toolbox 2>/dev/null; sleep 1
ign service -s /world/laboratory/remove --reqtype ignition.msgs.Entity \
  --reptype ignition.msgs.Boolean --timeout 3000 \
  --req 'name: "pile_extra_1" type: MODEL' 2>&1 | head -1
nohup ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel4.log 2>&1 &
sleep 2
nohup ros2 launch ranger_mini_v3_nav2 slam.launch.py rviz:=false > /tmp/slam3.log 2>&1 &
sleep 10
timeout 8 ros2 topic list 2>/dev/null | grep -x "/map" && echo "SLAM_UP"

echo "=== 2) 巡逻（含东侧贴墙段） ==="
python3 -u ~/patrol.py > /tmp/patrol2.log 2>&1
echo "--- 巡逻尾部 ---"
tail -8 /tmp/patrol2.log

echo "=== 3) 存图 lab_v2 ==="
sleep 3
pkill -f patrol.py 2>/dev/null; sleep 1
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab 2>&1 | tail -1
cp /home/<user>/lab.pgm /home/<user>/lab.yaml ~/ranger_ws/src/ranger_mini_v3_nav2/maps/

echo "=== 4) 东墙验证 ==="
python3 - <<'EOF'
with open('/home/<user>/lab.pgm','rb') as f:
    dims=f.readline()
    while dims.startswith(b'#'): dims=f.readline()
    w,h=(int(v) for v in dims.split()); f.readline()
    data=f.read()
origin_x=1.26
east=[(origin_x+c*0.05, r) for r in range(h) for c in range(w)
      if data[r*w+c]==0 and origin_x+c*0.05>=10.9]
rows=sorted(r for _,r in east)
print(f'图幅: {w}x{h} → 右边界 x={origin_x+w*0.05:.2f}m')
print(f'东侧带占用格: {len(east)} 个（v1 只有 1 个）')
if east:
    print(f'纵向跨度: {(rows[-1]-rows[0])*0.05:.1f}m（东墙 4m+ 为合格）')
EOF
ls -la ~/ranger_ws/src/ranger_mini_v3_nav2/maps/ | grep lab
echo "=== MAPPING3_DONE ==="
