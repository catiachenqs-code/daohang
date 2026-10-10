#!/bin/bash
# Nav2 首跑测试：初值 → 定位验证 → 目标点 → 到点验收
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

echo "=== 1) 导航节点清点 ==="
timeout 10 ros2 node list 2>/dev/null | grep -E "amcl|bt_navigator|controller_server|planner_server|behavior_server|map_server|cmd_vel_to_joints" | head -10

echo ""
echo "=== 2) 真值位姿 → AMCL 初值 ==="
python3 - <<'EOF'
import math, rclpy, time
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
end = time.time() + 8
while time.time() < end and 'x' not in gt:
    rclpy.spin_once(n, timeout_sec=0.2)
if 'x' not in gt:
    print('GT_FAIL')
    rclpy.shutdown(); raise SystemExit(1)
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

sleep 5
echo ""
echo "=== 3) /amcl_pose 在出吗 ==="
timeout 12 ros2 topic hz /amcl_pose --window 3 2>&1 | head -1

echo ""
echo "=== 4) 发目标 (6.5, 3.4)——穿门洞到东区 ==="
python3 - <<'EOF' > /tmp/goal_result.txt
import math, rclpy, time
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

rclpy.init()
n = rclpy.create_node('goal_sender')
ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
if not ac.wait_for_server(timeout_sec=15.0):
    print('NO_ACTION_SERVER'); raise SystemExit(1)
g = NavigateToPose.Goal()
g.pose = PoseStamped()
g.pose.header.frame_id = 'map'
g.pose.header.stamp = n.get_clock().now().to_msg()
g.pose.pose.position.x = 6.5
g.pose.pose.position.y = 3.4
g.pose.pose.orientation.w = 1.0
fut = ac.send_goal_async(g)
rclpy.spin_until_future_complete(n, fut, timeout_sec=15.0)
handle = fut.result()
print('ACCEPTED' if handle.accepted else 'REJECTED')
if handle.accepted:
    rf = handle.get_result_async()
    rclpy.spin_until_future_complete(n, rf, timeout_sec=240.0)
    st = rf.result().status
    print('RESULT_STATUS', st, '(4=SUCCEEDED)')
rclpy.shutdown()
EOF
cat /tmp/goal_result.txt

echo ""
echo "=== 5) 机器人最终真值位置 ==="
timeout 8 ros2 topic echo /ground_truth/odom --once 2>/dev/null | grep -A3 "position:" | head -4
echo "NAV_TEST_DONE"
