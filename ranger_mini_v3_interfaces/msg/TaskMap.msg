# S1 输出 → S2 输入：作业任务地图。
# 现阶段钢筋笼只当"目的地"处理：destination 给出位置，nodes 可为空；
# 笼体相对位姿/节点级信息就绪后，把 frame_id 换成笼体系、填 nodes 即可，接口不变。
std_msgs/Header header                  # frame_id = 本消息全部几何量所在坐标系（现阶段 "map"）
string map_id
geometry_msgs/Pose destination          # 目的地中心位姿（朝向 = 笼体 +X 方向；无意义时用单位四元数）
geometry_msgs/Vector3 extent            # 目的地包围盒 (x, y, z)，米；全 0 = 点目的地
float32 pitch_x                         # 钢筋间距 x，米；未知 = 0
float32 pitch_y                         # 钢筋间距 y，米；未知 = 0
RebarNode[] nodes                       # 为空时 S2 以 destination 位置作为唯一目标点
