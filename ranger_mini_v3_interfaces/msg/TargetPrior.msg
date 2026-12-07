# 目标先验消息（由任务文件给出，供 L2 targetperception 裁剪、拟合与尺寸校验）
std_msgs/Header header                  # rough_pose 所在坐标系（通常 "map" 或 "odom"）
string target_id

uint8 TYPE_VERTICAL=0                   # 竖放目标（投影拟合直线段）
uint8 TYPE_FLAT=1                       # 平放目标（投影拟合矩形：网面边缘或角墩）
uint8 target_type

geometry_msgs/Pose rough_pose           # 粗略中心位姿（用于 ROI 裁剪与对称朝向消歧）
geometry_msgs/Vector3 size              # 先验外包尺寸 (x=长, y=宽/厚, z=高或顶面高)，米
float32 z_min                           # 点云裁剪最低高度（相对地面 z=0），米
float32 z_max                           # 点云裁剪最高高度（相对地面 z=0），米
