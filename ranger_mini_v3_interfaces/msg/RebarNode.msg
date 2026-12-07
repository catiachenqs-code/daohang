# 单个作业目标节点（一个绑扎点）。几何量所在坐标系 = 所属 TaskMap.header.frame_id。
uint32 id
geometry_msgs/Point position            # 节点中心，米
geometry_msgs/Vector3 approach          # 工具接近方向单位向量（由机器人指向节点）；全 0 = 未指定

uint8 STATE_PENDING=0                   # 待绑
uint8 STATE_TIED=1                      # 已绑
uint8 STATE_OCCLUDED=2                  # 被遮挡，需主动观察
uint8 STATE_UNCERTAIN=3                 # 状态不确定
uint8 state

float32 confidence                      # 0..1
builtin_interfaces/Time last_seen
