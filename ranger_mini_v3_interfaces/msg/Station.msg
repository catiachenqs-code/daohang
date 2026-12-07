# 一个停靠站位。位姿坐标系取各自 header.frame_id（与 TaskMap 一致）。
uint32 id
geometry_msgs/PoseStamped nominal_pose  # 名义停靠位姿（base_link 目标位姿）
float32 tol_xy                          # 位置容差，米（进入容差域才算停靠成功）
float32 tol_yaw                         # 朝向容差，弧度
geometry_msgs/PoseStamped staging_pose  # 预备位姿：Nav2 先到这里，再精对准（nominal 后退一段、朝向同 nominal）
uint32[] node_ids                       # 本站负责的节点 id；TaskMap.nodes 为空时留空
float32 utility                         # 规划器给出的效用值（越大越好，仅供对比/日志）
float32 coverage                        # 本站覆盖的目标占比 0..1
