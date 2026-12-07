# S3 输出：一次停靠的结果。
# anchor_err_* 是对接器自身估计器给出的误差（相对 nominal_pose）；
# 评测用的真值误差由 eval 侧用仿真真值独立计算，不用这里的数。
std_msgs/Header header
uint32 station_id
bool success                            # 进入容差域并通过保持校验
geometry_msgs/PoseStamped final_pose    # 结束时底座位姿估计（与 nominal_pose 同坐标系）
float32 anchor_err_pos                  # 米
float32 anchor_err_yaw                  # 弧度，取绝对值

uint8 FAIL_NONE=0
uint8 FAIL_TIMEOUT=1
uint8 FAIL_TARGET_LOST=2                # 位姿估计源丢失
uint8 FAIL_OUT_OF_TOLERANCE=3           # 收敛了但没进容差域
uint8 FAIL_COLLISION=4
uint8 FAIL_ABORTED=5                    # 被外部取消
uint8 FAIL_STAGING=6                    # Nav2 到预备位姿失败
uint8 FAIL_INVALID_GOAL=7
uint8 failure_reason

float32 duration_s
string detail                           # 人读的补充说明，可空
