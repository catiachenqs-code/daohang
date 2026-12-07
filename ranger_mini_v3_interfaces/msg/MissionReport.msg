# 一次任务（TaskMap → StationPlan → 逐站停靠）的汇总，供 eval 与日志使用。
std_msgs/Header header
string map_id
bool completed                          # 所有站都已尝试（不代表全成功）
uint32 stations_planned
uint32 stations_succeeded
float32 plan_coverage                   # S2 给出的计划覆盖率
float32 total_duration_s
DockingResult[] results
