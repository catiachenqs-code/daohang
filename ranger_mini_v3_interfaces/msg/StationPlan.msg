# S2 输出 → S3 输入：有序站位计划。
std_msgs/Header header
string map_id
Station[] stations                      # 按访问顺序排列
uint32[] uncovered_node_ids             # 没有任何候选站能覆盖的节点 id
float32 total_travel_m                  # 估计总行程（直线距离之和，米）
float32 coverage                        # 总覆盖率 0..1
string strategy                         # 规划策略名，例如 "greedy+tsp"
