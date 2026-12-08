# 支撑结构外廓先验（可选，latched）：声明支撑结构相对目标中心的几何外廓
#
# 用途：平放目标（网片/台面）躺在支撑结构（角墩/台车腿/悬挑梁）上时，深度相机视点
# 低于目标表面，高度带内的点绝大多数是支撑结构的竖直面。感知侧据此把"竖直面位置"
# 反推回目标中心，替代会被支撑结构撑大的包围盒中点。
#
# 几何模型：目标系下**同心双矩形面框**（环形实体）。
#   - 外框面位于 ±outer_half，外法向朝外；
#   - 内框面位于 ±inner_half，外法向朝中心（单框场景 inner_half = 0，只声明外框面）。
# 未声明支撑的任务不发布本话题，感知侧 100% 走原有拟合路径（完全向后兼容）。
std_msgs/Header header                  # 与 TargetPrior 同一坐标系（通常 "map" 或 "odom"）
string target_id                        # 与 TargetPrior.target_id 对应

bool enabled                           # false 表示显式关闭支撑路径（回退原拟合）

float32 outer_half_x                   # 外框半尺寸（目标系 X），米
float32 outer_half_y                   # 外框半尺寸（目标系 Y），米
float32 inner_half_x                   # 内框半尺寸（目标系 X），米；单框场景填 0
float32 inner_half_y                   # 内框半尺寸（目标系 Y），米；单框场景填 0
