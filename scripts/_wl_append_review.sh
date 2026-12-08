#!/usr/bin/env bash
# 追加"审查补丁落地 + case_1 回归"事件到 AIMemory/work.log（单事件原子追加）。
set -u
D=/mnt/d/导航
L="$D/AIMemory/work.log"
TS="$(date '+%Y-%m-%d %H:%M')"

cat >> "$L" <<EOF

### $TS | doubao-exec-p0 | FILES_CREATED
- D:\\导航\\ranger_mini_v3_stationplan\\test\\test_support_prior.py（支撑外廓并入旋转包络 8 项）
- D:\\导航\\ranger_mini_v3_targetperception\\test\\test_node_guards.py（node.py 结构性守卫 5 项）
- D:\\导航\\scripts\\p12c_case1_run.sh（审查补丁落地后的 case_1 回归包装）
- D:\\导航\\AIMemory\\m2_runs\\m2_1_p12c、p12c_case1_run.log（回归产物）

### $TS | doubao-exec-p0 | FILES_MODIFIED
- ranger_mini_v3_targetperception/ranger_mini_v3_targetperception/node.py：
  低速门控前移到解包与 _push_cloud_frame() 之前（防回退累积帧混入高速帧）；
  _support_target_id 记录归属，_on_prior 换目标时清旧 support；_on_support_prior 校验 target_id；
  _rebuild_tracker 保留 _odom_pose/_last_odom_stamp 并复位 _lock_logged；_on_timer 锁内读写锁定日志状态
- ranger_mini_v3_mission/ranger_mini_v3_mission/mission_manager.py：cancel_sent 单次取消；
  _outcome_from_result 记录 final_pose_frame；_publish_report/_result_msg 用 plan_frame/真实 final_pose 坐标系
- ranger_mini_v3_mission/ranger_mini_v3_mission/mission_logic.py：DockOutcome.final_pose_frame + 报告字段
- ranger_mini_v3_stationplan/{candidates.py,planner.py,node.py,config.py} + config/stationplan.yaml：
  新增 support_prior_topic（latched 订阅 /target_support_prior）与 support_outer_half 透传，
  物理外廓取 max(extent/2, support.outer_half) 参与**既有**旋转安全包络（未引入第二套 rotation_stop_radius）

### $TS | doubao-exec-p0 | WORK_END
Task: 审查补丁（低速门控前移 / 跨目标串扰与竞态 / 取消洪泛 / final_pose 坐标系 / 支撑外廓并入旋转包络）落地 + 回归
Status: **complete**
- 补丁 3 与已落地 #12 的 rotation_clearance_radius/margin（0.6124+0.04=0.6524 m，按物理外廓度量）重叠：
  未新增第二套 rotation_stop_radius，改为把 support_outer_half 并入既有机制（max(extent/2, outer_half)），
  避免双重约束与语义分裂；stationplan 已 exec_depend ranger_mini_v3_interfaces，可直接订阅。
- 门禁：59 / 111 / 93 / 68 / 8 全绿零跳过；参数审计 0；受保护包指纹 ddbf574aaccc / 16 未变。
- case_1 回归（m2_1_p12c，独立会话，rc=0，0 Traceback）：
  感知锁定 0.0029 m / 0.971°；stations 2/2 成功；plan_coverage 1.0；replan_count 0；
  true_reach 4/4；truth_anchor_err_pos 0.0347 / 0.0487（<= 0.08）；final_pose_frame 正确记为 target；
  四笔账：站1 truth 0.0347 = 控制残差 0.0301 + 锁定偏差 0.0067 + odom 0.0000（残差 0.0127）；
          站2 truth 0.0487 = 控制残差 0.0454 + 锁定偏差 0.0028 + odom 0.0000（残差 0.0031）。
- 未处理（审查中优先级/低优先级，留待后续派工）：fitting.py 支撑反推 O(N^2) 与 size_z 校验、
  mission cmd_vel_topic 与方案 B 接线、sim_ext 两处实现细节、SE(2) 工具重复实现、未用消息字段、scripts 归档。
EOF
echo "appended $TS"
