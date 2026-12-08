#!/usr/bin/env bash
# 追加 #12（路线 1 + reach_margin_m 收口）事件到 AIMemory/work.log（单事件原子追加）。
set -u
D=/mnt/d/导航
L="$D/AIMemory/work.log"
TS="$(date '+%Y-%m-%d %H:%M')"

cat >> "$L" <<EOF

### $TS | doubao-exec-p0 | FILES_CREATED
- D:\\导航\\ranger_mini_v3_stationplan\\test\\test_rotation_clearance.py（13 项旋转安全包络单测 + 跨包守卫）
- D:\\导航\\ranger_mini_v3_stationplan\\test\\test_reach_margin.py（臂可达优先余量 13 项单测，含目标级回退）
- D:\\导航\\scripts\\p12_station_precheck.py（离线排站预检：三场景 OFF/ON 对照）
- D:\\导航\\scripts\\p12_case1_run.sh、scripts\\p12b_case1_run.sh（case_1 单跑包装）
- D:\\导航\\scripts\\_sim_plan_arm.py、scripts\\_sweep_margin.py（排站+机械臂可达+补站离线仿真与余量扫描，yaml 注释引用）
- D:\\导航\\AIMemory\\m2_runs\\m2_1_p12（补站候选为空的证据轮）、m2_1_p12b（达标轮）、p12b_case1_run.log
- 已删除临时探针：scripts/_diag_node2.py、_diag_m22.py、_dump_case.py、_show_sweep.py

### $TS | doubao-exec-p0 | FILES_MODIFIED
- ranger_mini_v3_stationplan/ranger_mini_v3_stationplan/geometry.py：新增 point_to_obb_distance()
- ranger_mini_v3_stationplan/ranger_mini_v3_stationplan/candidates.py：CandidateParams 新增 rotation_clearance_radius/margin
  + _rotation_sweep_violates()（按物理外廓 extent 度量，不叠 target_box_clearance）
- ranger_mini_v3_stationplan/ranger_mini_v3_stationplan/planner.py：PlanParams 新增 reach_margin_m；
  build_coverage 返回 (matrix, required)，按**目标级**优先余量 + 无余量目标回退
- ranger_mini_v3_stationplan/ranger_mini_v3_stationplan/config.py：新增 rotation_clearance_radius 0.6124 /
  rotation_clearance_margin 0.04 / reach_margin_m 0.05
- ranger_mini_v3_stationplan/config/stationplan.yaml：同步三键 + 注释
- ranger_mini_v3_stationplan/test/test_planner.py、test_target_frame_and_keepout.py：适配 build_coverage 新签名与余量语义
- ranger_mini_v3_mission/config/target_flat_task.yaml：extent 0.58 -> 0.72（物理外廓含角墩 ±0.36）

### $TS | doubao-exec-p0 | WORK_END
Task: 派工单 #12（路线 1：stationplan 旋转安全包络 + 臂可达优先余量收口 + case_1 定向复测）
Status: **complete** —— case_1 全项达标，M2-1 收官。
- 源头核查（派工单第 1 条）：target_flat_task.yaml 无禁入区字段、TaskMap.msg 也无 keepout 字段；
  stationplan 禁入区 = extent/2 + target_box_clearance(0.12)，且只按站位朝向做静态矩形检查
  （footprint 0.40x0.35 < PolygonStop 0.48x0.38），**完全没有原地旋转包络检查** → 两者皆有。
- 落地：旋转安全包络（外接圆 0.6124 + 裕量 0.04 = 0.6524 m，按物理外廓度量）；extent 改物理外廓 0.72。
- 补站失败根因（m2_1_p12）：节点 2 在 lab 静态图下**只有** d=1.10/方位+60° 一个可行站位
  （正是 #11 被 PolygonStop 卡死那个，0.5674 m），其余被 keepout_static/rotation/occupancy 否决 → ok=0。
  进一步离线实锤：现状排站对节点 2/4 只有约 1 cm 臂可达余量（r=1.140/1.135 vs r_max 1.15），
  实测锚点误差 0.03~0.055 m 即把节点推出可达域 → 触发补站 → 补站候选为空。
- 收口项（超出 #12 原文、但为达成 4/4 所必需）：新增 reach_margin_m=0.05 **目标级优先余量**
  （有余量候选的目标要求余量；该目标排不出有余量站位时回退贴边，保证覆盖率不掉）。
  离线扫描：m=0 时锚点误差 0.03/0.05/0.08 m 仅 7/8、5/8、5/8 方向 4/4；m=0.05 时全部 8/8；
  M2-2 覆盖率保持 1.000（硬余量会把它压到 0.781，故采用目标级回退）、M2-3 1.000。
- 门禁：五包单测 54/103/93/68/8 全绿零跳过；参数审计 0；受保护包指纹 ddbf574aaccc / 16 未变。
- 离线预检（scripts/p12_station_precheck.py）：PASS —— 三场景站位/候选到物理外廓最小距离
  M2-1 0.6661 / M2-2 0.6526 / M2-3 0.7361（均 >= 0.65 m），覆盖率均 1.0。
- case_1 定向复测（m2_1_p12b，独立 Gazebo 会话，rc=0，0 Traceback）：
  感知锁定 err_pos 0.0009 m / yaw 0.5°；stations_planned=2 / succeeded=2；plan_coverage 1.0；
  replan_count=0；true_reach 4/4；truth_anchor_err_pos 0.0346 / 0.0262（<= 0.08）；
  四笔账：站1 truth 0.0346 = 控制残差 0.0339 + 锁定偏差 0.0087 + odom 0.0000（残差 0.0251）；
          站2 truth 0.0262 = 控制残差 0.0219 + 锁定偏差 0.0009 + odom 0.0000（残差 0.0111）。
- 约束遵守：未触碰受保护包；未针对单场景写死坐标；M2-2~M2-4 仍待总调度放行。
EOF
echo "appended $TS"
