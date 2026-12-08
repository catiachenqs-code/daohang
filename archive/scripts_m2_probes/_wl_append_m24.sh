#!/usr/bin/env bash
# 追加 M2-2 / M2-4a / M2-4b 批次事件到 AIMemory/work.log（单事件原子追加）。
set -u
L=/mnt/d/导航/AIMemory/work.log
TS="$(date '+%Y-%m-%d %H:%M')"

cat >> "$L" <<EOF

### $TS | doubao-exec-p0 | FILES_CREATED
- D:\\导航\\ranger_mini_v3_mission\\config\\target_flat_task_m2_4.yaml
  （派生测试配置：正常先验 +0.30 m x / +15°，口径同 #11 第一段组 2；未改任何既有配置）
- D:\\导航\\scripts\\m2_2_case_run.sh / m2_4a_case_run.sh / m2_4b_case_run.sh（3 组独立会话包装）
- D:\\导航\\scripts\\m2_case_evidence.sh / m2_wall_dist_diag.py / m2_map_wall_check.py /
  m2_stuck_pose_diag.py / m2_world_obstacles.py（只读诊断）
- D:\\导航\\AIMemory\\m2_runs\\m2_2_p1、m2_4a_p1、m2_4b_p1 及对应 *_case_run.log（批次产物）

### $TS | doubao-exec-p0 | WORK_END
Task: 总调度放行执行单｜M2-2 矮台车 + M2-4a 扰动先验（差速）+ M2-4b 全向横移对照
Status: **complete（3 组会话全部 rc=0、0 Traceback；M2-2 与 M2-4 站 1 均未达标）**
- 运行环境：HEAD 7c42133，install 已确认最新（targetperception/stationplan/mission 19:12 构建 > 源码 mtime）；
  每组独立 Gazebo 会话，INIT(2.3,2.4,1.5708)，未改任何源码/参数/受保护包。
- **M2-2（32 节点）**：planned 4 / succeeded 3，但 perception_locked=false、confidence 恒 0、
  relative 窗口内无观测 → 感知对 1.60 m 矮台车**零有效观测**；docking 退化为 src=tf（先验 TF，
  publish_prior_tf_until_locked=true）→ 三站"对接成功"但 truth_pos 0.2041 / 0.1452 / 0.2292 m、
  truth_yaw 0.157/0.137/0.136 rad（全部 > 0.08 m 门限，静默降级）；
  true_reach 20/32=0.625；min_stowed_arm_clearance 0.1065 m；cm_speed_reductions 643；
  站 3 FAIL_STAGING（预备导航超时 120 s，PolygonStop 触发）→ 补站 plan_stations_failed。
- **M2-4a（+0.30 m/+15°，差速）**：感知锁定成功 partial=False span=(0.58,0.58)，
  锁定偏差 0.0046 m / 0.175°；站 0 第一次精对准卡在 0.088-0.091 m 平台（朝向已对准、
  差速无法消横向误差）→ truth 0.0863 超门限 → 重试后 0.0568 通过；
  站 1 FAIL_STAGING（PolygonStop 持续停障 → 120 s 超时 ×2）；true_reach 2/4。
- **M2-4b（同先验，lateral_enabled=true）**：锁定偏差 0.0069 m / 0.501°；
  站 0 **一次通过**（15.2 s，mode=omni，cmd vy≈0.04 m/s），truth 0.0561 m / yaw 0.0099 rad；
  站 1 同样 FAIL_STAGING（第 2 次尝试 Nav2 立即返回状态 6）。
- **共同根因（离线只读几何核算）**：三组都卡在世界坐标约 (5.41-5.50, 2.84-2.87)。
  该处到 wall_partition_south（SDF: x 5.60-5.80 / y 1.30-2.30）仅 0.50-0.57 m，
  小于 PolygonStop 外接圆 0.6124 m；而 lab.pgm 在 x=5.70 处把 y 2.20/2.30 标为 254（空闲）、
  仅 y=2.10 为占据、y<=2.00 为 205（未知→按占据）→ **地图与世界隔断墙北端差 10 cm**，
  且 stationplan 的旋转安全包络只针对目标物理外廓（extent / support_outer_half），
  不对占据栅格做旋转包络检查 → 排出距真实墙 0.50-0.57 m 的站位/预备位。
  M2-2 站 3：站位墙距 0.563/0.547 m、预备位 0.507/0.301 m；M2-4 站 1：真值系预备位 0.568 m。
  对照：p12c 同一预备位 (5.546,2.865) 墙距 0.568 m 却成功，因到达航向 -2.618 rad 时墙落在
  PolygonStop 矩形之外 → 冲突与**朝向相关**，纯距离阈值不足以保证。
- 未处理（按执行单"不要私自调参重试"）：M2-2 感知零观测根因（需离线门禁/诊断，节点对拟合失败无日志）；
  docking 在感知未锁定时的静默先验降级；隔断墙地图-世界不一致与旋转包络未覆盖栅格。
EOF
echo "appended $TS"
