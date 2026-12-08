"""参数默认值与映射解析（节点与 CLI 共用）。

所有物理量默认值都是**假设值，待上游核对/实测**，尤其是：
- CR7 环形可达域 r_min/r_max/z_min/z_max（厂商标称臂展 988 mm，
  仿真 URDF 采样 TCP 水平最大约 1.5 m，两者不一致）；
- 候选距离环、staging 后退距离、容差、效用权重。
通过 config/stationplan.yaml 覆盖，不要把这里的数当事实。
"""
from .candidates import CandidateParams
from .planner import PlanParams
from .reach import AnnulusReachModel

# ROS 参数名 -> 默认值。节点逐个 declare，CLI 从 yaml 同名键读取。
PARAM_DEFAULTS = {
    "costmap_topic": "",
    # 静态地图 yaml（map_server 风格）。非空时启动即加载，作为规划用栅格；
    # costmap_topic 有数据时以实时栅格为准。空字符串 = 不加载。
    # 可选订阅支撑外廓先验（latched，与目标感知同一话题）；空字符串 = 不订阅。
    # 订阅后物理障碍外廓取 max(extent/2, support.outer_half)，用于原地旋转安全包络。
    "support_prior_topic": "/target_support_prior",
    "map_yaml": "",
    "map_frame": "map",
    "tf_timeout_s": 0.20,
    # 臂基座相对 base_link，来自 ranger_mini_v3_with_arm.xacro 的
    # arm_base_joint origin=(0.25, 0, 0)
    "arm_offset_x": 0.25,
    "arm_offset_y": 0.0,
    "arm_offset_z": 0.0,
    # 推算假设值：厂家标称法兰臂展 988 mm + 绑扎枪约 0.2~0.3 m -> 到枪尖约 1.2~1.5 m，取留余量 1.15 m
    "reach_r_min": 0.40,
    "reach_r_max": 1.15,
    "reach_z_min": -0.20,
    "reach_z_max": 1.30,
    # 臂可达**优先余量**：规划时每个节点都要求站位留出该余量（r ∈
    # [r_min+m, r_max-m]）；只有当某个节点无论如何都排不出有余量站位时，
    # 才对该节点退回贴边可达（目标级回退），保证覆盖率不掉。
    # 实测对接锚点误差 0.03~0.055 m：若按 r_max 贴边排站（余量约 1 cm），
    # 到位后节点会掉出可达域 → 机械臂报够不着 → 触发补站，而补站候选常被
    # 旋转安全包络 / 占据栅格否决。0 = 关闭（全部贴边可达）。
    "reach_margin_m": 0.05,
    # 候选采样：距离环（base_link 到目标点）与方位角网格
    "candidate_distances": [0.70, 0.85, 0.95, 1.10],
    "bearing_start_deg": -180.0,
    "bearing_end_deg": 180.0,
    "bearing_step_deg": 30.0,
    "candidate_yaw_bias_deg": 0.0,
    # 底盘 footprint 半长/半宽，来自 nav2_params.yaml
    "footprint_half_length": 0.40,
    "footprint_half_width": 0.35,
    # 假设值：车体矩形外扩该余量后不得罩住任何目标节点
    "target_keepout_margin": 0.10,
    # 假设值：目标外轮廓（extent）外扩安全间隙作禁入区
    "target_box_clearance": 0.12,
    # 原地旋转安全包络：对接精对准可能原地转向，碰撞监控停车多边形
    # （PolygonStop: x∈[-0.45,0.48], y∈[-0.38,0.38]）的外接圆半径
    # = hypot(0.48, 0.38) = 0.6124 m。站位到障碍物物理外廓的最小距离必须
    # 大于该半径 + 裕量，否则原地转向会被持续 PolygonStop 卡死。
    "rotation_clearance_radius": 0.6124,
    "rotation_clearance_margin": 0.04,
    # 占据栅格上的原地旋转安全包络（派工单 #14 第 2 项）：
    # 栅格是建图时刻的观测，与真实世界有误差（实测 lab.pgm 隔断墙北端比世界墙
    # 短 10 cm），因此在 rotation_clearance_radius + margin 之外再加地图误差裕量。
    "rotation_grid_margin_m": 0.10,
    # 强制范围：off / all（全站位强制）/ staging_only（仅预备位）/ layered（分层裕量）
    # 默认 staging_only：总调度 2026-12-08 拍板（派工单 #15）。离线预检四档对照见
    # AIMemory/p14_station_precheck.log：off 会放出墙距 0.48-0.57 m 的位姿（PolygonStop 停障），
    # all 会把 M2-1/M2-3/M2-4 覆盖率打到 0.750、M2-2 打到 0.875；
    # staging_only 是唯一"五场景覆盖率全 1.000 且墙距全 >= 0.861 m"的档位。
    "rotation_grid_mode": "staging_only",
    # 假设值
    "staging_offset": 0.60,
    "tol_xy": 0.08,
    "tol_yaw": 0.087266,
    "tol_from_reach_margin": False,
    "tol_margin_ratio": 0.50,
    "tol_xy_min": 0.02,
    "tol_yaw_min": 0.03,
    "lambda_travel": 0.30,
    "mu_obstacle": 1.00,
    "safe_clearance": 0.50,
    # 栅格语义
    "unknown_as_occupied": True,
    "occupied_threshold": 50,
}


def _get(mapping, key):
    return mapping.get(key, PARAM_DEFAULTS[key])


def params_from_mapping(mapping):
    """扁平参数映射 -> (AnnulusReachModel, PlanParams)。"""
    candidate = CandidateParams(
        distances=tuple(float(d) for d in _get(mapping, "candidate_distances")),
        bearing_start_deg=float(_get(mapping, "bearing_start_deg")),
        bearing_end_deg=float(_get(mapping, "bearing_end_deg")),
        bearing_step_deg=float(_get(mapping, "bearing_step_deg")),
        yaw_bias_deg=float(_get(mapping, "candidate_yaw_bias_deg")),
        staging_offset=float(_get(mapping, "staging_offset")),
        half_length=float(_get(mapping, "footprint_half_length")),
        half_width=float(_get(mapping, "footprint_half_width")),
        safe_clearance=float(_get(mapping, "safe_clearance")),
        target_keepout_margin=float(_get(mapping, "target_keepout_margin")),
        target_box_clearance=float(_get(mapping, "target_box_clearance")),
        rotation_clearance_radius=float(
            _get(mapping, "rotation_clearance_radius")),
        rotation_clearance_margin=float(
            _get(mapping, "rotation_clearance_margin")),
        rotation_grid_margin_m=float(_get(mapping, "rotation_grid_margin_m")),
        rotation_grid_mode=str(_get(mapping, "rotation_grid_mode")).strip(),
    )
    reach = AnnulusReachModel(
        r_min=float(_get(mapping, "reach_r_min")),
        r_max=float(_get(mapping, "reach_r_max")),
        z_min=float(_get(mapping, "reach_z_min")),
        z_max=float(_get(mapping, "reach_z_max")),
        arm_offset_x=float(_get(mapping, "arm_offset_x")),
        arm_offset_y=float(_get(mapping, "arm_offset_y")),
        arm_offset_z=float(_get(mapping, "arm_offset_z")),
    )
    reach_margin = float(_get(mapping, "reach_margin_m"))
    if reach_margin < 0.0:
        raise ValueError("reach_margin_m 不能为负")
    params = PlanParams(
        candidate=candidate,
        tol_xy=float(_get(mapping, "tol_xy")),
        tol_yaw=float(_get(mapping, "tol_yaw")),
        lambda_travel=float(_get(mapping, "lambda_travel")),
        mu_obstacle=float(_get(mapping, "mu_obstacle")),
        tol_from_reach_margin=bool(_get(mapping, "tol_from_reach_margin")),
        tol_margin_ratio=float(_get(mapping, "tol_margin_ratio")),
        tol_xy_min=float(_get(mapping, "tol_xy_min")),
        tol_yaw_min=float(_get(mapping, "tol_yaw_min")),
        reach_margin_m=reach_margin,
    )
    return reach, params
