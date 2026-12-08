"""候选站位采样：围绕目标点的"距离 × 方位角"网格。

每生成一个候选站位，车头朝向该目标（可加固定 yaw 偏置），并依次过滤：
1) 臂可达（ReachModel）；
2) 站位处 footprint 自由；
3) 预备位姿（沿车头反方向后退 staging_offset）footprint 自由。
无占据栅格时第 2、3 步视为全自由。
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

from .geometry import (Pose2D, back_off, normalize_angle, obb_overlaps,
                       point_to_obb_distance)
from .reach import ReachModel


@dataclass(frozen=True)
class Target:
    """一个作业目标点；node_id 用于回填 Station.node_ids。"""

    node_id: int
    x: float
    y: float
    z: float = 0.0

    @property
    def xyz(self):
        return (self.x, self.y, self.z)


@dataclass(frozen=True)
class Candidate:
    """一个候选站位（base_link 目标位姿）及其代价信息。"""

    x: float
    y: float
    yaw: float
    target_node_id: int
    distance: float          # base_link 到目标点的水平距离（采样距离，非臂距）
    bearing: float           # 目标点 -> 站位的方位角（弧度）
    reach_margin: float      # 臂可达余量，米
    obstacle_penalty: float  # 0..1，越大越贴近障碍

    @property
    def pose(self):
        return Pose2D(self.x, self.y, self.yaw)


@dataclass(frozen=True)
class CandidateParams:
    """候选采样参数。物理量默认值均为假设值，见 config/stationplan.yaml。"""

    distances: Tuple[float, ...] = (0.70, 0.90, 1.10)
    bearing_start_deg: float = -180.0
    bearing_end_deg: float = 180.0
    bearing_step_deg: float = 30.0
    yaw_bias_deg: float = 0.0
    staging_offset: float = 0.60
    half_length: float = 0.40
    half_width: float = 0.35
    safe_clearance: float = 0.50
    # 车体矩形（外扩该余量）不得罩住任何目标节点。节点属于钢筋网/笼，
    # 底盘不能压上去；不区分节点高度（竖直网与笼底通常落地，保守处理）。
    # 【假设值】None 以外的负数无意义，0 = 只要求节点不在车体矩形内。
    target_keepout_margin: float = 0.10
    # 目标外包络禁入区（针对平放网片等悬空目标，在 extent 外扩该安全间隙）。【假设值】
    target_box_clearance: float = 0.12
    # 原地旋转安全包络：对接精对准阶段车体可能原地转向，而碰撞监控的停车多边形
    # （PolygonStop）比 footprint 更大且随朝向扫出一整个外接圆。若站位离障碍物
    # 物理外廓小于该外接圆半径，机器人会在精对准途中被持续 PolygonStop 卡死。
    # 该半径应 >= 碰撞监控停车多边形的外接圆半径；0 = 关闭该检查（退回旧行为）。
    rotation_clearance_radius: float = 0.0
    # 在 rotation_clearance_radius 之上再加的安全裕量，米。
    rotation_clearance_margin: float = 0.0
    # ── 占据栅格上的旋转安全包络（派工单 #14 第 2 项）────────────────────────
    # 目标物理外廓是精确几何，可以直接按 rotation_clearance_radius + margin 度量；
    # 占据栅格是**建图时刻的观测**，与真实世界存在误差（实测 lab.pgm 的隔断墙
    # 北端比世界墙短 10 cm），因此栅格侧要额外加一份地图误差裕量。
    rotation_grid_margin_m: float = 0.0
    # 栅格旋转包络的强制范围：
    #   "off"          = 不做栅格旋转包络（退回旧行为，仅按朝向矩形 footprint 判空闲）
    #   "all"          = 站位与预备位姿都强制（全站位强制）
    #   "staging_only" = 仅预备位姿强制
    #   "layered"      = 分层裕量：站位按 need，预备位姿按 need + rotation_grid_margin_m
    rotation_grid_mode: str = "off"

    def __post_init__(self):
        if self.target_keepout_margin < 0.0:
            raise ValueError("target_keepout_margin 不能为负")
        if self.target_box_clearance < 0.0:
            raise ValueError("target_box_clearance 不能为负")
        if self.rotation_clearance_radius < 0.0:
            raise ValueError("rotation_clearance_radius 不能为负")
        if self.rotation_clearance_margin < 0.0:
            raise ValueError("rotation_clearance_margin 不能为负")
        if self.rotation_grid_margin_m < 0.0:
            raise ValueError("rotation_grid_margin_m 不能为负")
        if self.rotation_grid_mode not in ("off", "all", "staging_only", "layered"):
            raise ValueError(
                "rotation_grid_mode 必须是 off/all/staging_only/layered 之一，"
                "实际为 %r" % (self.rotation_grid_mode,))
        if not self.distances:
            raise ValueError("candidate_distances 不能为空")
        if any(d <= 0.0 for d in self.distances):
            raise ValueError("候选距离必须为正")
        if self.bearing_step_deg <= 0.0:
            raise ValueError("bearing_step_deg 必须为正")
        if self.bearing_end_deg <= self.bearing_start_deg:
            raise ValueError("bearing_end_deg 必须大于 bearing_start_deg")
        if self.staging_offset < 0.0:
            raise ValueError("staging_offset 不能为负")
        if self.safe_clearance <= 0.0:
            raise ValueError("safe_clearance 必须为正")

    def bearings(self):
        """返回 [start, end) 内的方位角（弧度）列表。"""
        start = math.radians(self.bearing_start_deg)
        end = math.radians(self.bearing_end_deg)
        step = math.radians(self.bearing_step_deg)
        count = int(math.floor((end - start) / step + 1e-9))
        return [start + i * step for i in range(count)]


def _covers_any_target(pose, targets, params):
    """车体矩形（外扩 target_keepout_margin）是否罩住任一目标的水平位置。"""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    half_l = params.half_length + params.target_keepout_margin
    half_w = params.half_width + params.target_keepout_margin
    for t in targets:
        dx, dy = t.x - pose.x, t.y - pose.y
        along = c * dx + s * dy        # 车头方向
        across = -s * dx + c * dy      # 车体左侧方向
        if abs(along) <= half_l and abs(across) <= half_w:
            return True
    return False


def _rotation_sweep_violates(pose, targets, keepout_box, need):
    """原地旋转外接圆（半径 need）是否扫进禁入区或任一目标节点。

    站位/预备位姿的车体朝向可能原地改变（对接精对准），因此按**外接圆**而不是
    某个朝向下的矩形来判定，保证 360° 原地旋转都不触碰障碍物物理外廓。
    """
    if keepout_box is not None:
        bpose, bhl, bhw = keepout_box
        if point_to_obb_distance(pose.x, pose.y, bpose, bhl, bhw) < need:
            return True
    for t in targets:
        if math.hypot(t.x - pose.x, t.y - pose.y) < need:
            return True
    return False


def _grid_rotation_violates(occupancy, pose, need, grid_margin, mode, is_staging):
    """占据栅格上的原地旋转包络：圆内不允许有占据/未知格。

    ``mode`` 决定强制范围（见 :class:`CandidateParams`）：``off`` 不查；
    ``all`` 站位与预备位都查；``staging_only`` 只查预备位；``layered`` 站位按
    ``need``、预备位按 ``need + grid_margin``（分层裕量）。
    """
    if mode == "off" or occupancy is None:
        return False
    if mode == "staging_only" and not is_staging:
        return False
    if mode == "all" and not is_staging:
        radius = need + grid_margin
    elif mode == "layered" and not is_staging:
        radius = need
    else:
        radius = need + grid_margin
    if radius <= 0.0:
        return False
    checker = getattr(occupancy, "is_free_disc", None)
    if checker is None:
        # 传入的是只实现了 footprint/clearance 的旧栅格适配器：宁可漏判也不假装安全，
        # 交由调用方按需升级适配器。
        return False
    return not checker(pose.x, pose.y, radius)


def generate_candidates(targets, reach_model: ReachModel,
                        params: CandidateParams,
                        occupancy: Optional[object] = None,
                        target_obb: Optional[Tuple[Pose2D, float, float]] = None,
                        support_outer_half: Optional[Tuple[float, float]] = None):
    """围绕每个目标采样并过滤候选站位，返回列表（顺序确定）。

    ``target_obb`` 可选为 ``(box_pose, half_x, half_y)``，用于描述目标外轮廓禁入区，
    防止机械臂或车体撞到悬空平放网片边缘。
    ``support_outer_half`` 可选为支撑结构外廓半尺寸 ``(hx, hy)``：任务 extent 只写了
    网片本体时，物理障碍外廓取 ``max(extent/2, support_outer_half)``，避免旋转包络
    按偏小的外廓度量而放出贴角墩的站位。
    """
    yaw_bias = math.radians(params.yaw_bias_deg)
    targets = tuple(targets)
    result = []
    keepout_box = None
    outline_box = None
    if target_obb is not None:
        box_pose, box_hx, box_hy = target_obb
        if box_hx > 0.0 or box_hy > 0.0:
            # 物理外廓（extent 原值）：原地旋转外接圆按它度量，
            # 避免把 target_box_clearance 再叠一次导致过度约束。
            sup_hx = float(support_outer_half[0]) if support_outer_half else 0.0
            sup_hy = float(support_outer_half[1]) if support_outer_half else 0.0
            outline_box = (box_pose,
                           max(float(box_hx), sup_hx),
                           max(float(box_hy), sup_hy))
            keepout_box = (
                box_pose,
                float(box_hx) + params.target_box_clearance,
                float(box_hy) + params.target_box_clearance,
            )

    for target in targets:
        for distance in params.distances:
            for bearing in params.bearings():
                x = target.x + distance * math.cos(bearing)
                y = target.y + distance * math.sin(bearing)
                # 车头朝向目标：目标在 bearing 反方向。
                yaw = normalize_angle(bearing + math.pi + yaw_bias)
                pose = Pose2D(x, y, yaw)

                reach = reach_model.check(pose, target.xyz)
                if not reach.reachable:
                    continue

                # 站位与预备位姿的车体都不能压在任何节点上
                staging_pose = back_off(pose, params.staging_offset)
                if (_covers_any_target(pose, targets, params)
                        or _covers_any_target(staging_pose, targets, params)):
                    continue

                if keepout_box is not None:
                    bpose, bhl, bhw = keepout_box
                    if (obb_overlaps(pose, params.half_length, params.half_width,
                                     bpose, bhl, bhw)
                            or obb_overlaps(staging_pose, params.half_length,
                                            params.half_width, bpose, bhl, bhw)):
                        continue

                # 原地旋转安全包络：站位与预备位姿都必须让外接圆避开目标物理外廓/节点。
                rotation_need = (float(params.rotation_clearance_radius)
                                 + float(params.rotation_clearance_margin))
                if rotation_need > 0.0 and (
                        _rotation_sweep_violates(pose, targets, outline_box,
                                                 rotation_need)
                        or _rotation_sweep_violates(staging_pose, targets,
                                                    outline_box, rotation_need)):
                    continue

                if occupancy is not None:
                    if not occupancy.is_free_footprint(
                            x, y, yaw, params.half_length, params.half_width):
                        continue
                    staging = back_off(pose, params.staging_offset)
                    if not occupancy.is_free_footprint(
                            staging.x, staging.y, staging.yaw,
                            params.half_length, params.half_width):
                        continue
                    # 占据栅格上的任意朝向安全包络（#14 第 2 项）：隔断墙这类
                    # "footprint 空闲但原地转向会被 PolygonStop 卡死"的站位在此被剔除。
                    if _grid_rotation_violates(
                            occupancy, pose, rotation_need,
                            float(params.rotation_grid_margin_m),
                            params.rotation_grid_mode, is_staging=False):
                        continue
                    if _grid_rotation_violates(
                            occupancy, staging, rotation_need,
                            float(params.rotation_grid_margin_m),
                            params.rotation_grid_mode, is_staging=True):
                        continue
                    clearance = occupancy.clearance(
                        x, y, params.safe_clearance)
                    penalty = max(
                        0.0, (params.safe_clearance - clearance)
                        / params.safe_clearance)
                else:
                    penalty = 0.0

                result.append(Candidate(
                    x=x, y=y, yaw=yaw,
                    target_node_id=target.node_id,
                    distance=distance,
                    bearing=bearing,
                    reach_margin=reach.margin,
                    obstacle_penalty=penalty,
                ))
    return result
