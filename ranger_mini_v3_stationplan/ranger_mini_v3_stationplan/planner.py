"""停靠规划核心：覆盖矩阵 + 贪心集合覆盖 + 最近邻/2-opt 站序。

输入 TaskSpec（任务地图）与机器人当前位姿，输出有序 StationPlan 数据。
本模块纯 Python + numpy-free 数据结构，不 import rclpy；ROS 适配在
``node.py`` / ``msg_adapters.py``。

规划流程：
1. ``generate_candidates`` 采样候选站位；
2. 构建"候选 × 目标"覆盖矩阵（臂可达即覆盖）；
3. 贪心选站：效用 = 新覆盖数 - λ·行程 - μ·近障碍惩罚；
4. 最近邻 + 2-opt 排站序，起点为机器人位姿；
5. 生成名义位姿、容差、staging pose 与每站负责节点。
"""
import math
from dataclasses import dataclass, field, replace
from typing import List, Optional, Tuple

from .candidates import CandidateParams, Target, generate_candidates
from .geometry import Pose2D, back_off, planar_distance
from .reach import ReachModel

STRATEGY_NAME = "greedy+tsp"


@dataclass(frozen=True)
class TaskSpec:
    """核心侧的任务地图，由 msg_adapters 从 TaskMap 转换而来。"""

    map_id: str
    frame_id: str
    destination: Tuple[float, float, float]
    nodes: Tuple[Target, ...] = ()
    destination_yaw: float = 0.0
    extent: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class PlanParams:
    """规划参数。tol_*、λ、μ 均为假设值，待实测/评审。"""

    candidate: CandidateParams = field(default_factory=CandidateParams)
    tol_xy: float = 0.05       # 假设值：PlanParams 默认保持 0.05（yaml/config 默认 0.08）
    tol_yaw: float = 0.05      # 假设值：PlanParams 默认保持 0.05（yaml/config 默认 5°）
    lambda_travel: float = 0.30
    mu_obstacle: float = 1.00
    tol_from_reach_margin: bool = False
    tol_margin_ratio: float = 0.50
    tol_xy_min: float = 0.02
    tol_yaw_min: float = 0.03
    # 臂可达优先余量：每个节点都要求站位留出该余量；某节点若排不出有余量
    # 站位，则对该节点退回贴边可达（目标级回退），保证覆盖率不掉。0 = 关闭。
    reach_margin_m: float = 0.0

    def __post_init__(self):
        if self.reach_margin_m < 0.0:
            raise ValueError("reach_margin_m 不能为负")


def derive_station_tolerance(station_pose: Pose2D, covered_targets,
                             reach_model: ReachModel,
                             params: PlanParams) -> Tuple[float, float]:
    """根据机械臂可达余量推出站位容差；关闭开关时直接返回 params.tol_*。"""
    if not params.tol_from_reach_margin or not covered_targets:
        return float(params.tol_xy), float(params.tol_yaw)

    worst_margin = min(
        reach_model.check(station_pose, target.xyz).margin
        for target in covered_targets
    )
    scaled_xy = max(0.0, worst_margin) * float(params.tol_margin_ratio)
    tol_xy = max(float(params.tol_xy_min), min(float(params.tol_xy), scaled_xy))
    # 角度容差按臂末端半径（假设约 1.0 m）将位置余量折算成弧度上限
    scaled_yaw = max(0.0, worst_margin) * float(params.tol_margin_ratio)
    tol_yaw = max(float(params.tol_yaw_min), min(float(params.tol_yaw), scaled_yaw))
    return tol_xy, tol_yaw


def discretize_target_nodes(target_type: str,
                            extent: Tuple[float, float, float],
                            pitch_x: float = 0.15,
                            pitch_y: float = 0.15,
                            z_min: float = 0.05) -> Tuple[Target, ...]:
    """在目标坐标系（原点在目标中心）下把网片外轮廓或网面离散成虚拟节点。

    真实绑扎点由机械臂到位后通过视觉识别，这里只生成用于规划器覆盖与可达校验的代理点。
    """
    ex = float(extent[0])
    ey = float(extent[1])
    ez = float(extent[2])
    if ex <= 0.0:
        raise ValueError("extent[0] 必须为正")

    kind = str(target_type).strip().lower()
    if kind == "vertical":
        nx = max(2, int(math.floor(ex / max(0.05, float(pitch_x)))) + 1)
        nz = max(2, int(math.floor(max(0.05, ez - z_min) / max(0.05, float(pitch_y)))) + 1)
        xs = [-0.5 * ex + i * (ex / (nx - 1)) for i in range(nx)]
        z_hi = max(z_min + 0.05, ez)
        zs = [z_min + j * ((z_hi - z_min) / (nz - 1)) for j in range(nz)]
        nodes = []
        nid = 1
        for zv in zs:
            for xv in xs:
                nodes.append(Target(nid, xv, 0.0, zv))
                nid += 1
        return tuple(nodes)

    if kind == "flat":
        if ey <= 0.0:
            raise ValueError("平放目标 extent[1] 必须为正")
        nx = max(2, int(math.floor(ex / max(0.05, float(pitch_x)))) + 1)
        ny = max(2, int(math.floor(ey / max(0.05, float(pitch_y)))) + 1)
        xs = [-0.5 * ex + i * (ex / (nx - 1)) for i in range(nx)]
        ys = [-0.5 * ey + j * (ey / (ny - 1)) for j in range(ny)]
        nodes = []
        nid = 1
        for yv in ys:
            for xv in xs:
                nodes.append(Target(nid, xv, yv, ez))
                nid += 1
        return tuple(nodes)

    raise ValueError("不支持的 target_type: %r（应为 'vertical' 或 'flat'）" % (target_type,))


@dataclass(frozen=True)
class Station:
    """核心侧的一个站位；坐标与 TaskMap 同系（现阶段 map）。"""

    id: int
    x: float
    y: float
    yaw: float
    tol_xy: float
    tol_yaw: float
    staging_x: float
    staging_y: float
    staging_yaw: float
    node_ids: Tuple[int, ...]
    utility: float
    coverage: float

    @property
    def nominal_pose(self):
        return Pose2D(self.x, self.y, self.yaw)

    @property
    def staging_pose(self):
        return Pose2D(self.staging_x, self.staging_y, self.staging_yaw)


@dataclass
class PlanResult:
    """规划结果；失败时 ok=False 且 message 写明原因，不返回假成功。"""

    ok: bool
    message: str
    map_id: str
    frame_id: str
    stations: List[Station] = field(default_factory=list)
    uncovered_node_ids: List[int] = field(default_factory=list)
    total_travel_m: float = 0.0
    coverage: float = 0.0
    strategy: str = STRATEGY_NAME


def build_coverage(candidates, targets, reach_model: ReachModel,
                   margin: float = 0.0):
    """覆盖矩阵 matrix[i][j]：候选 i 是否覆盖目标 j（臂可达）。

    ``margin`` > 0 时还要求余量 >= margin，余量不足的候选不计入覆盖。但这是
    **目标级**要求：若某个目标在所有候选里的最好余量都达不到 margin（几何上
    排不出有余量站位），该目标退回贴边可达（要求 0），避免覆盖率下降。
    返回 (matrix, required_margins)。
    """
    plain = [[reach_model.check(cand.pose, target.xyz) for target in targets]
             for cand in candidates]
    required = [0.0] * len(targets)
    if margin > 0.0:
        for j in range(len(targets)):
            best = max((row[j].margin for row in plain if row[j].reachable),
                       default=-math.inf)
            required[j] = margin if best >= margin else 0.0
    matrix = [
        [row[j].reachable and row[j].margin >= required[j] - 1e-9
         for j in range(len(targets))]
        for row in plain
    ]
    return matrix, required


def path_length(start, poses):
    """从 start 依次经过 poses 的直线距离之和。"""
    total = 0.0
    prev = start
    for pose in poses:
        total += planar_distance(prev, pose)
        prev = pose
    return total


def order_stations(start, poses):
    """最近邻 + 2-opt 排站序；返回 poses 的索引列表。

    2-opt 只接受严格缩短路径的翻转，固定起点（机器人位姿），
    迭代到无改进为止；站点数很少，O(n^3) 可接受。
    """
    n = len(poses)
    if n <= 1:
        return list(range(n))

    unvisited = set(range(n))
    order = []
    current = start
    while unvisited:
        nxt = min(unvisited,
                  key=lambda i: (planar_distance(current, poses[i]), i))
        order.append(nxt)
        unvisited.remove(nxt)
        current = poses[nxt]

    improved = True
    while improved:
        improved = False
        for i in range(1, n - 1):
            for k in range(i + 1, n):
                a = poses[order[i - 1]]
                b = poses[order[i]]
                c = poses[order[k]]
                old = planar_distance(a, b)
                new = planar_distance(a, c)
                if k + 1 < n:
                    d = poses[order[k + 1]]
                    old += planar_distance(c, d)
                    new += planar_distance(b, d)
                if new < old - 1e-9:
                    order[i:k + 1] = reversed(order[i:k + 1])
                    improved = True
    return order


def greedy_cover(candidates, matrix, robot_pose,
                 lambda_travel=0.30, mu_obstacle=1.00):
    """贪心集合覆盖。

    效用 = 新覆盖数 - λ·到上一站（首站为机器人）的直线距离
           - μ·候选的近障碍惩罚。
    只考虑能带来新覆盖的候选；无增益或全覆盖时停止。
    返回 (chosen 候选索引, assigned 每站新覆盖目标索引, utilities)。
    索引顺序确定：效用并列时保留先遍历到的候选。
    """
    n_targets = len(matrix[0]) if matrix else 0
    remaining = set(range(n_targets))
    chosen = []
    assigned = []
    utilities = []
    anchor = robot_pose

    while remaining:
        best_idx = None
        best_util = -math.inf
        best_new = None
        for i, cand in enumerate(candidates):
            if i in chosen:
                continue
            new = [j for j in remaining if matrix[i][j]]
            if not new:
                continue
            travel = planar_distance(anchor, cand.pose)
            utility = (len(new)
                       - lambda_travel * travel
                       - mu_obstacle * cand.obstacle_penalty)
            if utility > best_util + 1e-12 or best_idx is None:
                best_idx = i
                best_util = utility
                best_new = new
        if best_idx is None:
            break
        chosen.append(best_idx)
        assigned.append(best_new)
        utilities.append(best_util)
        remaining.difference_update(best_new)
        anchor = candidates[best_idx].pose
    return chosen, assigned, utilities


def _failure(task, message, uncovered=()):
    return PlanResult(
        ok=False,
        message=message,
        map_id=task.map_id,
        frame_id=task.frame_id,
        uncovered_node_ids=sorted(uncovered),
    )


def plan_stations(task: TaskSpec, robot_pose: Pose2D,
                  reach_model: ReachModel, params: PlanParams,
                  occupancy: Optional[object] = None,
                  support_outer_half: Optional[Tuple[float, float]] = None) -> PlanResult:
    """生成有序站位计划。

    ``task.nodes`` 为空时以目的地为唯一目标（Station.node_ids 留空）；
    非空时每个节点是一个目标点。目的地不可达/被占用时返回 ok=False。
    """
    synthetic = len(task.nodes) == 0
    if synthetic:
        targets = [Target(0, task.destination[0], task.destination[1],
                          task.destination[2])]
    else:
        targets = list(task.nodes)
    total = len(targets)

    # 单目标退化时，目的地格被占即判失败（笼体节点模式不做此检查：
    # 节点本身可能就落在笼体占据格上）。
    if synthetic and occupancy is not None:
        if not occupancy.is_free_point(targets[0].x, targets[0].y):
            return _failure(
                task,
                "目的地 (%.2f, %.2f) 被占据，无法停靠"
                % (targets[0].x, targets[0].y))

    target_obb = None
    if task.extent[0] > 0.0 or task.extent[1] > 0.0:
        target_obb = (
            Pose2D(task.destination[0], task.destination[1], task.destination_yaw),
            0.5 * float(task.extent[0]),
            0.5 * float(task.extent[1]),
        )

    candidates = generate_candidates(
        targets, reach_model, params.candidate, occupancy,
        target_obb=target_obb, support_outer_half=support_outer_half)
    if not candidates:
        return _failure(
            task,
            "目的地不可达：没有候选站位同时满足臂可达与 footprint 空闲")

    matrix, _required = build_coverage(
        candidates, targets, reach_model, margin=params.reach_margin_m)
    target_covered = [any(row[j] for row in matrix) for j in range(total)]
    if not any(target_covered):
        return _failure(
            task,
            "目的地不可达：所有目标点都没有可达候选站位",
            [targets[j].node_id for j in range(total) if not synthetic])

    # --- 贪心集合覆盖 ---
    chosen, assigned, utilities = greedy_cover(
        candidates, matrix, robot_pose,
        params.lambda_travel, params.mu_obstacle)
    covered = set()
    for nodes in assigned:
        covered.update(nodes)
    remaining = set(range(total)) - covered

    if not chosen:
        return _failure(
            task,
            "没有产生增益的候选站位（目的地不可达或空间不足）",
            [targets[j].node_id for j in remaining if not synthetic])

    # --- 生成站位（先按贪心顺序），再做 TSP 重排 ---
    specs = []
    for idx, node_indices, utility in zip(chosen, assigned, utilities):
        cand = candidates[idx]
        if synthetic:
            node_ids = ()
            station_coverage = 1.0
        else:
            node_ids = tuple(sorted(targets[j].node_id for j in node_indices))
            station_coverage = len(node_indices) / total
        covered_targets = [targets[j] for j in node_indices]
        tol_xy, tol_yaw = derive_station_tolerance(
            cand.pose, covered_targets, reach_model, params)
        staging = back_off(cand.pose, params.candidate.staging_offset)
        specs.append(Station(
            id=0,
            x=cand.x, y=cand.y, yaw=cand.yaw,
            tol_xy=tol_xy, tol_yaw=tol_yaw,
            staging_x=staging.x, staging_y=staging.y,
            staging_yaw=staging.yaw,
            node_ids=node_ids,
            utility=utility,
            coverage=station_coverage,
        ))

    order = order_stations(robot_pose, [s.nominal_pose for s in specs])
    stations = [replace(specs[old], id=new_id)
                for new_id, old in enumerate(order)]
    total_travel = path_length(robot_pose, [s.nominal_pose for s in stations])

    uncovered = sorted(targets[j].node_id for j in remaining
                       if not synthetic)
    return PlanResult(
        ok=True,
        message="计划成功：%d 站，覆盖 %d/%d 个目标"
                % (len(stations), total - len(remaining), total),
        map_id=task.map_id,
        frame_id=task.frame_id,
        stations=stations,
        uncovered_node_ids=uncovered,
        total_travel_m=total_travel,
        coverage=(total - len(remaining)) / total,
        strategy=STRATEGY_NAME,
    )
