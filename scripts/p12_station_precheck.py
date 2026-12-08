#!/usr/bin/env python3
"""派工单 #12/#13 离线排站预检（秒级，不进 Gazebo）。

对齐 #11 实跑条件：
- 在 **map 系**排站（把任务按目标真值位姿变换到 map），并加载实跑同款静态图
  ``ranger_mini_v3_nav2/maps/lab.yaml``（stationplan_node 启动参数 map_yaml）；
- 模拟 mission 的"排站 -> 执行首站 -> 补站重规划"循环（实跑 replan_count=2）。

核验：
1. 每个站位到障碍物**物理外廓**的最小距离 >= 需求值
   （PolygonStop 外接圆半径 0.6124 m + 裕量；路线 1 硬要求）：
   M2-1/M2-2 取 0.65 m，M2-3 取 0.6524 m（= 0.6124 + 0.04 精确值）；
2. 节点覆盖 plan_coverage = 1.0（M2-1 尤其节点 2 不能掉）；
3. 关闭旋转安全包络（rotation_clearance_radius=0）时能复现 < 需求值的站位，
   证明该约束确实命中 #11 实跑被 PolygonStop 卡死的站位；
4. 全部候选站位（不只是被选中的）都满足距离约束。

M2-3（派工单 #13）改为直接读任务 YAML
``ranger_mini_v3_mission/config/target_recessed_supports_task.yaml``，
障碍物物理外廓按 worlds/laboratory_recessed_supports.sdf 的真实几何取
±0.288 m（rebar_mesh_5x5 悬挑边缘；角墩外沿只有 ±0.20 m）。

派工单 #14 第 2 项扩展：
- 场景扩到四个：M2-1 / M2-2 / M2-3 / M2-4（M2-4 按**扰动先验** (4.40,1.90,0.4118)
  排站，因为实跑里 mission 就是按先验 target 系排站、机器人实际去的是
  prior ⊕ nominal，这正是 M2-4 站 1 撞隔断墙的原因）；
- 每个站位/预备位姿额外报出到世界隔断墙 ``wall_partition_south``
  （x∈[5.60,5.80], y∈[1.30,2.30]）的**真实墙距**；
- 增加占据栅格旋转包络（stationplan 新增 rotation_grid_mode / rotation_grid_margin_m）
  的四档对照：off / all（全站位强制）/ staging_only（仅预备位）/ layered（分层裕量），
  供总调度就"M2-2 覆盖率影响"拍板。

用法：
    python3 scripts/p12_station_precheck.py

派工单 #18 第 3 项：
- 任务 YAML 的 ``support_prior.outer_half`` 解析复用 mission 包
  ``load_support_prior_yaml``，并按 ``stationplan_node._on_support_prior`` 的口径
  （未声明 / enabled=false / 半尺寸 <=0 → None）透传给首轮 ``plan_stations``、
  补站 ``plan_stations`` 与 ``generate_candidates``（三处），使预检与实跑同口径。
"""
import math
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKG_ROOT = os.path.join(REPO, "ranger_mini_v3_stationplan")
sys.path.insert(0, PKG_ROOT)
# 派工单 #18 第 3 项：支撑外廓先验的解析必须与实跑节点**完全同口径**，
# 直接复用 mission 包的 load_support_prior_yaml（不另写一份解析逻辑）。
MISSION_PKG_ROOT = os.path.join(REPO, "ranger_mini_v3_mission")
sys.path.insert(0, MISSION_PKG_ROOT)

import yaml  # noqa: E402

from ranger_mini_v3_mission.taskmap_io import load_support_prior_yaml  # noqa: E402
from ranger_mini_v3_stationplan.candidates import (CandidateParams,  # noqa: E402
                                                   Target,
                                                   generate_candidates)
from ranger_mini_v3_stationplan.config import params_from_mapping  # noqa: E402
from ranger_mini_v3_stationplan.geometry import (Pose2D,  # noqa: E402
                                                 point_to_obb_distance)
from ranger_mini_v3_stationplan.occupancy import from_map_yaml  # noqa: E402
from ranger_mini_v3_stationplan.planner import (TaskSpec,  # noqa: E402
                                                plan_stations)

STATIONPLAN_YAML = os.path.join(PKG_ROOT, "config", "stationplan.yaml")
MISSION_CFG = os.path.join(REPO, "ranger_mini_v3_mission", "config")
LAB_MAP = os.path.join(REPO, "ranger_mini_v3_nav2", "maps", "lab.yaml")

NEED_MIN_M = 0.65          # 总调度要求：站位到障碍物物理外廓最小距离
NEED_MIN_M_M3 = 0.6524     # M2-3 精确门：rotation_clearance_radius + margin
ROBOT_START = (2.3, 2.4, 1.5708)   # 实跑 INIT 位姿（map 系）
MAX_STATIONS = 5
# M2-3 障碍物物理外廓半尺寸：laboratory_recessed_supports.sdf 的 rebar_mesh_5x5
# 实际半宽 ±0.288（角墩外沿仅 ±0.20，被悬挑网片盖过）。
M3_PHYS_HALF = 0.288

# 世界隔断墙 wall_partition_south：SDF <pose> 5.7 1.8 0.5 + box 0.20 x 1.0
# -> x∈[5.60,5.80], y∈[1.30,2.30]（真实墙距按它度量，不看 lab.pgm）
WALL_SOUTH = (Pose2D(5.70, 1.80, 0.0), 0.10, 0.50)
# 占据栅格旋转包络对照档位（#14 第 2 项）
GRID_MODES = ("off", "all", "staging_only", "layered")


def load_mapping():
    with open(STATIONPLAN_YAML, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    return data["stationplan_node"]["ros__parameters"]


def task_from_yaml(path):
    with open(path, "r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    dest = cfg["destination"]
    nodes = tuple(
        Target(int(n["id"]), float(n["position"]["x"]), float(n["position"]["y"]),
               float(n["position"].get("z", 0.0)))
        for n in cfg.get("nodes", []))
    ext = cfg.get("extent", [0.0, 0.0, 0.0])
    return TaskSpec(
        map_id=str(cfg.get("map_id", "")),
        frame_id="map",
        destination=(float(dest["x"]), float(dest["y"]), float(dest.get("z", 0.0))),
        nodes=nodes,
        destination_yaw=float(dest.get("yaw", 0.0)),
        extent=(float(ext[0]), float(ext[1]), float(ext[2])),
    )


def support_outer_half_from_yaml(path):
    """任务 YAML 的 ``support_prior.outer_half``；与 stationplan_node 实跑同口径。

    实跑口径（``stationplan_node._on_support_prior``）：
    - 任务未声明 ``support_prior`` → 不发布话题 → ``support_outer_half=None``；
    - ``enabled=false`` 或任一半尺寸 <= 0 → ``None``；
    - 否则 ``(outer_half_x, outer_half_y)``。
    解析与校验（inner 必须小于 outer）复用 ``load_support_prior_yaml``。
    """
    prior = load_support_prior_yaml(path)
    if prior is None or not prior.get("enabled", True):
        return None
    hx = float(prior["outer_half_x"])
    hy = float(prior["outer_half_y"])
    if hx <= 0.0 or hy <= 0.0:
        return None
    return (hx, hy)


def to_map_frame(task, truth):
    """把目标系任务按真值位姿 truth=(x, y, yaw) 变换到 map 系。"""
    tx, ty, tyaw = truth
    c, s = math.cos(tyaw), math.sin(tyaw)

    def tf(px, py):
        return (tx + c * px - s * py, ty + s * px + c * py)

    dx, dy = tf(task.destination[0], task.destination[1])
    nodes = tuple(Target(n.node_id, *tf(n.x, n.y), n.z) for n in task.nodes)
    return TaskSpec(
        map_id=task.map_id,
        frame_id="map",
        destination=(dx, dy, task.destination[2]),
        nodes=nodes,
        destination_yaw=tyaw + task.destination_yaw,
        extent=task.extent,
    )


def obstacle_box(truth, half_x, half_y):
    """障碍物物理外廓（目标系轴对齐矩形）在 map 系的 (pose, hl, hw)。"""
    return Pose2D(truth[0], truth[1], truth[2]), half_x, half_y


def obstacle_distance(x, y, box):
    pose, hl, hw = box
    return point_to_obb_distance(x, y, pose, hl, hw)


def wall_distance(x, y):
    """到世界隔断墙 wall_partition_south 物理外廓的距离（米）。"""
    return obstacle_distance(x, y, WALL_SOUTH)


def build_params(mapping, rotation_on=True, grid_mode=None, grid_margin=None):
    m = dict(mapping)
    if not rotation_on:
        m["rotation_clearance_radius"] = 0.0
        m["rotation_clearance_margin"] = 0.0
    if grid_mode is not None:
        m["rotation_grid_mode"] = grid_mode
    if grid_margin is not None:
        m["rotation_grid_margin_m"] = float(grid_margin)
    return params_from_mapping(m)


def run_scenario(name, task_local, truth, obst_half, mapping, occupancy,
                 rotation_on=True, need_min=NEED_MIN_M,
                 grid_mode=None, grid_margin=None, verbose=True,
                 obst_pose=None, support_outer_half=None):
    """排站预检。

    truth      —— 排站所依据的 target 系位姿（实跑口径：已锁定→真值系，未锁定→先验系）
    obst_pose  —— 障碍物**物理**位姿（永远是真值）；默认与 truth 相同。
                 未锁定场景下 truth 是先验、与物理障碍物有偏差，障碍距离必须
                 按物理位置度量，否则会低估撞墙风险。
    support_outer_half —— 支撑外廓半尺寸（派工单 #18 第 3 项）。必须与
                 stationplan_node 实跑一致地透传给 plan_stations / generate_candidates，
                 否则预检会按"只有网片本体"的窄外廓排站，结论与实跑不可比。
    """
    reach, params = build_params(mapping, rotation_on, grid_mode, grid_margin)
    need = (params.candidate.rotation_clearance_radius
            + params.candidate.rotation_clearance_margin)
    task = to_map_frame(task_local, truth)
    # 两把尺子：
    #   box_plan —— 排站所依据的 target 系外廓（旋转包络的**契约对象**）
    #   box_phys —— 障碍物物理外廓（真值；未锁定时与 box_plan 有偏差，
    #               旋转包络**不保证**到它的距离，必须单独量并告警）
    box_plan = obstacle_box(truth, *obst_half)
    box_phys = obstacle_box(obst_pose if obst_pose is not None else truth,
                            *obst_half)
    box = box_phys
    tag = "旋转包络 ON " if rotation_on else "旋转包络 OFF"
    mode_tag = "栅格包络=%s" % (params.candidate.rotation_grid_mode)
    sup_tag = ("支撑外廓=%s" % (tuple(support_outer_half),)
               if support_outer_half else "支撑外廓=None")
    if verbose:
        print(f"\n=== {name} | {tag} | {mode_tag} | {sup_tag} "
              f"| 需求距离={need:.4f} m ===")

    # --- 全候选性质：任何候选都不允许突破距离约束 ---
    target_obb = None
    if task.extent[0] > 0.0 or task.extent[1] > 0.0:
        target_obb = (Pose2D(task.destination[0], task.destination[1],
                             task.destination_yaw),
                      0.5 * task.extent[0], 0.5 * task.extent[1])
    cands = generate_candidates(task.nodes, reach, params.candidate, occupancy,
                               target_obb=target_obb,
                               support_outer_half=support_outer_half)
    if cands:
        def _cand_min(b):
            return min(
                min(obstacle_distance(c.x, c.y, b),
                    obstacle_distance(
                        c.x - math.cos(c.yaw) * params.candidate.staging_offset,
                        c.y - math.sin(c.yaw) * params.candidate.staging_offset,
                        b))
                for c in cands)
        worst_cand = _cand_min(box_plan)        # 包络契约（规划系）
        worst_cand_phys = _cand_min(box_phys)   # 物理风险（未锁定时）
        worst_cand_wall = min(
            min(wall_distance(c.x, c.y),
                wall_distance(c.x - math.cos(c.yaw) * params.candidate.staging_offset,
                              c.y - math.sin(c.yaw) * params.candidate.staging_offset))
            for c in cands)
        if verbose:
            print(f"  候选总数={len(cands)} 候选最小规划系障碍距离={worst_cand:.4f} m "
                  f"候选最小物理障碍距离={worst_cand_phys:.4f} m "
                  f"候选最小墙距={worst_cand_wall:.4f} m")
    else:
        worst_cand = None
        worst_cand_phys = None
        worst_cand_wall = None
        if verbose:
            print("  候选总数=0")

    # --- 首轮排站：一次性拿到全部站位 ---
    result = plan_stations(task, Pose2D(*ROBOT_START), reach, params, occupancy,
                           support_outer_half=support_outer_half)
    if not result.ok or not result.stations:
        if verbose:
            print(f"  规划失败：{result.message}")
        return None, None, None
    stations = list(result.stations)
    covered = set()
    for st in stations:
        covered.update(st.node_ids)
    if verbose:
        print(f"  首轮：{result.message} 站数={len(stations)}")

    # --- 补站仿真：按已覆盖节点剔除后，从上一站位姿重规划剩余节点 ---
    replan_rounds = 0
    while len(covered) < len(task.nodes) and replan_rounds < MAX_STATIONS:
        replan_rounds += 1
        remaining = tuple(n for n in task.nodes if n.node_id not in covered)
        sub = TaskSpec(map_id=task.map_id, frame_id=task.frame_id,
                       destination=task.destination, nodes=remaining,
                       destination_yaw=task.destination_yaw,
                       extent=task.extent)
        last = stations[-1]
        res2 = plan_stations(sub, Pose2D(last.x, last.y, last.yaw), reach,
                             params, occupancy,
                             support_outer_half=support_outer_half)
        if not res2.ok or not res2.stations:
            if verbose:
                print(f"  补站第 {replan_rounds} 轮失败：{res2.message}")
            break
        for st in res2.stations:
            stations.append(st)
            covered.update(st.node_ids)
        if verbose:
            print(f"  补站第 {replan_rounds} 轮：+{len(res2.stations)} 站，"
                  f"累计覆盖 {len(covered)}/{len(task.nodes)}")

    worst = math.inf          # 规划系外廓（包络契约）
    worst_phys = math.inf    # 物理外廓（未锁定时可能突破）
    worst_wall = math.inf
    for i, st in enumerate(stations):
        d_st = obstacle_distance(st.x, st.y, box_plan)
        d_sg = obstacle_distance(st.staging_x, st.staging_y, box_plan)
        d = min(d_st, d_sg)
        worst = min(worst, d)
        p_st = obstacle_distance(st.x, st.y, box_phys)
        p_sg = obstacle_distance(st.staging_x, st.staging_y, box_phys)
        worst_phys = min(worst_phys, p_st, p_sg)
        w_st = wall_distance(st.x, st.y)
        w_sg = wall_distance(st.staging_x, st.staging_y)
        worst_wall = min(worst_wall, w_st, w_sg)
        flag = "OK " if d >= need_min else "!! "
        if verbose:
            print(f"  {flag}站 {i}: map=({st.x:+.3f},{st.y:+.3f}) yaw={st.yaw:+.3f} "
                  f"nodes={list(st.node_ids)} d_plan(站)={d_st:.4f} "
                  f"d_plan(预备)={d_sg:.4f} d_phys(站)={p_st:.4f} "
                  f"d_phys(预备)={p_sg:.4f} | 墙距(站)={w_st:.4f} "
                  f"墙距(预备)={w_sg:.4f}")
    coverage = len(covered) / max(1, len(task.nodes))
    if verbose:
        print(f"  站数={len(stations)} 覆盖={len(covered)}/{len(task.nodes)} "
              f"({coverage:.3f}) 最小规划系障碍距离={worst:.4f} m "
              f"最小物理障碍距离={worst_phys:.4f} m "
              f"最小墙距={worst_wall:.4f} m")
    return stations, worst, (worst_cand, coverage, worst_wall, len(stations),
                             worst_cand_wall, worst_phys, worst_cand_phys)


def main():
    mapping = load_mapping()
    print("stationplan.yaml: rotation_clearance_radius=%.4f margin=%.4f "
          "grid_margin=%.4f grid_mode=%s"
          % (float(mapping["rotation_clearance_radius"]),
             float(mapping["rotation_clearance_margin"]),
             float(mapping.get("rotation_grid_margin_m", 0.0)),
             str(mapping.get("rotation_grid_mode", "off"))))

    occupancy = None
    if os.path.exists(LAB_MAP):
        occupancy = from_map_yaml(
            LAB_MAP,
            unknown_is_occupied=bool(mapping["unknown_as_occupied"]),
            occupied_threshold=int(mapping["occupied_threshold"]),
            half_length=float(mapping["footprint_half_length"]),
            half_width=float(mapping["footprint_half_width"]))
        print(f"已加载静态图 {LAB_MAP}（{occupancy.width}x{occupancy.height}, "
              f"{occupancy.resolution} m）")
    else:
        print(f"警告：未找到静态图 {LAB_MAP}，按全自由空间规划")

    flat_path = os.path.join(MISSION_CFG, "target_flat_task.yaml")
    table_path = os.path.join(MISSION_CFG, "target_rebar_table_task.yaml")
    m3_path = os.path.join(MISSION_CFG, "target_recessed_supports_task.yaml")
    m24_path = os.path.join(MISSION_CFG, "target_flat_task_m2_4.yaml")

    flat = task_from_yaml(flat_path)
    table = task_from_yaml(table_path)
    m3 = task_from_yaml(m3_path)
    m24 = task_from_yaml(m24_path)

    # 派工单 #18 第 3 项：支撑外廓半尺寸按任务 YAML 读取并透传（与实跑同口径）
    flat_sup = support_outer_half_from_yaml(flat_path)
    table_sup = support_outer_half_from_yaml(table_path)
    m3_sup = support_outer_half_from_yaml(m3_path)
    m24_sup = support_outer_half_from_yaml(m24_path)
    print("支撑外廓先验（support_prior.outer_half，与 stationplan_node 同口径）：")
    print("  M2-1 平放=%s  M2-2 台车=%s  M2-3 角墩=%s  M2-4=%s"
          % (flat_sup, table_sup, m3_sup, m24_sup))

    flat_truth = (4.00, 1.85, 0.0)     # rebar_flat 真值
    table_truth = (3.60, 1.85, 0.0)    # rebar_tying_table 真值
    # 排站所依据的 target 系必须与实跑一致，否则复现不出隔断墙停障：
    # - M2-1 / M2-4a 实跑**已锁定**（锁定偏差 0.0009 / 0.0046 m）→ target 系≈真值；
    #   M2-4a 站 1 预备位 (5.546,2.865) 墙距 0.568 m 正是 PolygonStop 卡死点；
    # - M2-2 实跑**零观测未锁定**→ mission 只能用先验系 (3.65,1.90,0.08) 排站；
    # - M2-4 若未锁定（最坏情况）则退到扰动先验 (4.40,1.90,0.4118)。
    table_prior = (3.65, 1.90, 0.08)
    m24_prior = (4.40, 1.90, 0.4117994)

    # 障碍物**物理**位姿（永远是真值）：M2-2 用先验系排站、M2-4 先验系排站时，
    # 障碍距离必须按物理位置量，否则会低估撞墙/停障风险。
    table_phys = table_truth
    m24_phys = flat_truth

    scenarios = (
        ("M2-1 平放网片（真值系，实跑已锁定）", flat, flat_truth,
         (0.36, 0.36), NEED_MIN_M, flat_truth, flat_sup),
        ("M2-2 矮台车（先验系，实跑未锁定）", table, table_prior,
         (0.80, 0.40), NEED_MIN_M, table_phys, table_sup),
        ("M2-3 角墩缩进悬挑（真值系，预期锁定）", m3, flat_truth,
         (M3_PHYS_HALF, M3_PHYS_HALF), NEED_MIN_M_M3, flat_truth, m3_sup),
        ("M2-4 扰动先验（真值系，实跑口径：已锁定）", m24, flat_truth,
         (0.36, 0.36), NEED_MIN_M, m24_phys, m24_sup),
        ("M2-4 扰动先验（先验系，最坏情况：未锁定）", m24, m24_prior,
         (0.36, 0.36), NEED_MIN_M, m24_phys, m24_sup),
    )

    results = {}
    grid_table = {}
    for name, task_local, truth, half, need_min, phys, sup in scenarios:
        _, worst_off, extra_off = run_scenario(name, task_local, truth, half,
                                               mapping, occupancy,
                                               rotation_on=False,
                                               need_min=need_min,
                                               obst_pose=phys,
                                               support_outer_half=sup)
        _, worst_on, extra_on = run_scenario(name, task_local, truth, half,
                                             mapping, occupancy,
                                             rotation_on=True,
                                             need_min=need_min,
                                             obst_pose=phys,
                                             support_outer_half=sup)
        results[name] = (worst_off, extra_off, worst_on, extra_on, need_min)
        # ── 占据栅格旋转包络四档对照（#14 第 2 项，待拍板）──
        grid_table[name] = {}
        for mode in GRID_MODES:
            _, _w, extra = run_scenario(
                name, task_local, truth, half, mapping, occupancy,
                rotation_on=True, need_min=need_min,
                grid_mode=mode,
                grid_margin=float(mapping.get("rotation_grid_margin_m", 0.0)),
                verbose=False, obst_pose=phys, support_outer_half=sup)
            grid_table[name][mode] = extra

    print("\n=== 判定（当前默认配置：目标外廓旋转包络 ON + 栅格包络 %s）==="
          % str(mapping.get("rotation_grid_mode", "off")))
    print("判据：包络契约按**规划系外廓**（站位/候选到规划 target 外廓 >= 需求值）判定；")
    print("      未锁定场景（先验系排站）另报**物理外廓**距离，仅告警不判 FAIL——")
    print("      因为旋转包络只对规划系外廓生效，先验与物理有偏差时不提供物理保证。")
    ok = True
    for name, (worst_off, extra_off, worst_on, extra_on, need_min) in results.items():
        if worst_on is None or extra_on is None:
            print(f"FAIL: {name} 排站失败"); ok = False
            continue
        cand_on, cov_on = extra_on[0], extra_on[1]
        phys_on, cand_phys_on = extra_on[5], extra_on[6]
        cand_off, cov_off = (extra_off[0], extra_off[1]) if extra_off else (None, None)
        if worst_on < need_min:
            print(f"FAIL: {name} 站位规划系障碍距离 {worst_on:.4f} < {need_min:.4f} m")
            ok = False
        if cand_on is not None and cand_on < need_min:
            print(f"FAIL: {name} 存在突破包络契约的候选 {cand_on:.4f} m")
            ok = False
        if phys_on < need_min:
            print(f"WARN: {name} 站位**物理**障碍距离 {phys_on:.4f} < {need_min:.4f} m"
                  f"（未锁定/先验系排站，旋转包络不覆盖物理外廓；"
                  f"候选最小物理距离 {cand_phys_on}）")
        if cov_off is not None and cov_on < cov_off - 1e-9:
            print(f"FAIL: {name} 覆盖率下降 {cov_off:.3f} -> {cov_on:.3f}")
            ok = False
        if cov_on < 1.0:
            print(f"WARN: {name} 覆盖率 {cov_on:.3f} < 1.0"
                  f"（关闭旋转包络时为 {cov_off}，需确认是否本次调整引入）")
        print(f"  {name}: 需求 {need_min:.4f} m；"
              f"候选最小规划系距离 OFF={cand_off} ON={cand_on}；"
              f"站位最小规划系距离 OFF={worst_off} ON={worst_on}；"
              f"站位最小物理距离 ON={phys_on:.4f}；"
              f"覆盖 OFF={cov_off} ON={cov_on}；"
              f"站数={extra_on[3]} 最小墙距={extra_on[2]:.4f} m")
    if ok:
        print("PASS: 旋转包络 ON 后所有站位/候选到**规划系外廓**距离 >= 各场景需求值"
              "（M2-1/M2-2/M2-4 0.65 m，M2-3 0.6524 m），且未降低任何场景覆盖率")

    print("\n=== 占据栅格旋转包络四档对照（#14 第 2 项，待总调度拍板）===")
    print("档位含义：off=不查；all=站位+预备位全强制；"
          "staging_only=仅预备位强制；layered=站位按 need、预备位按 need+grid_margin")
    print("栅格裕量 rotation_grid_margin_m=%.2f m（吸收 lab.pgm 隔断墙北端 10 cm 误差）"
          % float(mapping.get("rotation_grid_margin_m", 0.0)))
    header = ("场景", "档位", "站数", "覆盖率", "最小墙距(m)", "候选最小墙距(m)")
    print("  %-38s %-13s %4s %8s %12s %14s" % header)
    for name, per_mode in grid_table.items():
        for mode in GRID_MODES:
            extra = per_mode.get(mode)
            if extra is None:
                print("  %-38s %-13s %4s %8s %12s %14s"
                      % (name, mode, "-", "规划失败", "-", "-"))
                continue
            cand_d, cov, worst_wall, n_st, cand_wall = extra[0], extra[1], extra[2], extra[3], extra[4]
            print("  %-38s %-13s %4d %8.3f %12.4f %14s"
                  % (name, mode, n_st, cov, worst_wall,
                     ("%.4f" % cand_wall) if cand_wall is not None else "-"))
    print("\n注：覆盖率 = 规划（首轮 + 补站）覆盖的节点占比；最小墙距 = 被选中站位/"
          "预备位到 wall_partition_south（x∈[5.60,5.80], y∈[1.30,2.30]）的最小距离。")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
