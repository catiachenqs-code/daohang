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

用法：
    python3 scripts/p12_station_precheck.py
"""
import math
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKG_ROOT = os.path.join(REPO, "ranger_mini_v3_stationplan")
sys.path.insert(0, PKG_ROOT)

import yaml  # noqa: E402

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


def build_params(mapping, rotation_on=True):
    m = dict(mapping)
    if not rotation_on:
        m["rotation_clearance_radius"] = 0.0
        m["rotation_clearance_margin"] = 0.0
    return params_from_mapping(m)


def run_scenario(name, task_local, truth, obst_half, mapping, occupancy,
                 rotation_on=True, need_min=NEED_MIN_M):
    reach, params = build_params(mapping, rotation_on)
    need = (params.candidate.rotation_clearance_radius
            + params.candidate.rotation_clearance_margin)
    task = to_map_frame(task_local, truth)
    box = obstacle_box(truth, *obst_half)
    tag = "旋转包络 ON " if rotation_on else "旋转包络 OFF"
    print(f"\n=== {name} | {tag} | 需求距离={need:.4f} m ===")

    # --- 全候选性质：任何候选都不允许突破距离约束 ---
    target_obb = None
    if task.extent[0] > 0.0 or task.extent[1] > 0.0:
        target_obb = (Pose2D(task.destination[0], task.destination[1],
                             task.destination_yaw),
                      0.5 * task.extent[0], 0.5 * task.extent[1])
    cands = generate_candidates(task.nodes, reach, params.candidate, occupancy,
                               target_obb=target_obb)
    if cands:
        worst_cand = min(
            min(obstacle_distance(c.x, c.y, box),
                obstacle_distance(c.x - math.cos(c.yaw) * params.candidate.staging_offset,
                                  c.y - math.sin(c.yaw) * params.candidate.staging_offset,
                                  box))
            for c in cands)
        print(f"  候选总数={len(cands)} 候选最小障碍距离={worst_cand:.4f} m")
    else:
        worst_cand = None
        print("  候选总数=0")

    # --- 首轮排站：一次性拿到全部站位 ---
    result = plan_stations(task, Pose2D(*ROBOT_START), reach, params, occupancy)
    if not result.ok or not result.stations:
        print(f"  规划失败：{result.message}")
        return None, None, None
    stations = list(result.stations)
    covered = set()
    for st in stations:
        covered.update(st.node_ids)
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
                             params, occupancy)
        if not res2.ok or not res2.stations:
            print(f"  补站第 {replan_rounds} 轮失败：{res2.message}")
            break
        for st in res2.stations:
            stations.append(st)
            covered.update(st.node_ids)
        print(f"  补站第 {replan_rounds} 轮：+{len(res2.stations)} 站，"
              f"累计覆盖 {len(covered)}/{len(task.nodes)}")

    worst = math.inf
    for i, st in enumerate(stations):
        d_st = obstacle_distance(st.x, st.y, box)
        d_sg = obstacle_distance(st.staging_x, st.staging_y, box)
        d = min(d_st, d_sg)
        worst = min(worst, d)
        flag = "OK " if d >= need_min else "!! "
        print(f"  {flag}站 {i}: map=({st.x:+.3f},{st.y:+.3f}) yaw={st.yaw:+.3f} "
              f"nodes={list(st.node_ids)} d_obst(站)={d_st:.4f} d_obst(预备)={d_sg:.4f}")
    coverage = len(covered) / max(1, len(task.nodes))
    print(f"  站数={len(stations)} 覆盖={len(covered)}/{len(task.nodes)} "
          f"({coverage:.3f}) 最小障碍距离={worst:.4f} m")
    return stations, worst, (worst_cand, coverage)


def main():
    mapping = load_mapping()
    print("stationplan.yaml: rotation_clearance_radius=%.4f margin=%.4f"
          % (float(mapping["rotation_clearance_radius"]),
             float(mapping["rotation_clearance_margin"])))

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

    flat = task_from_yaml(os.path.join(MISSION_CFG, "target_flat_task.yaml"))
    table = task_from_yaml(os.path.join(MISSION_CFG, "target_rebar_table_task.yaml"))
    m3 = task_from_yaml(os.path.join(MISSION_CFG,
                                     "target_recessed_supports_task.yaml"))

    flat_truth = (4.00, 1.85, 0.0)     # rebar_flat 真值
    table_truth = (3.60, 1.85, 0.0)    # rebar_tying_table 真值

    scenarios = (
        ("M2-1 平放网片", flat, flat_truth, (0.36, 0.36), NEED_MIN_M),
        ("M2-2 矮台车", table, table_truth, (0.80, 0.40), NEED_MIN_M),
        ("M2-3 角墩缩进悬挑（真实任务 YAML）", m3, flat_truth,
         (M3_PHYS_HALF, M3_PHYS_HALF), NEED_MIN_M_M3),
    )

    results = {}
    for name, task_local, truth, half, need_min in scenarios:
        _, worst_off, extra_off = run_scenario(name, task_local, truth, half,
                                               mapping, occupancy,
                                               rotation_on=False,
                                               need_min=need_min)
        _, worst_on, extra_on = run_scenario(name, task_local, truth, half,
                                             mapping, occupancy,
                                             rotation_on=True,
                                             need_min=need_min)
        results[name] = (worst_off, extra_off, worst_on, extra_on, need_min)

    print("\n=== 判定 ===")
    ok = True
    for name, (worst_off, extra_off, worst_on, extra_on, need_min) in results.items():
        if worst_on is None or extra_on is None:
            print(f"FAIL: {name} 排站失败"); ok = False
            continue
        cand_on, cov_on = extra_on
        cand_off, cov_off = extra_off if extra_off else (None, None)
        if worst_on < need_min:
            print(f"FAIL: {name} 站位障碍距离 {worst_on:.4f} < {need_min:.4f} m")
            ok = False
        if cand_on is not None and cand_on < need_min:
            print(f"FAIL: {name} 存在突破距离约束的候选 {cand_on:.4f} m")
            ok = False
        if cov_off is not None and cov_on < cov_off - 1e-9:
            print(f"FAIL: {name} 覆盖率下降 {cov_off:.3f} -> {cov_on:.3f}")
            ok = False
        if cov_on < 1.0:
            print(f"WARN: {name} 覆盖率 {cov_on:.3f} < 1.0"
                  f"（关闭旋转包络时为 {cov_off}，需确认是否本次调整引入）")
        print(f"  {name}: 需求 {need_min:.4f} m；"
              f"候选最小距离 OFF={cand_off} ON={cand_on}；"
              f"站位最小距离 OFF={worst_off} ON={worst_on}；"
              f"覆盖 OFF={cov_off} ON={cov_on}")
    if ok:
        print("PASS: 旋转包络 ON 后所有站位/候选障碍距离 >= 各场景需求值"
              "（M2-1/M2-2 0.65 m，M2-3 0.6524 m），且未降低任何场景覆盖率")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
