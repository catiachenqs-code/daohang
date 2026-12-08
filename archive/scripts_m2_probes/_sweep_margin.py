#!/usr/bin/env python3
"""扫描 reach_margin_m：M2-1 锚点误差鲁棒性 vs M2-2/M2-3 覆盖率（临时脚本）。

- M2-1：8 个锚点误差方向 × 幅值，统计 true_reach=4/4 的方向数；
- M2-2 / M2-3：旋转包络 ON 下排站 + 补站循环的 plan_coverage。
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
PKG_ROOT = os.path.join(REPO, "ranger_mini_v3_stationplan")
sys.path.insert(0, PKG_ROOT)
sys.path.insert(0, HERE)

import yaml  # noqa: E402

from ranger_mini_v3_stationplan.candidates import Target  # noqa: E402
from ranger_mini_v3_stationplan.config import params_from_mapping  # noqa: E402
from ranger_mini_v3_stationplan.geometry import Pose2D  # noqa: E402
from ranger_mini_v3_stationplan.occupancy import from_map_yaml  # noqa: E402
from ranger_mini_v3_stationplan.planner import TaskSpec, plan_stations  # noqa: E402

import _sim_plan_arm  # noqa: E402

MISSION_CFG = os.path.join(REPO, "ranger_mini_v3_mission", "config")
LAB_MAP = os.path.join(REPO, "ranger_mini_v3_nav2", "maps", "lab.yaml")
ROBOT_START = (2.3, 2.4, 1.5708)
MAX_REPLANS = 2


def load_mapping():
    with open(os.path.join(PKG_ROOT, "config", "stationplan.yaml"),
              "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)["stationplan_node"]["ros__parameters"]


def task_from_yaml(path):
    with open(path, "r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    dest = cfg["destination"]
    nodes = tuple(
        Target(int(n["id"]), float(n["position"]["x"]), float(n["position"]["y"]),
               float(n["position"].get("z", 0.0)))
        for n in cfg.get("nodes", []))
    ext = cfg.get("extent", [0.0, 0.0, 0.0])
    return TaskSpec(map_id=str(cfg.get("map_id", "")), frame_id="map",
                    destination=(float(dest["x"]), float(dest["y"]),
                                 float(dest.get("z", 0.0))),
                    nodes=nodes, destination_yaw=float(dest.get("yaw", 0.0)),
                    extent=(float(ext[0]), float(ext[1]), float(ext[2])))


def to_map(task, truth):
    tx, ty, tyaw = truth
    c, s = math.cos(tyaw), math.sin(tyaw)

    def tf(px, py):
        return (tx + c * px - s * py, ty + s * px + c * py)

    dx, dy = tf(task.destination[0], task.destination[1])
    nodes = tuple(Target(n.node_id, *tf(n.x, n.y), n.z) for n in task.nodes)
    return TaskSpec(map_id=task.map_id, frame_id="map",
                    destination=(dx, dy, task.destination[2]), nodes=nodes,
                    destination_yaw=tyaw + task.destination_yaw,
                    extent=task.extent)


def coverage(task, mapping, occupancy):
    m = dict(mapping)
    reach, params = params_from_mapping(m)
    covered = set()
    stations = []
    remaining = tuple(task.nodes)
    robot = Pose2D(*ROBOT_START)
    for _ in range(MAX_REPLANS + 1):
        sub = TaskSpec(map_id=task.map_id, frame_id=task.frame_id,
                       destination=task.destination, nodes=remaining,
                       destination_yaw=task.destination_yaw,
                       extent=task.extent)
        res = plan_stations(sub, robot, reach, params, occupancy)
        if not res.ok or not res.stations:
            break
        for st in res.stations:
            stations.append(st)
            covered.update(st.node_ids)
            robot = Pose2D(st.x, st.y, st.yaw)
        if len(covered) >= len(task.nodes):
            break
        remaining = tuple(n for n in task.nodes if n.node_id not in covered)
    return len(covered) / max(1, len(task.nodes)), len(stations)


def main():
    mapping = load_mapping()
    occupancy = from_map_yaml(
        LAB_MAP,
        unknown_is_occupied=bool(mapping["unknown_as_occupied"]),
        occupied_threshold=int(mapping["occupied_threshold"]),
        half_length=float(mapping["footprint_half_length"]),
        half_width=float(mapping["footprint_half_width"]))
    flat = task_from_yaml(os.path.join(MISSION_CFG, "target_flat_task.yaml"))
    table = task_from_yaml(os.path.join(MISSION_CFG,
                                        "target_rebar_table_task.yaml"))
    m3 = TaskSpec(map_id="rebar_recessed_target_frame", frame_id="target",
                  destination=(0.0, 0.0, 0.0), nodes=flat.nodes,
                  destination_yaw=0.0, extent=flat.extent)
    scenarios = (
        ("M2-2 矮台车", to_map(table, (3.60, 1.85, 0.0))),
        ("M2-3 合成", to_map(m3, (4.00, 1.85, 0.0))),
    )
    dists = tuple(float(d) for d in mapping["candidate_distances"])

    print("margin | M2-1 4/4方向数(err=0.03/0.05/0.08) | M2-2覆盖(站数) | M2-3覆盖(站数)")
    for margin in (0.00, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08):
        rates = []
        for mag in (0.03, 0.05, 0.08):
            ok = 0
            for d in range(0, 360, 45):
                if _sim_plan_arm.simulate(dists, margin, mag, verbose=False,
                                          err_dir_deg=float(d)):
                    ok += 1
            rates.append("%d/8" % ok)
        cov = []
        m = dict(mapping)
        m["reach_margin_m"] = margin
        for name, task in scenarios:
            c, n = coverage(task, m, occupancy)
            cov.append("%.3f(%d站)" % (c, n))
        print("%.2f  | %s | %s | %s"
              % (margin, " ".join(rates), cov[0], cov[1]))


if __name__ == "__main__":
    main()
