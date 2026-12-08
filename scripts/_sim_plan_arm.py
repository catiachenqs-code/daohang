#!/usr/bin/env python3
"""离线仿真：stationplan 排站 + 机械臂可达（fake_arm 规则）+ 补站循环。

用于验证"节点 2 补站候选为空"的收口方案：对比不同 candidate_distances /
臂可达安全余量下的最终真实可达节点数（true_reach）。临时诊断脚本。
"""
import argparse
import math
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKG_ROOT = os.path.join(REPO, "ranger_mini_v3_stationplan")
sys.path.insert(0, PKG_ROOT)

import yaml  # noqa: E402

from ranger_mini_v3_stationplan.config import params_from_mapping  # noqa: E402
from ranger_mini_v3_stationplan.geometry import Pose2D  # noqa: E402
from ranger_mini_v3_stationplan.occupancy import from_map_yaml  # noqa: E402
from ranger_mini_v3_stationplan.planner import (PlanParams, TaskSpec,  # noqa: E402
                                                plan_stations)
from ranger_mini_v3_stationplan.reach import AnnulusReachModel  # noqa: E402

TRUTH = (4.00, 1.85, 0.0)
ROBOT = Pose2D(2.3, 2.4, 1.5708)
NODES_TF = {1: (-0.29, -0.29), 2: (0.29, -0.29), 3: (-0.29, 0.29), 4: (0.29, 0.29)}
NODE_Z = 0.52
EXTENT = (0.72, 0.72, 0.52)
ARM_R_MIN, ARM_R_MAX = 0.40, 1.15
MAX_REPLANS = 2


def to_map(px, py):
    tx, ty, tyaw = TRUTH
    c, s = math.cos(tyaw), math.sin(tyaw)
    return (tx + c * px - s * py, ty + s * px + c * py)


def arm_r(pose, node_xy):
    ax, ay = pose.transform_point(0.25, 0.0)
    return math.hypot(node_xy[0] - ax, node_xy[1] - ay)


def simulate(distances, reach_margin, anchor_err, verbose=True,
             err_dir_deg=0.0):
    with open(os.path.join(PKG_ROOT, "config", "stationplan.yaml"),
              "r", encoding="utf-8") as fh:
        mapping = yaml.safe_load(fh)["stationplan_node"]["ros__parameters"]
    mapping = dict(mapping)
    mapping["candidate_distances"] = list(distances)
    mapping["reach_margin_m"] = float(reach_margin)
    reach, params = params_from_mapping(mapping)
    occ = from_map_yaml(
        os.path.join(REPO, "ranger_mini_v3_nav2", "maps", "lab.yaml"),
        unknown_is_occupied=bool(mapping["unknown_as_occupied"]),
        occupied_threshold=int(mapping["occupied_threshold"]),
        half_length=float(mapping["footprint_half_length"]),
        half_width=float(mapping["footprint_half_width"]))

    nodes_map = {nid: to_map(*xy) for nid, xy in NODES_TF.items()}
    remaining = sorted(NODES_TF)
    completed = set()
    stations_all = []
    replans = 0
    plan_fail = None
    robot = ROBOT

    while True:
        targets = tuple(
            _target(nid, nodes_map[nid]) for nid in remaining)
        task = TaskSpec(map_id="sim", frame_id="map",
                        destination=(TRUTH[0], TRUTH[1], NODE_Z),
                        nodes=targets, destination_yaw=TRUTH[2],
                        extent=EXTENT)
        res = plan_stations(task, robot, reach, params, occ)
        if not res.ok:
            plan_fail = res.message
            break
        round_unreachable = set()
        ex = anchor_err * math.cos(math.radians(err_dir_deg))
        ey = anchor_err * math.sin(math.radians(err_dir_deg))
        for st in res.stations:
            pose = Pose2D(st.x + ex, st.y + ey, st.yaw)
            done = []
            for nid in st.node_ids:
                r = arm_r(pose, nodes_map[nid])
                if ARM_R_MIN <= r <= ARM_R_MAX:
                    done.append(nid)
                else:
                    round_unreachable.add(nid)
            completed.update(done)
            stations_all.append((st, done,
                                 [(n, arm_r(pose, nodes_map[n]))
                                  for n in st.node_ids]))
            robot = Pose2D(st.x, st.y, st.yaw)
        pending = round_unreachable - completed
        if verbose:
            print("  计划: %s | 站 %d 个" % (res.message, len(res.stations)))
            for st, done, rs in stations_all[-len(res.stations):]:
                print("    站 (%.3f, %.3f, %.3f) 分配 %s 完成 %s r=%s"
                      % (st.x, st.y, st.yaw, list(st.node_ids), done,
                         ["%d:%.3f" % (n, r) for n, r in rs]))
        if not pending:
            break
        if replans >= MAX_REPLANS:
            plan_fail = "补站次数超过上限，剩余 %s" % sorted(pending)
            break
        replans += 1
        remaining = sorted(pending)
        if verbose:
            print("  第 %d 次补站：剩余 %s" % (replans, remaining))

    print("  => 站数=%d 完成=%s true_reach=%d/4 失败=%s"
          % (len(stations_all), sorted(completed), len(completed), plan_fail))
    return len(completed) == 4 and plan_fail is None


def _target(nid, xy):
    from ranger_mini_v3_stationplan.candidates import Target
    return Target(nid, xy[0], xy[1], NODE_Z)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sweep", action="store_true",
                    help="扫 8 个锚点误差方向 × 多个幅值")
    args = ap.parse_args()

    if args.sweep:
        cases = (
            ("现状环 margin=0", (0.70, 0.85, 0.95, 1.10), 0.0),
            ("现状环 margin=0.05", (0.70, 0.85, 0.95, 1.10), 0.05),
            ("现状环 margin=0.08", (0.70, 0.85, 0.95, 1.10), 0.08),
            ("加环1.25 margin=0.05", (0.70, 0.85, 0.95, 1.10, 1.25), 0.05),
            ("加环1.25 margin=0.08", (0.70, 0.85, 0.95, 1.10, 1.25), 0.08),
        )
        for label, dists, margin in cases:
            print("\n=== %s ===" % label)
            for mag in (0.00, 0.03, 0.05, 0.08):
                passes = 0
                dirs = (0,) if mag == 0.0 else range(0, 360, 45)
                for d in dirs:
                    ok = simulate(dists, margin, mag, verbose=False,
                                  err_dir_deg=float(d))
                    passes += 1 if ok else 0
                print("  anchor_err=%.2f m: %d/%d 方向 4/4"
                      % (mag, passes, len(list(dirs))))
        return

    cases = (
        ("现状 distances=[0.70,0.85,0.95,1.10] margin=0", (0.70, 0.85, 0.95, 1.10), 0.0),
        ("加环 1.25 margin=0", (0.70, 0.85, 0.95, 1.10, 1.25), 0.0),
        ("加环 1.25 margin=0.05", (0.70, 0.85, 0.95, 1.10, 1.25), 0.05),
        ("加环 1.25 margin=0.08", (0.70, 0.85, 0.95, 1.10, 1.25), 0.08),
        ("现状环 margin=0.05", (0.70, 0.85, 0.95, 1.10), 0.05),
    )
    for label, dists, margin in cases:
        print("\n=== %s (anchor_err=%.3f) ===" % (label, args.anchor_err))
        ok = simulate(dists, margin, args.anchor_err)
        print("  结论: %s" % ("PASS 4/4" if ok else "FAIL"))


if __name__ == "__main__":
    main()
