#!/usr/bin/env python3
"""派工单 #18 第 1 项：感知锁定后**锁定系重排站**单测（纯 Python，零 ROS / 零 Gazebo）。

背景（M2-4 站 1 实锤）：排站发生在 t=1796735545.01（先验系），感知锁定在
t=1796735563.39（晚 18.4 s）。先验系墙距 0.8611 m PASS、锁定系 0.6321 m FAIL
（需求 0.6524 m）→ "规划保证"与"物理安全"脱节，站 1 撞隔断墙（PolygonStop 1）。

本文件验证的契约：
1. 任务开始时感知未锁定 → 首轮按先验系排站；
2. 感知首次锁定（False→True）后、**每次 attempt 发出前**立即用锁定系重排
   "当前站 + 未执行站位"，先验系旧站位被剔除，**绝不**在锁定系下继续执行；
3. 锁定系重排失败 → 任务**中止**（fail-safe），绝不退回执行先验系站位；
4. 重排后未覆盖的剩余节点交给既有补站机制（同样在锁定系下重排）。
"""

from __future__ import annotations

import math

import pytest

from ranger_mini_v3_mission.mission_logic import (
    DockOutcome,
    MissionConfig,
    MissionLogic,
    StationInfo,
)
from ranger_mini_v3_mission.taskmap_io import filter_taskmap_data

# M2-4 实测扰动先验：+0.30 m / +15°
PRIOR_DX = 0.30
PRIOR_DYAW = math.radians(15.0)


def _base_map():
    return {
        "map_id": "m2_4",
        "frame_id": "target",
        "destination": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "extent": {"x": 0.58, "y": 0.58, "z": 0.52},
        "pitch_x": 0.29,
        "pitch_y": 0.29,
        "nodes": [
            {"id": 1, "position": {"x": -0.29, "y": -0.29, "z": 0.52},
             "approach": {"x": 0.0, "y": 0.0, "z": -1.0}, "state": 0, "confidence": 1.0},
            {"id": 2, "position": {"x": 0.29, "y": 0.29, "z": 0.52},
             "approach": {"x": 0.0, "y": 0.0, "z": -1.0}, "state": 0, "confidence": 1.0},
        ],
    }


def _station(sid, nominal, node_ids):
    """构造一个站位；staging = 沿车头反方向后退 0.6 m。"""
    x, y, yaw = nominal
    return StationInfo(
        id=sid,
        nominal=(x, y, yaw),
        tol_xy=0.08,
        tol_yaw=0.08,
        staging=(x - 0.6 * math.cos(yaw), y - 0.6 * math.sin(yaw), yaw),
        node_ids=tuple(node_ids),
    )


def _perturb(nominal):
    """把锁定系真值站位按 +0.30 m / +15° 扰动成"先验系站位"（M2-4 口径）。"""
    x, y, yaw = nominal
    return (x + PRIOR_DX, y, yaw + PRIOR_DYAW)


# 锁定系（真值）站位
LOCKED_0 = (0.00, 0.00, 0.0)
LOCKED_1 = (0.58, 0.00, 0.0)


def _make_logic(plan, dock, locked, *, config=None, base_map=None):
    return MissionLogic(
        get_task_map=lambda: (True, "m2_4", base_map or _base_map(), "ok"),
        get_robot_pose=lambda: (-1.5, 0.0, 0.0),
        plan_stations=plan,
        dock=dock,
        config=config or MissionConfig(max_retries=0, max_replans=2),
        report_callback=lambda _r: None,
        is_perception_locked=lambda: locked["v"],
        filter_task_map=filter_taskmap_data,
    )


def test_lock_during_travel_replans_and_drops_prior_stations():
    """核心用例：先验偏差排站 → 行驶中感知锁定 → 锁定系重排、剔除不安全旧站位。"""
    base_map = _base_map()
    locked = {"v": False}
    plan_inputs = []
    dock_calls = []
    plan_calls = {"n": 0}

    def plan(tm, _rp):
        plan_calls["n"] += 1
        ids = tuple(int(n["id"]) for n in tm["nodes"])
        plan_inputs.append(ids)
        if plan_calls["n"] == 1:
            # 首轮：感知未锁定 → 先验系站位（站 11 在锁定系下墙距不足）
            return True, [_station(10, _perturb(LOCKED_0), (1,)),
                          _station(11, _perturb(LOCKED_1), (2,))], 1.0, "prior"
        # 锁定系重排：只剩未完成节点 2
        return True, [_station(21, LOCKED_1, (2,))], 1.0, "locked"

    def dock(station, _attempt):
        dock_calls.append(station.id)
        if station.id == 10:
            # 行驶/对接站 0 期间感知完成锁定（对应 M2-4 的 18.4 s 延迟）
            locked["v"] = True
        return DockOutcome(True, duration_s=1.0, perception_locked=True,
                           perception_locked_ever=True)

    report = _make_logic(plan, dock, locked, base_map=base_map).run()

    # 先验系站 11（锁定系下墙距 0.6321 m < 0.6524 m）绝不能被执行
    assert 11 not in dock_calls
    assert dock_calls == [10, 21]
    assert plan_inputs == [(1, 2), (2,)]
    assert report["lock_replan_count"] == 1
    event = report["lock_replan_events"][0]
    assert event["trigger"] == "perception_locked"
    assert event["dropped_station_ids"] == [11]
    assert event["new_station_ids"] == [21]
    assert event["remaining_node_ids"] == [2]
    assert report["replan_on_perception_lock"] is True
    assert report["completed"] is True
    assert report["stations_succeeded"] == 2


def test_lock_before_first_attempt_replaces_all_prior_stations():
    """锁定发生在排站之后、首次 attempt 之前 → 当前站 + 未执行站位全部重排。"""
    locked = {"v": False}
    dock_calls = []
    plan_calls = {"n": 0}

    def plan(tm, _rp):
        plan_calls["n"] += 1
        ids = tuple(int(n["id"]) for n in tm["nodes"])
        if plan_calls["n"] == 1:
            locked["v"] = True          # 排完站、尚未发车时完成锁定
            return True, [_station(10, _perturb(LOCKED_0), (1,)),
                          _station(11, _perturb(LOCKED_1), (2,))], 1.0, "prior"
        return True, [_station(20, LOCKED_0, (1,)),
                      _station(21, LOCKED_1, (2,))], 1.0, "locked"

    def dock(station, _attempt):
        dock_calls.append(station.id)
        return DockOutcome(True, perception_locked=True, perception_locked_ever=True)

    report = _make_logic(plan, dock, locked).run()

    assert dock_calls == [20, 21]          # 先验系 10/11 全部作废
    assert report["lock_replan_events"][0]["dropped_station_ids"] == [10, 11]
    assert report["lock_replan_count"] == 1
    assert report["completed"] is True


def test_lock_replan_failure_aborts_without_docking_prior_station():
    """fail-safe：锁定系重排失败 → 立即中止，绝不执行先验系站位（否则撞墙）。"""
    locked = {"v": False}
    dock_calls = []
    plan_calls = {"n": 0}

    def plan(_tm, _rp):
        plan_calls["n"] += 1
        if plan_calls["n"] == 1:
            locked["v"] = True
            return True, [_station(10, _perturb(LOCKED_0), (1,))], 1.0, "prior"
        # 锁定系下无可行站位（墙距不足）→ 规划失败
        return False, [], 0.0, "no safe station in locked frame"

    def dock(station, _attempt):
        dock_calls.append(station.id)
        return DockOutcome(True)

    report = _make_logic(plan, dock, locked).run()

    assert dock_calls == []                      # 一个站都没发出去
    assert report["completed"] is False
    assert report["abort_reason"] == "lock_replan_failed"
    assert "拒绝继续执行先验系站位" in report["error"]
    assert report["stations_succeeded"] == 0


def test_lock_replan_empty_plan_aborts():
    """锁定系重排返回空计划同样按 fail-safe 中止（空计划 ≠ 可以继续跑旧站位）。"""
    locked = {"v": False}
    plan_calls = {"n": 0}

    def plan(_tm, _rp):
        plan_calls["n"] += 1
        if plan_calls["n"] == 1:
            locked["v"] = True
            return True, [_station(10, _perturb(LOCKED_0), (1,))], 1.0, "prior"
        return True, [], 0.0, "empty"

    report = _make_logic(plan, lambda _s, _a: DockOutcome(True), locked).run()
    assert report["completed"] is False
    assert report["abort_reason"] == "lock_replan_failed"


def test_no_replan_when_locked_before_mission_start():
    """任务开始时感知已锁定 → 首轮排站即锁定系，不产生多余的重排。"""
    locked = {"v": True}
    plan_inputs = []
    dock_calls = []

    def plan(tm, _rp):
        plan_inputs.append(tuple(int(n["id"]) for n in tm["nodes"]))
        return True, [_station(20, LOCKED_0, (1,)), _station(21, LOCKED_1, (2,))], 1.0, "locked"

    def dock(station, _attempt):
        dock_calls.append(station.id)
        return DockOutcome(True, perception_locked=True, perception_locked_ever=True)

    report = _make_logic(plan, dock, locked).run()

    assert len(plan_inputs) == 1
    assert dock_calls == [20, 21]
    assert report["lock_replan_count"] == 0
    assert report["lock_replan_events"] == []
    assert report["completed"] is True


def test_replan_disabled_reproduces_old_m2_4_behavior():
    """开关关闭时保留 M2-4 站 1 的旧行为（仅用于复现，不可上车）。"""
    locked = {"v": False}
    dock_calls = []
    plan_calls = {"n": 0}

    def plan(_tm, _rp):
        plan_calls["n"] += 1
        if plan_calls["n"] == 1:
            return True, [_station(10, _perturb(LOCKED_0), (1,)),
                          _station(11, _perturb(LOCKED_1), (2,))], 1.0, "prior"
        raise AssertionError("关闭开关后不应触发锁定系重排")

    def dock(station, _attempt):
        dock_calls.append(station.id)
        locked["v"] = True
        return DockOutcome(True, perception_locked=True, perception_locked_ever=True)

    cfg = MissionConfig(max_retries=0, replan_on_perception_lock=False)
    report = _make_logic(plan, dock, locked, config=cfg).run()

    assert dock_calls == [10, 11]          # 旧行为：先验系站位照跑
    assert report["replan_on_perception_lock"] is False
    assert report["lock_replan_count"] == 0


def test_nodes_uncovered_by_lock_replan_fall_into_replan_round():
    """锁定系重排后没覆盖的剩余节点 → 走既有补站机制（仍在锁定系下重排）。"""
    locked = {"v": False}
    plan_inputs = []
    dock_calls = []
    plan_calls = {"n": 0}

    def plan(tm, _rp):
        plan_calls["n"] += 1
        ids = tuple(int(n["id"]) for n in tm["nodes"])
        plan_inputs.append(ids)
        if plan_calls["n"] == 1:
            locked["v"] = True
            return True, [_station(10, _perturb(LOCKED_0), (1,)),
                          _station(11, _perturb(LOCKED_1), (2,))], 1.0, "prior"
        if plan_calls["n"] == 2:
            # 锁定系重排只覆盖到节点 1（节点 2 暂时够不着）
            return True, [_station(20, LOCKED_0, (1,))], 0.5, "locked partial"
        return True, [_station(22, LOCKED_1, ids)], 1.0, "locked replan"

    def dock(station, _attempt):
        dock_calls.append(station.id)
        return DockOutcome(True, perception_locked=True, perception_locked_ever=True)

    report = _make_logic(plan, dock, locked).run()

    assert plan_inputs == [(1, 2), (1, 2), (2,)]
    assert dock_calls == [20, 22]
    assert report["lock_replan_count"] == 1
    assert report["replan_count"] == 1
    assert report["unreachable_node_ids"] == []
    assert report["completed"] is True


def test_config_rejects_non_bool_replan_switch():
    with pytest.raises(ValueError):
        MissionConfig(replan_on_perception_lock="yes")
