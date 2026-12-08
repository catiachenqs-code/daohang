#!/usr/bin/env python3
"""T4 单测：/arm/stowed 联锁零速、够不着节点补站、补站超上限失败、假机械臂几何判定。"""
from __future__ import annotations

import ast
import os

import pytest

from ranger_mini_v3_mission.fake_arm_logic import FakeArmConfig, FakeArmEvaluator
from ranger_mini_v3_mission.mission_logic import (
    DockOutcome,
    MissionConfig,
    MissionLogic,
    StationInfo,
    WorkOutcome,
)
from ranger_mini_v3_mission.taskmap_io import filter_taskmap_data


def _station(sid, node_ids=(1, 2)):
    return StationInfo(
        id=sid,
        nominal=(-0.9, 0.0, 0.0),
        tol_xy=0.08,
        tol_yaw=0.08,
        staging=(-1.5, 0.0, 0.0),
        node_ids=tuple(node_ids),
    )


def _locked_ok():
    """派工单 #18 第 2 项后 require_perception_lock 默认 True，成功站必须带锁定字段。"""
    return DockOutcome(True, perception_locked=True, perception_locked_ever=True)


def test_unstowed_arm_outputs_zero_vel_and_aborts_when_timeout():
    """机械臂没收起时输出零速，并阻止底盘启动直到超时安全中止。"""
    zero_calls = []
    dock_calls = []
    t_now = [0.0]

    def clock():
        return t_now[0]

    def fake_sleep(dt):
        t_now[0] += dt

    logic = MissionLogic(
        get_task_map=lambda: (True, "m1", {"nodes": [1, 2]}, "ok"),
        get_robot_pose=lambda: (-1.5, 0.0, 0.0),
        plan_stations=lambda _tm, _rp: (True, [_station(0, (1, 2))], 1.0, "ok"),
        dock=lambda s, a: (dock_calls.append((s.id, a)) or _locked_ok()),
        config=MissionConfig(arm_stow_timeout_s=0.30, arm_poll_interval_s=0.10),
        report_callback=lambda _r: None,
        is_arm_stowed=lambda: False,
        publish_zero_vel=lambda: zero_calls.append(1),
        sleep_fn=fake_sleep,
        clock_fn=clock,
    )
    report = logic.run()
    assert len(zero_calls) >= 2
    assert dock_calls == []
    assert report["completed"] is False
    assert report["abort_reason"] == "arm_not_stowed"


def test_unreachable_nodes_trigger_replan_and_succeed():
    """机械臂回报够不着节点后触发补站，补站完成后整体任务成功。"""
    dock_calls = []
    plan_inputs = []
    work_round = [0]

    base_map = {
        "map_id": "m1",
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

    def plan(tm, _rp):
        ids = tuple(n["id"] for n in tm["nodes"])
        plan_inputs.append(ids)
        return True, [_station(len(plan_inputs) - 1, ids)], 1.0, "ok"

    def work(station):
        work_round[0] += 1
        if work_round[0] == 1:
            return WorkOutcome(False, completed_node_ids=(1,), unreachable_node_ids=(2,), detail="node 2 far")
        return WorkOutcome(True, completed_node_ids=station.node_ids, unreachable_node_ids=(), detail="ok")

    logic = MissionLogic(
        get_task_map=lambda: (True, "m1", base_map, "ok"),
        get_robot_pose=lambda: (-1.5, 0.0, 0.0),
        plan_stations=plan,
        dock=lambda s, a: (dock_calls.append(s.id) or _locked_ok()),
        config=MissionConfig(max_replans=2),
        report_callback=lambda _r: None,
        work_at_station=work,
        is_arm_stowed=lambda: True,
        filter_task_map=filter_taskmap_data,
    )
    report = logic.run()
    assert report["completed"] is True
    assert report["replan_count"] == 1
    assert report["unreachable_node_ids"] == []
    assert plan_inputs == [(1, 2), (2,)]
    assert report["stations_planned"] == 2
    assert report["stations_succeeded"] == 2


def test_replan_exceeds_limit_reports_failure():
    """够不着节点反复存在、补站超过上限后必须上报失败。"""
    plan_inputs = []
    base_map = {
        "map_id": "m1",
        "frame_id": "target",
        "destination": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "extent": {"x": 0.58, "y": 0.58, "z": 0.52},
        "pitch_x": 0.29,
        "pitch_y": 0.29,
        "nodes": [
            {"id": 1, "position": {"x": -0.29, "y": -0.29, "z": 0.52},
             "approach": {"x": 0.0, "y": 0.0, "z": -1.0}, "state": 0, "confidence": 1.0},
            {"id": 9, "position": {"x": 5.0, "y": 0.0, "z": 0.52},
             "approach": {"x": 0.0, "y": 0.0, "z": -1.0}, "state": 0, "confidence": 1.0},
        ],
    }

    def plan(tm, _rp):
        ids = tuple(n["id"] for n in tm["nodes"])
        plan_inputs.append(ids)
        return True, [_station(0, ids)], 1.0, "ok"

    def work(_station):
        return WorkOutcome(False, completed_node_ids=(), unreachable_node_ids=(9,), detail="always far")

    logic = MissionLogic(
        get_task_map=lambda: (True, "m1", base_map, "ok"),
        get_robot_pose=lambda: (-1.5, 0.0, 0.0),
        plan_stations=plan,
        dock=lambda _s, _a: _locked_ok(),
        config=MissionConfig(max_replans=2),
        report_callback=lambda _r: None,
        work_at_station=work,
        is_arm_stowed=lambda: True,
        filter_task_map=filter_taskmap_data,
    )
    report = logic.run()
    assert report["completed"] is False
    assert report["abort_reason"] == "max_replans_exceeded"
    assert report["replan_count"] == 2
    assert report["unreachable_node_ids"] == [9]
    assert len(plan_inputs) == 3  # 初始 1 次 + 补站 2 次


def test_fake_arm_evaluator_geometry_and_fail_once():
    ev = FakeArmEvaluator(FakeArmConfig(
        arm_offset_x=0.25, r_min=0.40, r_max=1.15, fail_once_node_ids=(2,),
    ))
    nodes = [(1, 0.0, 0.0, 0.5), (2, 0.1, 0.0, 0.5), (3, 1.5, 0.0, 0.5)]
    # target 在 base_link 前方 0.90 m；node 1 距臂基座 0.65 m（可达），node 2 fail_once，node 3 2.15 m（不可达）
    r1 = ev.evaluate((0.90, 0.0, 0.0), nodes)
    assert not r1.success
    assert r1.completed_node_ids == (1,)
    assert r1.unreachable_node_ids == (2, 3)

    # 第二次仅评估 node 2，fail_once 已触发过，本次可达成功
    r2 = ev.evaluate((0.90, 0.0, 0.0), [(2, 0.1, 0.0, 0.5)])
    assert r2.success
    assert r2.completed_node_ids == (2,)
    assert r2.unreachable_node_ids == ()


def test_mission_manager_wires_work_feedback_callback():
    mgr_path = os.path.abspath(
        os.path.join(
            os.path.dirname(__file__),
            "..",
            "ranger_mini_v3_mission",
            "mission_manager.py",
        )
    )
    with open(mgr_path, "r", encoding="utf-8") as handle:
        src = handle.read()
    tree = ast.parse(src)

    work_send_has_cb = False
    read_attrs = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if (node.func.attr == "send_goal_async"
                    and isinstance(node.func.value, ast.Attribute)
                    and node.func.value.attr == "_work_client"):
                for kw in node.keywords:
                    if (kw.arg == "feedback_callback"
                            and isinstance(kw.value, ast.Attribute)
                            and kw.value.attr == "_on_work_feedback"):
                        work_send_has_cb = True
        if isinstance(node, ast.FunctionDef) and node.name == "_on_work_feedback":
            for sub in ast.walk(node):
                if isinstance(sub, ast.Attribute):
                    read_attrs.add(sub.attr)

    assert work_send_has_cb, "_work_client.send_goal_async 未传 feedback_callback=self._on_work_feedback"
    assert {"progress", "completed_count", "total_count", "current_stage"} <= read_attrs
