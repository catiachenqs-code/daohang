#!/usr/bin/env python3
"""mission_logic 单测：成功/重试/skip/abort/碰撞/取消/空计划。"""

import pytest

from ranger_mini_v3_mission.mission_logic import (DockOutcome, MissionConfig,
                                                  MissionLogic, StationInfo,
                                                  FAIL_ABORTED, FAIL_COLLISION,
                                                  FAIL_TIMEOUT)


def station(sid):
    return StationInfo(id=sid, nominal=(float(sid), 0.0, 0.0),
                       tol_xy=0.05, tol_yaw=0.05,
                       staging=(float(sid) - 0.6, 0.0, 0.0))


class Harness:
    """用假回调驱动 MissionLogic；dock_fn(station, attempt, logic) -> DockOutcome。"""

    def __init__(self, stations, dock_fn, config, map_ok=True, robot=(0.0, 0.0, 0.0)):
        self.reports = []
        self.calls = []
        self._dock_fn = dock_fn
        self._map_ok = map_ok
        self._robot = robot
        self.logic = MissionLogic(
            get_task_map=self._get_map,
            get_robot_pose=lambda: self._robot,
            plan_stations=self._plan,
            dock=self._dock,
            config=config,
            report_callback=self.reports.append,
        )
        self._stations = stations

    def _get_map(self):
        if not self._map_ok:
            return False, '', None, 'boom'
        return True, 'map_x', object(), 'ok'

    def _plan(self, _task_map, _robot_pose):
        return True, self._stations, (1.0 if self._stations else 0.0), 'ok'

    def _dock(self, station_info, attempt):
        self.calls.append((station_info.id, attempt))
        return self._dock_fn(station_info, attempt, self.logic)

    def run(self):
        report = self.logic.run()
        assert self.reports == [report]
        return report


def _ok(_station_info, _attempt, _logic):
    # 派工单 #18 第 2 项：require_perception_lock 默认 True，成功站必须带锁定字段，
    # 否则会被严格门控判 FAIL_TARGET_LOST（这正是实车红线）。
    return DockOutcome(True, duration_s=0.5, anchor_err_pos=0.01, anchor_err_yaw=0.02,
                       perception_locked=True, perception_locked_ever=True)


def test_all_stations_succeed():
    h = Harness([station(1), station(2)], _ok, MissionConfig(max_retries=1))
    report = h.run()
    assert h.calls == [(1, 1), (2, 1)]
    assert report['completed'] is True
    assert report['stations_planned'] == 2
    assert report['stations_succeeded'] == 2
    assert report['abort_reason'] == ''
    assert len(report['results']) == 2
    assert report['results'][0]['station_id'] == 1
    assert report['results'][0]['attempts'] == 1
    assert report['results'][0]['anchor_err_pos'] == pytest.approx(0.01)
    assert report['results'][0]['truth_anchor_err_pos'] is None


def test_retry_then_success():
    def dock(s, attempt, _logic):
        if s.id == 1 and attempt == 1:
            return DockOutcome(False, FAIL_TIMEOUT, detail='first try')
        return DockOutcome(True, perception_locked=True, perception_locked_ever=True)

    h = Harness([station(1)], dock, MissionConfig(max_retries=1))
    report = h.run()
    assert h.calls == [(1, 1), (1, 2)]
    assert report['completed'] is True
    assert report['stations_succeeded'] == 1
    assert report['results'][0]['attempts'] == 2
    assert report['results'][0]['failure_reason'] == 0


def test_retry_exhausted_skip_continues():
    def dock(s, _attempt, _logic):
        if s.id == 1:
            return DockOutcome(False, FAIL_TIMEOUT, detail='always')
        return DockOutcome(True, perception_locked=True, perception_locked_ever=True)

    h = Harness([station(1), station(2)], dock,
                MissionConfig(max_retries=1, on_fail='skip'))
    report = h.run()
    assert h.calls == [(1, 1), (1, 2), (2, 1)]
    assert report['completed'] is True
    assert report['stations_planned'] == 2
    assert report['stations_succeeded'] == 1
    assert report['results'][0]['success'] is False
    assert report['results'][0]['failure_name'] == 'FAIL_TIMEOUT'
    assert report['results'][0]['attempts'] == 2
    assert report['results'][1]['success'] is True


def test_retry_exhausted_abort_stops_mission():
    def dock(_s, _attempt, _logic):
        return DockOutcome(False, FAIL_TIMEOUT)

    h = Harness([station(1), station(2)], dock,
                MissionConfig(max_retries=1, on_fail='abort'))
    report = h.run()
    assert h.calls == [(1, 1), (1, 2)]
    assert report['completed'] is False
    assert report['stations_succeeded'] == 0
    assert len(report['results']) == 1
    assert report['abort_reason'] == 'station_failed:1'


def test_collision_aborts_without_retry_even_if_skip():
    def dock(_s, _attempt, _logic):
        return DockOutcome(False, FAIL_COLLISION, detail='hit')

    h = Harness([station(1), station(2)], dock,
                MissionConfig(max_retries=3, on_fail='skip'))
    report = h.run()
    assert h.calls == [(1, 1)]
    assert report['completed'] is False
    assert report['abort_reason'] == 'collision'
    assert report['results'][0]['failure_name'] == 'FAIL_COLLISION'


def test_cancel_during_dock():
    def dock(_s, _attempt, logic):
        logic.cancel()
        return DockOutcome(False, FAIL_ABORTED, detail='cancelled')

    h = Harness([station(1), station(2)], dock, MissionConfig(max_retries=2))
    report = h.run()
    assert h.calls == [(1, 1)]
    assert report['completed'] is False
    assert report['abort_reason'] == 'cancelled'
    assert report['stations_succeeded'] == 0
    assert len(report['results']) == 1


def test_cancel_before_start():
    h = Harness([station(1)], _ok, MissionConfig())
    h.logic.cancel()
    report = h.run()
    assert h.calls == []
    assert report['completed'] is False
    assert report['abort_reason'] == 'cancelled'


def test_empty_plan_completes():
    h = Harness([], _ok, MissionConfig())
    report = h.run()
    assert h.calls == []
    assert report['completed'] is True
    assert report['stations_planned'] == 0
    assert report['stations_succeeded'] == 0
    assert report['results'] == []


def test_get_task_map_failure():
    h = Harness([station(1)], _ok, MissionConfig(), map_ok=False)
    report = h.run()
    assert h.calls == []
    assert report['completed'] is False
    assert report['abort_reason'] == 'get_task_map_failed'
    assert 'boom' in report['error']


def test_missing_robot_pose():
    h = Harness([station(1)], _ok, MissionConfig(), robot=None)
    report = h.run()
    assert h.calls == []
    assert report['completed'] is False
    assert report['abort_reason'] == 'no_robot_pose'


@pytest.mark.parametrize('kwargs', [
    {'max_retries': -1},
    {'on_fail': 'ignore'},
])
def test_invalid_config_rejected(kwargs):
    with pytest.raises(ValueError):
        MissionConfig(**kwargs)
