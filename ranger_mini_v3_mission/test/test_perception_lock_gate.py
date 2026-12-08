#!/usr/bin/env python3
"""派工单 #14 第 3 项：感知锁定可观测性 / 严格门控 单测。

红线：未锁定时 docking 靠先验 TF 判“对接成功”，必须显式暴露，禁止静默降级。
"""

import pytest

from ranger_mini_v3_mission.mission_logic import (DockOutcome, MissionConfig,
                                                  MissionLogic, StationInfo,
                                                  FAIL_NONE, FAIL_TARGET_LOST)


def station(sid):
    return StationInfo(id=sid, nominal=(float(sid), 0.0, 0.0),
                       tol_xy=0.05, tol_yaw=0.05,
                       staging=(float(sid) - 0.6, 0.0, 0.0))


class Harness:
    def __init__(self, stations, dock_fn, config):
        self.reports = []
        self.calls = []
        self._dock_fn = dock_fn
        self.logic = MissionLogic(
            get_task_map=lambda: (True, 'map_x', object(), 'ok'),
            get_robot_pose=lambda: (0.0, 0.0, 0.0),
            plan_stations=lambda _tm, _rp: (True, stations, 1.0, 'ok'),
            dock=self._dock,
            config=config,
            report_callback=self.reports.append,
        )

    def _dock(self, station_info, attempt):
        self.calls.append((station_info.id, attempt))
        return self._dock_fn(station_info, attempt, self.logic)

    def run(self):
        report = self.logic.run()
        assert self.reports == [report]
        return report


def _ok_locked(_s, _a, _l):
    return DockOutcome(True, duration_s=0.5, anchor_err_pos=0.01,
                       anchor_err_yaw=0.02,
                       perception_locked=True, perception_locked_ever=True,
                       perception_lock_age_s=0.02)


def _ok_unlocked(_s, _a, _l):
    """对接判成功，但感知从未锁定（靠先验 TF）——M2-2 实跑就是这个形态。"""
    return DockOutcome(True, duration_s=0.5, anchor_err_pos=0.066,
                       anchor_err_yaw=0.01,
                       perception_locked=False, perception_locked_ever=False,
                       perception_lock_age_s=0.05)


# ---- 报告字段 -----------------------------------------------------------
def test_locked_station_reports_locked():
    report = Harness([station(1)], _ok_locked, MissionConfig()).run()
    entry = report['results'][0]
    assert entry['success'] is True
    assert entry['perception_locked'] is True
    assert entry['perception_locked_ever'] is True
    assert entry['perception_lock_age_s'] == pytest.approx(0.02)
    assert entry['degraded_prior_only'] is False
    assert report['stations_degraded_prior_only'] == 0
    assert report['perception_locked_all'] is True
    # 派工单 #18 第 2 项：dataclass 默认值统一为严格门控（与 ROS 侧一致）
    assert report['require_perception_lock'] is True


def test_unlocked_success_is_flagged_not_silent():
    """核心红线：成功但未锁定 → 必须打降级标记，且顶层汇总可见。

    派工单 #18 第 2 项后默认是严格门控，这里显式关掉门控只验"记录+告警"语义。
    """
    cfg = MissionConfig(require_perception_lock=False)
    report = Harness([station(1), station(2)], _ok_unlocked, cfg).run()
    for entry in report['results']:
        assert entry['success'] is True           # 关闭门控时不改变成功判定
        assert entry['perception_locked'] is False
        assert entry['perception_locked_ever'] is False
        assert entry['degraded_prior_only'] is True
    assert report['stations_degraded_prior_only'] == 2
    assert report['perception_locked_all'] is False
    assert report['stations_succeeded'] == 2


def test_locked_ever_but_lost_at_end_is_not_degraded():
    """对接期间锁定过、收尾时标志掉了 → 不算先验降级（ever 口径）。"""
    def _fn(_s, _a, _l):
        return DockOutcome(True, perception_locked=False,
                           perception_locked_ever=True, perception_lock_age_s=1.5)
    report = Harness([station(1)], _fn, MissionConfig()).run()
    entry = report['results'][0]
    assert entry['degraded_prior_only'] is False
    assert entry['perception_locked'] is False
    assert entry['perception_locked_ever'] is True
    assert report['stations_degraded_prior_only'] == 0


def test_mixed_stations_summary():
    def _fn(s, _a, _l):
        if s.id == 1:
            return _ok_locked(s, _a, _l)
        return _ok_unlocked(s, _a, _l)
    cfg = MissionConfig(require_perception_lock=False)
    report = Harness([station(1), station(2)], _fn, cfg).run()
    assert report['results'][0]['degraded_prior_only'] is False
    assert report['results'][1]['degraded_prior_only'] is True
    assert report['stations_degraded_prior_only'] == 1
    assert report['perception_locked_all'] is False


# ---- 严格门控 -----------------------------------------------------------
def test_strict_gate_rejects_unlocked_success():
    report = Harness([station(1)], _ok_unlocked,
                     MissionConfig(max_retries=0,
                                   require_perception_lock=True)).run()
    entry = report['results'][0]
    assert entry['success'] is False
    assert entry['failure_reason'] == FAIL_TARGET_LOST
    assert entry['failure_name'] == 'FAIL_TARGET_LOST'
    assert '严格门控拒收' in entry['detail']
    assert report['stations_succeeded'] == 0
    assert report['require_perception_lock'] is True


def test_strict_gate_keeps_locked_success():
    report = Harness([station(1)], _ok_locked,
                     MissionConfig(require_perception_lock=True)).run()
    entry = report['results'][0]
    assert entry['success'] is True
    assert entry['failure_reason'] == FAIL_NONE
    assert report['stations_succeeded'] == 1


def test_strict_gate_retries_then_gives_up():
    """严格门控下未锁定会被拒收 → 触发重试；重试仍不锁定则该站失败。"""
    report = Harness([station(1)], _ok_unlocked,
                     MissionConfig(max_retries=1,
                                   require_perception_lock=True)).run()
    assert report['results'][0]['attempts'] == 2
    assert report['results'][0]['success'] is False
    assert report['stations_succeeded'] == 0


def test_strict_gate_does_not_touch_failed_station():
    """本来就失败的站不因门控改判（失败不涉及先验降级）。"""
    def _fn(_s, _a, _l):
        return DockOutcome(False, 6, detail='FAIL_STAGING',
                           perception_locked=False, perception_locked_ever=False)
    report = Harness([station(1)], _fn,
                     MissionConfig(max_retries=0,
                                   require_perception_lock=True)).run()
    entry = report['results'][0]
    assert entry['failure_reason'] == 6
    assert entry['degraded_prior_only'] is False
    assert '严格门控拒收' not in entry['detail']


def test_default_is_strict():
    """派工单 #18 第 2 项：dataclass 默认值必须与 ROS 侧一致（严格门控）。

    旧的"默认只记录不拒收"已作废 —— 未锁定静默判成功是实车红线。
    需要旧行为时必须显式传 require_perception_lock=False。
    """
    cfg = MissionConfig()
    assert cfg.require_perception_lock is True
    report = Harness([station(1)], _ok_unlocked,
                     MissionConfig(max_retries=0)).run()
    assert report['results'][0]['success'] is False
    assert report['results'][0]['failure_reason'] == FAIL_TARGET_LOST


def test_record_only_still_available_explicitly():
    """显式关闭严格门控时保留"只记录+告警"的旧语义（用于复现 M2-2 现象）。"""
    report = Harness([station(1)], _ok_unlocked,
                     MissionConfig(require_perception_lock=False)).run()
    assert report['results'][0]['success'] is True
    assert report['results'][0]['degraded_prior_only'] is True


def test_config_rejects_non_bool():
    with pytest.raises(ValueError):
        MissionConfig(require_perception_lock='yes')
    with pytest.raises(ValueError):
        MissionConfig(replan_on_perception_lock='yes')


def test_outcome_defaults_are_safe():
    """老代码构造 DockOutcome（不带锁定字段）不得被判成降级成功以外的怪状态。"""
    o = DockOutcome(True)
    assert o.perception_locked is None
    assert o.perception_locked_ever is False
    assert o.perception_lock_age_s is None
    assert o.degraded_prior_only is False   # 由门控函数填充，不在构造期
