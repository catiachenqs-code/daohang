#!/usr/bin/env python3
"""任务状态机纯逻辑：GetTaskMap -> PlanStations -> 逐站 DockToStation -> 汇总。

不 import rclpy / ROS 消息。与 ROS 的耦合通过回调注入：
    get_task_map() -> (ok, map_id, task_map, message)
    get_robot_pose() -> (x, y, yaw) 或 None
    plan_stations(task_map, robot_pose) -> (ok, [StationInfo], coverage, message)
    dock(station, attempt) -> DockOutcome
    report_callback(report_dict) -> None

失败策略：每站最多尝试 1+max_retries 次；仍失败时 on_fail='skip' 继续下一站，
'abort' 终止。FAIL_COLLISION 一律不重试并中止整个任务。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Callable, Optional, Tuple

# 与 ranger_mini_v3_interfaces/msg/DockingResult.msg 的常量保持一致。
FAIL_NONE = 0
FAIL_TIMEOUT = 1
FAIL_TARGET_LOST = 2
FAIL_OUT_OF_TOLERANCE = 3
FAIL_COLLISION = 4
FAIL_ABORTED = 5
FAIL_STAGING = 6
FAIL_INVALID_GOAL = 7

FAILURE_NAMES = {
    FAIL_NONE: 'FAIL_NONE',
    FAIL_TIMEOUT: 'FAIL_TIMEOUT',
    FAIL_TARGET_LOST: 'FAIL_TARGET_LOST',
    FAIL_OUT_OF_TOLERANCE: 'FAIL_OUT_OF_TOLERANCE',
    FAIL_COLLISION: 'FAIL_COLLISION',
    FAIL_ABORTED: 'FAIL_ABORTED',
    FAIL_STAGING: 'FAIL_STAGING',
    FAIL_INVALID_GOAL: 'FAIL_INVALID_GOAL',
}


@dataclass
class StationInfo:
    """任务层关心的站位字段（从 StationPlan 消息抽出，保持 ROS 无关）。"""
    id: int
    nominal: Tuple[float, float, float]          # (x, y, yaw)，map 系
    tol_xy: float = 0.05
    tol_yaw: float = 0.05
    staging: Optional[Tuple[float, float, float]] = None
    node_ids: Tuple[int, ...] = ()


@dataclass
class DockOutcome:
    """一次 DockToStation 尝试的结果。"""
    success: bool
    failure_reason: int = FAIL_NONE
    duration_s: float = 0.0
    detail: str = ''
    final_pose: Optional[Tuple[float, float, float]] = None
    final_pose_frame: str = ''
    anchor_err_pos: float = 0.0
    anchor_err_yaw: float = 0.0
    truth_anchor_err_pos: Optional[float] = None
    truth_anchor_err_yaw: Optional[float] = None
    attempts: int = 1
    # ---- 感知锁定可观测性（派工单 #14 第 3 项）----
    # 未锁定时 docking 靠 targetperception 广播的**先验 TF** 判“对接成功”，
    # anchor_err_* 反映的是“先验 vs 实际停靠”，不代表目标被真正看见。
    # 实车安全红线：必须显式暴露，绝不允许静默降级。
    perception_locked: Optional[bool] = None       # 对接完成时刻的最新锁定标志
    perception_locked_ever: bool = False           # 本次对接期间是否曾经锁定
    perception_lock_age_s: Optional[float] = None  # 锁定标志消息年龄（秒）
    degraded_prior_only: bool = False              # 成功但感知未锁定 → 先验降级


@dataclass
class WorkOutcome:
    """一次 WorkAtStation 机械臂作业的结果。"""
    success: bool
    completed_node_ids: Tuple[int, ...] = ()
    unreachable_node_ids: Tuple[int, ...] = ()
    detail: str = ''


@dataclass
class MissionConfig:
    max_retries: int = 1
    on_fail: str = 'skip'          # 'skip' | 'abort'
    abort_on_collision: bool = True
    max_replans: int = 2
    arm_stow_timeout_s: float = 10.0
    arm_poll_interval_s: float = 0.05
    # 派工单 #14 第 3 项：严格门控开关。
    # False（默认）= 只记录 + 告警，保持现有行为（仿真回归不受影响）；
    # True  = 对接成功但感知从未锁定时**拒收**该站（判 FAIL_TARGET_LOST），
    #         实车建议打开，防止未锁定时静默判成功。
    require_perception_lock: bool = False

    def __post_init__(self):
        if self.max_retries < 0:
            raise ValueError('max_retries 不能为负：%r' % (self.max_retries,))
        if self.on_fail not in ('skip', 'abort'):
            raise ValueError("on_fail 只能是 'skip' 或 'abort'，实际为 %r" % (self.on_fail,))
        if self.max_replans < 0:
            raise ValueError('max_replans 不能为负：%r' % (self.max_replans,))
        if self.arm_stow_timeout_s < 0.0:
            raise ValueError('arm_stow_timeout_s 不能为负：%r' % (self.arm_stow_timeout_s,))
        if not isinstance(self.require_perception_lock, bool):
            raise ValueError('require_perception_lock 必须是 bool：%r'
                             % (self.require_perception_lock,))


def _pose_dict(pose):
    if pose is None:
        return None
    x, y, yaw = pose
    return {'x': float(x), 'y': float(y), 'yaw': float(yaw)}


def _now_iso():
    return datetime.now(timezone.utc).astimezone().isoformat(timespec='seconds')


class MissionLogic:
    """同步执行一次任务的纯逻辑状态机；由节点放到工作线程里跑。"""

    def __init__(self, get_task_map: Callable, get_robot_pose: Callable,
                 plan_stations: Callable, dock: Callable,
                 config: MissionConfig, report_callback: Callable,
                 log: Optional[Callable] = None,
                 work_at_station: Optional[Callable] = None,
                 is_arm_stowed: Optional[Callable] = None,
                 publish_zero_vel: Optional[Callable] = None,
                 filter_task_map: Optional[Callable] = None,
                 sleep_fn: Callable = time.sleep,
                 clock_fn: Callable = time.monotonic):
        self._get_task_map = get_task_map
        self._get_robot_pose = get_robot_pose
        self._plan_stations = plan_stations
        self._dock = dock
        self._config = config
        self._report_callback = report_callback
        self._log = log or (lambda _msg: None)
        self._work_at_station = work_at_station
        self._is_arm_stowed = is_arm_stowed
        self._publish_zero_vel = publish_zero_vel
        self._filter_task_map = filter_task_map
        self._sleep = sleep_fn
        self._clock = clock_fn
        self._cancel_event = threading.Event()

    # ---- 取消 ----------------------------------------------------------
    def cancel(self):
        """请求取消；正在阻塞的 dock 由节点侧取消动作目标。"""
        self._cancel_event.set()

    def is_cancelled(self):
        return self._cancel_event.is_set()

    def _wait_for_arm_stowed(self) -> Tuple[bool, str]:
        """检查机械臂是否收起；未收起时立即发零速并等待，超时返回失败。"""
        if self._is_arm_stowed is None:
            return True, ''
        if self._is_arm_stowed():
            return True, ''
        if self._publish_zero_vel is not None:
            self._publish_zero_vel()
        deadline = self._clock() + self._config.arm_stow_timeout_s
        while not self._is_arm_stowed():
            if self._publish_zero_vel is not None:
                self._publish_zero_vel()
            if self.is_cancelled():
                return False, 'cancelled'
            if self._clock() >= deadline:
                return False, 'arm_not_stowed'
            self._sleep(self._config.arm_poll_interval_s)
        return True, ''

    # ---- 主流程 --------------------------------------------------------
    def run(self):
        """执行任务，返回并回调报告 dict（字段均可 JSON 序列化）。"""
        started = self._clock()
        report = {
            'map_id': '',
            'completed': False,
            'stations_planned': 0,
            'stations_succeeded': 0,
            'plan_coverage': 0.0,
            'total_duration_s': 0.0,
            'results': [],
            'abort_reason': '',
            'error': '',
            'replan_count': 0,
            'unreachable_node_ids': [],
            # 派工单 #14 第 3 项：感知锁定可观测性汇总
            'require_perception_lock': bool(self._config.require_perception_lock),
            'stations_degraded_prior_only': 0,
            'perception_locked_all': True,
            'started_at': _now_iso(),
            'finished_at': '',
        }

        def finish():
            report['total_duration_s'] = round(self._clock() - started, 6)
            report['finished_at'] = _now_iso()
            self._summarize_lock(report)
            self._report_callback(report)
            return report

        if self.is_cancelled():
            report['abort_reason'] = 'cancelled'
            report['error'] = '任务在开始前被取消'
            return finish()

        ok, map_id, base_task_map, message = self._get_task_map()
        if not ok:
            report['abort_reason'] = 'get_task_map_failed'
            report['error'] = '取任务地图失败：%s' % message
            return finish()
        report['map_id'] = map_id or getattr(base_task_map, 'map_id', '')

        current_task_map = base_task_map
        replan_count = 0
        aborted = False
        total_planned = 0
        total_succeeded = 0
        all_completed_nodes = set()
        pending_unreachable = set()

        while True:
            robot_pose = self._get_robot_pose()
            if robot_pose is None:
                report['abort_reason'] = 'no_robot_pose'
                report['error'] = '无法获得机器人位姿（TF 不可用且未配置 fallback_robot_pose）'
                aborted = True
                break

            ok, stations, coverage, message = self._plan_stations(current_task_map, robot_pose)
            if not ok:
                report['abort_reason'] = 'plan_stations_failed'
                report['error'] = '停靠规划失败：%s' % message
                aborted = True
                break
            stations = list(stations)
            total_planned += len(stations)
            report['stations_planned'] = total_planned
            if replan_count == 0:
                report['plan_coverage'] = float(coverage)

            if not stations:
                if replan_count == 0:
                    report['completed'] = True
                    self._log('任务计划为空，直接完成')
                    return finish()
                report['abort_reason'] = 'replan_empty'
                report['error'] = '补站规划返回空计划'
                aborted = True
                break

            round_unreachable = set()
            for station in stations:
                if self.is_cancelled():
                    report['abort_reason'] = 'cancelled'
                    aborted = True
                    break

                stowed_ok, stow_reason = self._wait_for_arm_stowed()
                if not stowed_ok:
                    report['abort_reason'] = stow_reason
                    report['error'] = '机械臂未收起，禁止底盘移动'
                    aborted = True
                    break

                outcome = None
                total_attempts = 1 + self._config.max_retries
                for attempt in range(1, total_attempts + 1):
                    self._log('站 %d（第 %d/%d 次尝试）' % (station.id, attempt, total_attempts))
                    outcome = self._dock(station, attempt)
                    if outcome is None:
                        outcome = DockOutcome(False, FAIL_INVALID_GOAL, detail='dock 回调返回 None')
                    outcome.attempts = attempt
                    self._apply_perception_lock_gate(station, outcome)
                    if outcome.success:
                        break
                    if outcome.failure_reason == FAIL_COLLISION and self._config.abort_on_collision:
                        break
                    if self.is_cancelled():
                        break

                work_outcome = None
                if outcome.success and self._work_at_station is not None:
                    work_outcome = self._work_at_station(station)
                    if work_outcome is not None:
                        all_completed_nodes.update(int(n) for n in work_outcome.completed_node_ids)
                        round_unreachable.update(int(n) for n in work_outcome.unreachable_node_ids)
                    stowed_after, stow_reason = self._wait_for_arm_stowed()
                    if not stowed_after:
                        entry = self._result_entry(station, outcome, work_outcome)
                        report['results'].append(entry)
                        report['abort_reason'] = stow_reason
                        report['error'] = '作业后机械臂未收起，禁止底盘移动'
                        aborted = True
                        break

                entry = self._result_entry(station, outcome, work_outcome)
                report['results'].append(entry)

                if outcome.success:
                    total_succeeded += 1
                    continue

                if outcome.failure_reason == FAIL_COLLISION and self._config.abort_on_collision:
                    report['abort_reason'] = 'collision'
                    aborted = True
                    break
                if self.is_cancelled():
                    report['abort_reason'] = 'cancelled'
                    aborted = True
                    break
                if self._config.on_fail == 'abort':
                    report['abort_reason'] = 'station_failed:%d' % station.id
                    aborted = True
                    break
                # on_fail == 'skip'：继续下一站。
                self._log('站 %d 失败后按 skip 策略继续' % station.id)

            if aborted:
                pending_unreachable = round_unreachable - all_completed_nodes
                break

            pending_unreachable = round_unreachable - all_completed_nodes
            if not pending_unreachable:
                break

            if replan_count >= self._config.max_replans:
                report['abort_reason'] = 'max_replans_exceeded'
                report['error'] = (
                    '补站次数超过上限 (%d)，仍有 %d 个够不着节点：%s'
                    % (self._config.max_replans, len(pending_unreachable),
                       sorted(pending_unreachable))
                )
                aborted = True
                break

            replan_count += 1
            remaining_ids = tuple(sorted(pending_unreachable))
            self._log('第 %d 次补站：剩余够不着节点 %s' % (replan_count, list(remaining_ids)))
            if self._filter_task_map is not None:
                current_task_map = self._filter_task_map(base_task_map, remaining_ids)
            else:
                current_task_map = base_task_map

        report['stations_succeeded'] = total_succeeded
        report['replan_count'] = replan_count
        report['unreachable_node_ids'] = sorted(pending_unreachable)
        report['completed'] = not aborted
        if aborted and not report['abort_reason']:
            report['abort_reason'] = 'aborted'
        return finish()

    # ---- 感知锁定门控（派工单 #14 第 3 项）------------------------------
    def _apply_perception_lock_gate(self, station, outcome):
        """显式暴露感知锁定状态；严格开关打开时拒收“未锁定却判成功”的站。

        - 成功但感知从未锁定 → 标记 degraded_prior_only（先验 TF 降级），
          报告里逐站可见，顶层汇总 stations_degraded_prior_only / perception_locked_all；
        - require_perception_lock=True 时进一步把该站判为失败（FAIL_TARGET_LOST），
          杜绝实车上“靠先验 TF 静默判对接成功”。
        """
        locked_ever = bool(getattr(outcome, 'perception_locked_ever', False))
        outcome.degraded_prior_only = bool(outcome.success and not locked_ever)
        if outcome.degraded_prior_only:
            self._log(
                '站 %d 告警：对接判成功但感知**未锁定**（perception_locked=%s, '
                'ever=%s, age=%s s）→ 属先验 TF 降级，anchor_err 不代表看见目标'
                % (station.id, outcome.perception_locked, locked_ever,
                   outcome.perception_lock_age_s))
            if self._config.require_perception_lock:
                outcome.success = False
                outcome.failure_reason = FAIL_TARGET_LOST
                outcome.detail = (
                    '%s；严格门控拒收：感知未锁定（require_perception_lock=true）'
                    % (outcome.detail or '对接判成功'))
                self._log('站 %d 因严格门控被拒收（FAIL_TARGET_LOST）' % station.id)
        return outcome

    def _summarize_lock(self, report):
        """把逐站锁定状态汇总到报告顶层。"""
        degraded = 0
        locked_all = True
        for entry in report.get('results', []):
            if entry.get('degraded_prior_only'):
                degraded += 1
            if entry.get('success') and not entry.get('perception_locked_ever'):
                locked_all = False
        report['stations_degraded_prior_only'] = degraded
        report['perception_locked_all'] = bool(locked_all and not degraded)
        return report

    @staticmethod
    def _result_entry(station: StationInfo, outcome: DockOutcome,
                      work_outcome: Optional[WorkOutcome] = None):
        entry = {
            'station_id': int(station.id),
            'success': bool(outcome.success),
            'failure_reason': int(outcome.failure_reason),
            'failure_name': FAILURE_NAMES.get(outcome.failure_reason, 'UNKNOWN'),
            'attempts': int(getattr(outcome, 'attempts', 1)),
            'duration_s': round(float(outcome.duration_s), 6),
            'detail': outcome.detail,
            'final_pose': _pose_dict(outcome.final_pose),
            'final_pose_frame': str(getattr(outcome, 'final_pose_frame', '') or ''),
            'anchor_err_pos': float(outcome.anchor_err_pos),
            'anchor_err_yaw': float(outcome.anchor_err_yaw),
            'truth_anchor_err_pos': (None if outcome.truth_anchor_err_pos is None
                                     else float(outcome.truth_anchor_err_pos)),
            'truth_anchor_err_yaw': (None if outcome.truth_anchor_err_yaw is None
                                     else float(outcome.truth_anchor_err_yaw)),
            'station_nominal': _pose_dict(station.nominal),
            'tol_xy': float(station.tol_xy),
            'tol_yaw': float(station.tol_yaw),
            # 派工单 #14 第 3 项：感知锁定可观测性（禁止静默先验降级）
            'perception_locked': (None if getattr(outcome, 'perception_locked', None) is None
                                  else bool(outcome.perception_locked)),
            'perception_locked_ever': bool(
                getattr(outcome, 'perception_locked_ever', False)),
            'perception_lock_age_s': (
                None if getattr(outcome, 'perception_lock_age_s', None) is None
                else round(float(outcome.perception_lock_age_s), 3)),
            'degraded_prior_only': bool(
                getattr(outcome, 'degraded_prior_only', False)),
        }
        if work_outcome is not None:
            entry['work_success'] = bool(work_outcome.success)
            entry['completed_node_ids'] = [int(v) for v in work_outcome.completed_node_ids]
            entry['unreachable_node_ids'] = [int(v) for v in work_outcome.unreachable_node_ids]
            entry['work_detail'] = str(work_outcome.detail)
        return entry
