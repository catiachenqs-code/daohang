#!/usr/bin/env python3
"""mock_docker：S3 精确对接的替身节点（DockToStation 动作）。

支持三种模式（参数 mode）：
- instant：立即成功，反馈里各 PHASE 依次出现；
- linear：从 TF 当前位姿以 `speed` 线性推进到名义位姿，反馈误差逐步收敛；
- probabilistic：按 `success_prob` 注入失败，失败原因由 `fail_reason` 指定。

动作名 `/dock_to_station`。无 TF 时用 `fallback_start_pose`（[x,y,yaw]，
空列表 = 用站位预备位姿）作为起点。
"""

import math
import random
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from ranger_mini_v3_interfaces.action import DockToStation
from ranger_mini_v3_interfaces.msg import DockingResult

from .anchor_eval import compute_anchor_error, wrap_angle
from .taskmap_io import quaternion_to_yaw, yaw_to_quaternion

PHASE_IDLE = 0
PHASE_STAGING = 1
PHASE_SETTLING = 2
PHASE_APPROACH = 3
PHASE_FINE_ALIGN = 4
PHASE_VERIFY = 5
PHASE_DONE = 6

PHASE_NAMES = {
    PHASE_STAGING: 'STAGING',
    PHASE_SETTLING: 'SETTLING',
    PHASE_APPROACH: 'APPROACH',
    PHASE_FINE_ALIGN: 'FINE_ALIGN',
    PHASE_VERIFY: 'VERIFY',
    PHASE_DONE: 'DONE',
}

FAIL_NONE = 0
FAIL_TIMEOUT = 1
FAIL_OUT_OF_TOLERANCE = 3
FAIL_COLLISION = 4
FAIL_ABORTED = 5


def _pose_from_stamped(pose_stamped):
    pose = pose_stamped.pose
    return (pose.position.x, pose.position.y,
            quaternion_to_yaw(pose.orientation.x, pose.orientation.y,
                              pose.orientation.z, pose.orientation.w))


def _pose_stamped(frame_id, stamp, pose):
    x, y, yaw = pose
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    z, w = yaw_to_quaternion(yaw)
    msg.pose.orientation.z = z
    msg.pose.orientation.w = w
    return msg


class MockDocker(Node):
    """DockToStation 动作的 mock 实现。"""

    def __init__(self):
        super().__init__('mock_docker')
        self.declare_parameter('mode', 'instant')       # instant | linear | probabilistic
        self.declare_parameter('success_prob', 1.0)
        self.declare_parameter('fail_reason', FAIL_TIMEOUT)
        self.declare_parameter('speed', 0.05)           # 假设值，m/s
        self.declare_parameter('phase_dt', 0.05)        # 每个 PHASE 的停留时间，秒
        self.declare_parameter('fallback_start_pose', [],
                               ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('tf_timeout', 0.2)
        self.declare_parameter('action_name', '/dock_to_station')
        self.declare_parameter('random_seed', 0)

        self._mode = str(self.get_parameter('mode').value)
        if self._mode not in ('instant', 'linear', 'probabilistic'):
            raise RuntimeError('mode 只能是 instant/linear/probabilistic，实际为 %s' % self._mode)
        self._success_prob = float(self.get_parameter('success_prob').value)
        self._fail_reason = int(self.get_parameter('fail_reason').value)
        if self._fail_reason == FAIL_NONE:
            self._fail_reason = FAIL_OUT_OF_TOLERANCE
        self._speed = float(self.get_parameter('speed').value)
        self._phase_dt = float(self.get_parameter('phase_dt').value)
        self._fallback = [float(v) for v in self.get_parameter('fallback_start_pose').value]
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._tf_timeout = float(self.get_parameter('tf_timeout').value)
        self._seed = int(self.get_parameter('random_seed').value)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._callback_group = ReentrantCallbackGroup()

        self._server = ActionServer(
            self,
            DockToStation,
            self.get_parameter('action_name').value,
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=self._callback_group,
        )
        self.get_logger().info(
            'mock_docker 就绪：mode=%s success_prob=%.2f speed=%.2f'
            % (self._mode, self._success_prob, self._speed))

    # ---- 工具 ----------------------------------------------------------
    def _start_pose(self, station):
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, rclpy.time.Time(),
                timeout=Duration(seconds=self._tf_timeout))
            t = tf.transform.translation
            q = tf.transform.rotation
            return (t.x, t.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        except Exception:
            pass
        if len(self._fallback) == 3:
            return tuple(self._fallback)
        return _pose_from_stamped(station.staging_pose)

    def _feedback(self, goal_handle, phase, err_pos, err_yaw, elapsed, detail=''):
        feedback = DockToStation.Feedback()
        feedback.phase = phase
        feedback.err_pos = float(min(err_pos, 1e6))
        feedback.err_yaw = float(min(err_yaw, math.pi))
        feedback.elapsed_s = float(elapsed)
        feedback.detail = '%s %s' % (PHASE_NAMES.get(phase, '?'), detail)
        goal_handle.publish_feedback(feedback)

    @staticmethod
    def _make_result(station, frame_id, stamp, success, reason, final_pose,
                     detail, elapsed, anchor_err):
        result = DockToStation.Result()
        docking = DockingResult()
        docking.header.frame_id = frame_id
        docking.header.stamp = stamp
        docking.station_id = int(station.id)
        docking.success = bool(success)
        docking.final_pose = _pose_stamped(frame_id, stamp, final_pose)
        docking.anchor_err_pos = float(anchor_err[0])
        docking.anchor_err_yaw = float(anchor_err[1])
        docking.failure_reason = int(reason)
        docking.duration_s = float(elapsed)
        docking.detail = detail
        result.result = docking
        return result

    def _interpolate(self, start, goal, frac):
        frac = max(0.0, min(1.0, frac))
        x = start[0] + (goal[0] - start[0]) * frac
        y = start[1] + (goal[1] - start[1]) * frac
        yaw = wrap_angle(start[2] + wrap_angle(goal[2] - start[2]) * frac)
        return (x, y, yaw)

    def _check_cancel(self, goal_handle, station, frame_id, start, elapsed):
        if not goal_handle.is_cancel_requested:
            return None
        goal_handle.canceled()
        anchor = compute_anchor_error(start, _pose_from_stamped(station.nominal_pose))
        return self._make_result(station, frame_id, self.get_clock().now().to_msg(),
                                 False, FAIL_ABORTED, start, '被外部取消',
                                 elapsed, anchor)

    # ---- 动作执行 ------------------------------------------------------
    def _execute(self, goal_handle):
        request = goal_handle.request
        station = request.station
        frame_id = station.nominal_pose.header.frame_id or self._map_frame
        nominal = _pose_from_stamped(station.nominal_pose)
        start = self._start_pose(station)
        wall_start = time.monotonic()

        def elapsed():
            return time.monotonic() - wall_start

        phases = []
        if not request.skip_staging:
            phases.append(PHASE_STAGING)
        phases.append(PHASE_SETTLING)
        if self._mode != 'linear':
            phases.extend([PHASE_APPROACH, PHASE_FINE_ALIGN, PHASE_VERIFY])

        # 统一先发前几个阶段（linear 模式在推进循环里按进度发 APPROACH/FINE_ALIGN）。
        for phase in phases:
            if phase == PHASE_VERIFY:
                break
            cur = start if phase == PHASE_STAGING else self._interpolate(
                start, nominal, 0.5 if phase == PHASE_SETTLING else 0.9)
            anchor = compute_anchor_error(cur, nominal)
            self._feedback(goal_handle, phase, anchor[0], anchor[1], elapsed())
            time.sleep(self._phase_dt)

        # linear：按速度推进，同时持续发反馈。
        if self._mode == 'linear':
            distance = math.hypot(nominal[0] - start[0], nominal[1] - start[1])
            duration = distance / max(self._speed, 1e-6)
            progress = 0.0
            while progress < 1.0:
                cancelled = self._check_cancel(
                    goal_handle, station, frame_id, start, elapsed())
                if cancelled is not None:
                    return cancelled
                if duration > 0.0:
                    progress = min(1.0, elapsed() / duration)
                else:
                    progress = 1.0
                current = self._interpolate(start, nominal, progress)
                anchor = compute_anchor_error(current, nominal)
                phase = PHASE_APPROACH if progress < 0.6 else (
                    PHASE_FINE_ALIGN if progress < 0.98 else PHASE_VERIFY)
                self._feedback(goal_handle, phase, anchor[0], anchor[1], elapsed())
                if progress >= 1.0:
                    break
                time.sleep(0.05)

        # 失败注入（probabilistic 模式）。
        injected = False
        if self._mode == 'probabilistic':
            rng = random.Random(self._seed)
            injected = rng.random() > self._success_prob

        current = nominal if not injected else self._interpolate(start, nominal, 0.9)
        anchor = compute_anchor_error(current, nominal)
        self._feedback(goal_handle, PHASE_VERIFY, anchor[0], anchor[1], elapsed(),
                       '(注入失败)' if injected else '')
        time.sleep(self._phase_dt)

        if injected:
            goal_handle.abort()
            return self._make_result(
                station, frame_id, self.get_clock().now().to_msg(), False,
                self._fail_reason, current,
                '按参数注入失败（reason=%d）' % self._fail_reason,
                elapsed(), anchor)

        cancelled = self._check_cancel(goal_handle, station, frame_id, start, elapsed())
        if cancelled is not None:
            return cancelled

        final_anchor = compute_anchor_error(nominal, nominal)
        self._feedback(goal_handle, PHASE_DONE, final_anchor[0], final_anchor[1], elapsed())
        goal_handle.succeed()
        return self._make_result(
            station, frame_id, self.get_clock().now().to_msg(), True,
            FAIL_NONE, nominal, 'ok', elapsed(), final_anchor)


def main(args=None):
    rclpy.init(args=args)
    node = MockDocker()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
