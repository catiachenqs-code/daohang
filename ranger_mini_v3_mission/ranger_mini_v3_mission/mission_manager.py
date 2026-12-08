#!/usr/bin/env python3
"""mission_manager：任务层 ROS 薄适配节点。

把 mission_logic 的纯状态机接到真实的服务/动作/TF 上：
GetTaskMap `/get_task_map` -> PlanStations `/plan_stations`
-> DockToStation `/dock_to_station`（逐站，可重试）-> MissionReport `/mission/report`。

同时把同一份报告写到 report_dir 下的 JSON；可选订阅真值
（nav_msgs/Odometry），在每次 DockingResult 到达时计算 truth_anchor_err_*。
"""

import json
import math
import os
import threading
import time
from datetime import datetime

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

try:  # Humble 私有类型；其它版本退化为 RuntimeError，不影响导入
    from rclpy._rclpy_pybind11 import RCLError as _RCLError
except Exception:  # pragma: no cover
    _RCLError = RuntimeError

from ranger_mini_v3_interfaces.action import DockToStation, WorkAtStation
from ranger_mini_v3_interfaces.msg import DockingResult, MissionReport, Station
from ranger_mini_v3_interfaces.srv import GetTaskMap, PlanStations

from .anchor_eval import compute_anchor_error, transform_pose, wrap_angle
from .mission_logic import (DockOutcome, MissionConfig, MissionLogic,
                            StationInfo, WorkOutcome, FAIL_TIMEOUT)
from .taskmap_io import filter_taskmap_msg, quaternion_to_yaw, yaw_to_quaternion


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


class MissionManager(Node):
    """任务编排节点：薄适配，不在节点里写状态机业务逻辑。"""

    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('autostart', False)
        self.declare_parameter('max_retries', 1)
        self.declare_parameter('on_fail', 'skip')
        self.declare_parameter('report_dir', '~/mission_reports')
        self.declare_parameter('truth_topic', '')
        # 真值固定逆变换 world -> target/station，由启动脚本按目标真实位姿算出。
        # 全 0 视为“未标定”（配置文件里的占位默认值），此时只能回退到 TF 链路，
        # 结果含估计误差，不可用于验收。
        self.declare_parameter('truth_to_station_frame_tf', [0.0, 0.0, 0.0])
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        # 空列表默认值 + 动态类型，允许命令行覆盖成 DOUBLE_ARRAY。
        self.declare_parameter('fallback_robot_pose', [],
                               ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('tf_timeout', 0.2)
        self.declare_parameter('get_task_map_service', '/get_task_map')
        self.declare_parameter('plan_stations_service', '/plan_stations')
        self.declare_parameter('dock_action', '/dock_to_station')
        self.declare_parameter('skip_staging', False)
        self.declare_parameter('service_timeout', 5.0)
        self.declare_parameter('dock_timeout_s', 0.0)     # 0 = 不超时
        self.declare_parameter('report_topic', '/mission/report')
        self.declare_parameter('work_action', '')         # 非空时启用 L5 机械臂交接
        self.declare_parameter('work_timeout_s', 60.0)
        self.declare_parameter('arm_stowed_topic', '/arm/stowed')
        # 派工单 #18 第 2 项：接入方案 B 安全链。mission_manager 只在联锁/取消时
        # 发零速，必须发到 /cmd_vel_raw，由 collision_monitor 转发到 /cmd_vel；
        # 直发 /cmd_vel 会与 collision_monitor 争抢同一话题（实车必踩）。
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_raw')
        self.declare_parameter('max_replans', 2)
        self.declare_parameter('arm_stow_timeout_s', 10.0)
        # 派工单 #14 第 3 项：感知锁定可观测性 + 严格门控
        self.declare_parameter('perception_locked_topic', '/target_perception/locked')
        # 默认 true：总调度 2026-12-08 拍板（派工单 #15）——严禁未锁定静默降级判成功。
        # 理由见 AIMemory/p14_offline_closure.doubao-exec-p0.md §2.4：旋转安全包络只保证
        # 到**规划系外廓**的距离，未锁定时先验与物理偏差最大 0.30 m / 15°，
        # 实测站位物理距离可掉到 0.5718 m（< 0.65 m）→ 必须靠本开关兜底。
        # 需要旧行为（只记录+告警）时用 -p require_perception_lock:=false 覆盖。
        self.declare_parameter('require_perception_lock', True)
        # 派工单 #18 第 1 项：感知首次锁定后用锁定系重排未执行站位（默认开）。
        # 关掉等于回到"先验系排站 → 锁定系执行"的撞墙隐患，仅用于复现 M2-4 站 1。
        self.declare_parameter('replan_on_perception_lock', True)

        self._map_frame = str(self.get_parameter('map_frame').value)
        self._plan_frame = self._map_frame
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._tf_timeout = float(self.get_parameter('tf_timeout').value)
        self._service_timeout = float(self.get_parameter('service_timeout').value)
        self._dock_timeout = float(self.get_parameter('dock_timeout_s').value)
        self._work_timeout = float(self.get_parameter('work_timeout_s').value)
        self._skip_staging = bool(self.get_parameter('skip_staging').value)

        fallback = [float(v) for v in self.get_parameter('fallback_robot_pose').value]
        if fallback and len(fallback) != 3:
            raise RuntimeError('fallback_robot_pose 必须是 [x, y, yaw] 或空列表')
        self._fallback_robot_pose = tuple(fallback) if fallback else None

        truth_tf = [float(v) for v in self.get_parameter('truth_to_station_frame_tf').value]
        if truth_tf and len(truth_tf) != 3:
            raise RuntimeError('truth_to_station_frame_tf 必须是 [x, y, yaw]')
        # 全 0 是配置文件里的占位值（世界系与目标系重合在实验室场景不可能成立），
        # 视为未标定，避免把“没填”当成合法单位变换算出假真值。
        if truth_tf and all(abs(v) <= 1e-9 for v in truth_tf):
            truth_tf = []
        self._truth_tf = tuple(truth_tf) if truth_tf else None

        self._state_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self._truth_lock = threading.Lock()
        self._arm_lock = threading.Lock()
        self._logic = None
        self._worker = None
        self._current_goal_handle = None
        self._latest_truth = None
        self._latest_truth_frame = ''
        self._latest_task_map = None
        self._arm_stowed = True
        # 感知锁定状态（std_msgs/Bool，由 targetperception 周期发布）
        self._perception_lock = threading.Lock()
        self._perception_locked = False
        self._perception_locked_mono = None
        self._perception_locked_ever = False

        self._callback_group = ReentrantCallbackGroup()
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._get_map_client = self.create_client(
            GetTaskMap, self.get_parameter('get_task_map_service').value,
            callback_group=self._callback_group)
        self._plan_client = self.create_client(
            PlanStations, self.get_parameter('plan_stations_service').value,
            callback_group=self._callback_group)
        self._dock_client = ActionClient(
            self, DockToStation, self.get_parameter('dock_action').value,
            callback_group=self._callback_group)
        self._work_action_name = str(self.get_parameter('work_action').value or '').strip()
        self._work_client = None
        if self._work_action_name:
            self._work_client = ActionClient(
                self, WorkAtStation, self._work_action_name,
                callback_group=self._callback_group)
        else:
            # 派工单 #18 第 2 项：work_action 为空 = L5 机械臂交接被**静默禁用**
            # （对接完机械臂永远不干活，报告里也看不出原因）。必须显式告警。
            self.get_logger().warn(
                'work_action 为空：L5 机械臂交接**已禁用**（对接成功后不会触发作业）。'
                '实车绑定前必须配置为真实 WorkAtStation 动作名（如 /work_at_station）；'
                '纯停靠验证可保持为空。')

        report_qos = QoSProfile(depth=1,
                                reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._report_pub = self.create_publisher(
            MissionReport, self.get_parameter('report_topic').value, report_qos)
        self._cmd_vel_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        arm_topic = str(self.get_parameter('arm_stowed_topic').value or '').strip()
        if arm_topic:
            self.create_subscription(
                Bool, arm_topic, self._on_arm_stowed, report_qos,
                callback_group=self._callback_group)

        truth_topic = str(self.get_parameter('truth_topic').value)
        if truth_topic:
            self.create_subscription(Odometry, truth_topic, self._on_truth, 10)
            self.get_logger().info('真值订阅：%s（固定变换 %s）' % (truth_topic, self._truth_tf))

        lock_topic = str(self.get_parameter('perception_locked_topic').value or '').strip()
        if lock_topic:
            self.create_subscription(
                Bool, lock_topic, self._on_perception_locked, 10,
                callback_group=self._callback_group)
            self.get_logger().info(
                '感知锁定订阅：%s（严格门控 require_perception_lock=%s）'
                % (lock_topic, bool(self.get_parameter('require_perception_lock').value)))
        else:
            self.get_logger().warn(
                'perception_locked_topic 为空：无法观测感知锁定，'
                '未锁定时的先验 TF 降级将**无法**在报告中暴露（实车禁止此配置）')

        self.create_service(Trigger, '/mission/start', self._on_start)
        self.create_service(Trigger, '/mission/cancel', self._on_cancel)

        self.get_logger().info(
            'mission_manager 就绪：max_retries=%d on_fail=%s report_dir=%s'
            % (int(self.get_parameter('max_retries').value),
               self.get_parameter('on_fail').value,
               self.get_parameter('report_dir').value))

        if bool(self.get_parameter('autostart').value):
            self._autostart_timer = self.create_timer(1.0, self._on_autostart)

    # ---- 服务入口 ------------------------------------------------------
    def _on_start(self, _request, response):
        ok, message = self._start_mission()
        response.success = ok
        response.message = message
        return response

    def _on_cancel(self, _request, response):
        with self._state_lock:
            logic = self._logic
            worker = self._worker
        if logic is None or worker is None or not worker.is_alive():
            response.success = False
            response.message = '没有正在执行的任务'
            return response
        logic.cancel()
        with self._goal_lock:
            goal_handle = self._current_goal_handle
        if goal_handle is not None:
            goal_handle.cancel_goal_async()
        response.success = True
        response.message = '已请求取消'
        return response

    def _on_autostart(self):
        self._autostart_timer.cancel()
        ok, message = self._start_mission()
        self.get_logger().info('autostart：%s（%s）' % (ok, message))

    def _start_mission(self):
        with self._state_lock:
            if self._worker is not None and self._worker.is_alive():
                return False, '已有任务在执行'
            config = MissionConfig(
                max_retries=int(self.get_parameter('max_retries').value),
                on_fail=str(self.get_parameter('on_fail').value),
                max_replans=int(self.get_parameter('max_replans').value),
                arm_stow_timeout_s=float(self.get_parameter('arm_stow_timeout_s').value),
                require_perception_lock=bool(
                    self.get_parameter('require_perception_lock').value),
                replan_on_perception_lock=bool(
                    self.get_parameter('replan_on_perception_lock').value))
            logic = MissionLogic(
                get_task_map=self._get_task_map,
                get_robot_pose=self._get_robot_pose,
                plan_stations=self._plan_stations,
                dock=self._dock_station,
                config=config,
                report_callback=self._publish_report,
                log=lambda msg: self.get_logger().info(msg),
                work_at_station=(self._work_at_station if self._work_client is not None else None),
                is_arm_stowed=self._is_arm_stowed,
                publish_zero_vel=self._publish_zero_vel,
                filter_task_map=filter_taskmap_msg,
                # 派工单 #18 第 1 项：锁定后重排站需要知道"当前是否已锁定"
                is_perception_locked=lambda: self._perception_lock_snapshot()[0])
            self._logic = logic
            self._worker = threading.Thread(target=self._run_mission, args=(logic,),
                                            name='mission-worker', daemon=True)
            worker = self._worker
        worker.start()
        return True, '任务已启动'

    def _run_mission(self, logic):
        try:
            logic.run()
        except Exception as exc:  # 兜底：保证一定有报告
            self.get_logger().error('任务异常终止：%s' % exc)
            self._publish_report({
                'map_id': '', 'completed': False, 'stations_planned': 0,
                'stations_succeeded': 0, 'plan_coverage': 0.0, 'total_duration_s': 0.0,
                'results': [], 'abort_reason': 'exception', 'error': str(exc),
                'started_at': '', 'finished_at': datetime.now().isoformat(timespec='seconds'),
            })
        finally:
            with self._goal_lock:
                self._current_goal_handle = None

    # ---- 任务逻辑回调（可能在工作线程里跑） -----------------------------
    def _on_arm_stowed(self, msg):
        stowed = bool(msg.data)
        with self._arm_lock:
            self._arm_stowed = stowed
        if not stowed:
            self._publish_zero_vel()

    def _is_arm_stowed(self):
        with self._arm_lock:
            return bool(self._arm_stowed)

    def _publish_zero_vel(self):
        self._cmd_vel_pub.publish(Twist())

    def _get_robot_pose(self):
        frame = self._plan_frame or self._map_frame
        try:
            tf = self._tf_buffer.lookup_transform(
                frame, self._base_frame, rclpy.time.Time(),
                timeout=Duration(seconds=self._tf_timeout))
            t = tf.transform.translation
            q = tf.transform.rotation
            return (t.x, t.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        except Exception:
            if self._fallback_robot_pose is not None:
                self.get_logger().warn('TF %s->%s 不可用，使用 fallback_robot_pose=%s'
                                       % (frame, self._base_frame,
                                          self._fallback_robot_pose))
                return self._fallback_robot_pose
            self.get_logger().error('TF %s->%s 不可用且未配置 fallback_robot_pose'
                                    % (frame, self._base_frame))
            return None

    def _wait_future(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                return None
            time.sleep(0.01)
        return future.result()

    def _get_task_map(self):
        if not self._get_map_client.wait_for_service(timeout_sec=self._service_timeout):
            return False, '', None, 'GetTaskMap 服务不可用'
        request = GetTaskMap.Request()
        request.map_id = ''
        response = self._wait_future(
            self._get_map_client.call_async(request), self._service_timeout)
        if response is None:
            return False, '', None, 'GetTaskMap 调用超时'
        if not response.success:
            return False, '', None, response.message
        self._latest_task_map = response.task_map
        self._plan_frame = (response.task_map.header.frame_id or self._map_frame).strip()
        return True, response.task_map.map_id, response.task_map, response.message

    def _plan_stations(self, task_map, robot_pose):
        if not self._plan_client.wait_for_service(timeout_sec=self._service_timeout):
            return False, [], 0.0, 'PlanStations 服务不可用'
        request = PlanStations.Request()
        request.task_map = task_map
        request.robot_pose = _pose_stamped(
            task_map.header.frame_id or self._map_frame,
            self.get_clock().now().to_msg(), robot_pose)
        response = self._wait_future(
            self._plan_client.call_async(request), self._service_timeout * 4.0)
        if response is None:
            return False, [], 0.0, 'PlanStations 调用超时'
        if not response.success:
            return False, [], 0.0, response.message

        stations = []
        for station in response.plan.stations:
            nominal_pose = station.nominal_pose.pose
            nominal = (nominal_pose.position.x, nominal_pose.position.y,
                       quaternion_to_yaw(nominal_pose.orientation.x,
                                         nominal_pose.orientation.y,
                                         nominal_pose.orientation.z,
                                         nominal_pose.orientation.w))
            staging_pose = station.staging_pose.pose
            staging = (staging_pose.position.x, staging_pose.position.y,
                       quaternion_to_yaw(staging_pose.orientation.x,
                                         staging_pose.orientation.y,
                                         staging_pose.orientation.z,
                                         staging_pose.orientation.w))
            stations.append(StationInfo(
                id=int(station.id), nominal=nominal,
                tol_xy=float(station.tol_xy), tol_yaw=float(station.tol_yaw),
                staging=staging, node_ids=tuple(int(v) for v in station.node_ids)))
        return True, stations, float(response.plan.coverage), response.message

    def _dock_station(self, station, _attempt):
        if not self._dock_client.wait_for_server(timeout_sec=self._service_timeout):
            return self._failed_outcome(station, 'DockToStation 动作服务不可用')

        # 每次对接尝试独立统计“本次期间是否曾锁定”，避免上一站的锁定状态
        # 掩盖本站的未锁定降级。
        self._reset_perception_lock_ever()

        stamp = self.get_clock().now().to_msg()
        plan_frame = self._plan_frame or self._map_frame
        station_msg = Station()
        station_msg.id = int(station.id)
        station_msg.nominal_pose = _pose_stamped(plan_frame, stamp, station.nominal)
        station_msg.tol_xy = float(station.tol_xy)
        station_msg.tol_yaw = float(station.tol_yaw)
        # staging_pose 若为目标系，尽可能先转成 map 系给 Nav2（失败时原样发出由 docking_node 变换）
        staging_pose_val = station.staging or station.nominal
        staging_frame = plan_frame
        if plan_frame != self._map_frame:
            try:
                tf_map = self._tf_buffer.lookup_transform(
                    self._map_frame, plan_frame, rclpy.time.Time(),
                    timeout=Duration(seconds=self._tf_timeout))
                tyaw = quaternion_to_yaw(
                    tf_map.transform.rotation.x, tf_map.transform.rotation.y,
                    tf_map.transform.rotation.z, tf_map.transform.rotation.w)
                c, s = math.cos(tyaw), math.sin(tyaw)
                sx, sy, syaw = staging_pose_val
                staging_pose_val = (
                    tf_map.transform.translation.x + c * sx - s * sy,
                    tf_map.transform.translation.y + s * sx + c * sy,
                    wrap_angle(tyaw + syaw),
                )
                staging_frame = self._map_frame
            except Exception:
                pass
        station_msg.staging_pose = _pose_stamped(
            staging_frame, stamp, staging_pose_val)
        station_msg.node_ids = list(station.node_ids)

        goal = DockToStation.Goal()
        goal.station = station_msg
        goal.skip_staging = self._skip_staging

        wall_start = time.monotonic()
        send_future = self._dock_client.send_goal_async(
            goal, feedback_callback=self._on_dock_feedback)
        goal_handle = self._wait_future(send_future, self._service_timeout)
        if goal_handle is None or not goal_handle.accepted:
            return self._failed_outcome(station, '对接目标未被接受')

        with self._goal_lock:
            self._current_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        timed_out = False
        cancel_sent = False
        try:
            while not result_future.done():
                logic = self._logic
                if logic is not None and logic.is_cancelled() and not cancel_sent:
                    goal_handle.cancel_goal_async()
                    cancel_sent = True
                if self._dock_timeout > 0.0 and \
                        time.monotonic() - wall_start > self._dock_timeout:
                    timed_out = True
                    if not cancel_sent:
                        goal_handle.cancel_goal_async()
                        cancel_sent = True
                    break
                time.sleep(0.02)
            if timed_out:
                self._wait_future(result_future, 2.0)
                return self._failed_outcome(station, '对接动作超时',
                                            reason=FAIL_TIMEOUT,
                                            duration=time.monotonic() - wall_start)
            action_response = result_future.result()
        finally:
            with self._goal_lock:
                self._current_goal_handle = None

        docking = action_response.result.result
        locked_now, locked_ever, lock_age = self._perception_lock_snapshot()
        if bool(docking.success) and not locked_ever:
            self.get_logger().warn(
                '站 %d 对接判成功但感知**未锁定**（locked=%s ever=%s age=%s s）'
                '→ 属先验 TF 降级，anchor_err 不代表看见目标'
                % (station.id, locked_now, locked_ever,
                   'None' if lock_age is None else '%.2f' % lock_age))
        truth_pos = None
        truth_yaw = None
        with self._truth_lock:
            latest = self._latest_truth
            truth_frame = self._latest_truth_frame
        if latest is not None:
            truth_in_station = None
            if self._truth_tf is not None:
                # 真值必须走脚本下发的固定逆变换（world -> target/station）。
                # 不能用 TF 的 target <- odom：那条链路串了感知估计（map->target）
                # 与 AMCL 估计（map->odom），等于拿被测结果校验被测结果，
                # 会把停在墙前 0.87 m 的偏差算成 3 cm。
                truth_in_station = transform_pose(latest, self._truth_tf)
            elif truth_frame and truth_frame != plan_frame:
                self.get_logger().warn(
                    '未提供 truth_to_station_frame_tf，真值回退到 TF(%s<-%s) 链路；'
                    '该结果含定位/感知估计误差，不可作为验收依据'
                    % (plan_frame, truth_frame))
                try:
                    tf_st = self._tf_buffer.lookup_transform(
                        plan_frame, truth_frame, rclpy.time.Time(),
                        timeout=Duration(seconds=self._tf_timeout))
                    tyaw = quaternion_to_yaw(
                        tf_st.transform.rotation.x, tf_st.transform.rotation.y,
                        tf_st.transform.rotation.z, tf_st.transform.rotation.w)
                    truth_in_station = transform_pose(
                        latest,
                        (tf_st.transform.translation.x, tf_st.transform.translation.y, tyaw))
                except Exception:
                    truth_in_station = None
            if truth_in_station is None:
                truth_in_station = latest
            truth_pos, truth_yaw = compute_anchor_error(truth_in_station, station.nominal)
            self.get_logger().info(
                '站 %d 真值误差：pos=%.4f m yaw=%.4f rad' % (station.id, truth_pos, truth_yaw))

        return self._outcome_from_result(
            station, docking, truth_pos, truth_yaw,
            perception_locked=locked_now,
            perception_locked_ever=locked_ever,
            perception_lock_age_s=lock_age)

    def _work_at_station(self, station):
        if self._work_client is None:
            return None
        if not self._work_client.wait_for_server(timeout_sec=self._service_timeout):
            return WorkOutcome(
                False, (), tuple(station.node_ids),
                detail='WorkAtStation 动作服务不可用')

        plan_frame = self._plan_frame or self._map_frame
        target_in_base = None
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base_frame, plan_frame, rclpy.time.Time(),
                timeout=Duration(seconds=self._tf_timeout))
            q = tf.transform.rotation
            target_in_base = (
                float(tf.transform.translation.x),
                float(tf.transform.translation.y),
                quaternion_to_yaw(q.x, q.y, q.z, q.w),
            )
        except Exception:
            nx, ny, nyaw = station.nominal
            c, s = math.cos(nyaw), math.sin(nyaw)
            target_in_base = (-c * nx - s * ny, s * nx - c * ny, wrap_angle(-nyaw))

        goal = WorkAtStation.Goal()
        goal.station_id = int(station.id)
        goal.target_in_base = _pose_stamped(
            self._base_frame, self.get_clock().now().to_msg(), target_in_base)
        goal.node_ids = [int(v) for v in station.node_ids]
        if self._latest_task_map is not None and station.node_ids:
            wanted = {int(v) for v in station.node_ids}
            goal.assigned_nodes = [
                n for n in self._latest_task_map.nodes if int(n.id) in wanted
            ]

        send_future = self._work_client.send_goal_async(
            goal, feedback_callback=self._on_work_feedback)
        goal_handle = self._wait_future(send_future, self._service_timeout)
        if goal_handle is None or not goal_handle.accepted:
            return WorkOutcome(
                False, (), tuple(station.node_ids), detail='机械臂作业目标未被接受')

        res_future = goal_handle.get_result_async()
        wrapped = self._wait_future(res_future, self._work_timeout)
        if wrapped is None:
            goal_handle.cancel_goal_async()
            return WorkOutcome(
                False, (), tuple(station.node_ids), detail='机械臂作业超时')
        res = wrapped.result
        return WorkOutcome(
            success=bool(res.success),
            completed_node_ids=tuple(int(v) for v in res.completed_node_ids),
            unreachable_node_ids=tuple(int(v) for v in res.unreachable_node_ids),
            detail=str(res.detail),
        )

    def _failed_outcome(self, station, detail, reason=FAIL_TIMEOUT, duration=0.0):
        locked, locked_ever, age = self._perception_lock_snapshot()
        return DockOutcome(False, reason, duration_s=duration, detail=detail,
                          perception_locked=locked,
                          perception_locked_ever=locked_ever,
                          perception_lock_age_s=age)

    def _outcome_from_result(self, station, docking, truth_pos, truth_yaw,
                             perception_locked=None,
                             perception_locked_ever=False,
                             perception_lock_age_s=None):
        final_pose = None
        final_pose_frame = str(docking.final_pose.header.frame_id or '').strip()
        fp = docking.final_pose.pose
        if final_pose_frame:
            final_pose = (fp.position.x, fp.position.y,
                          quaternion_to_yaw(fp.orientation.x, fp.orientation.y,
                                            fp.orientation.z, fp.orientation.w))
        return DockOutcome(
            success=bool(docking.success),
            failure_reason=int(docking.failure_reason),
            duration_s=float(docking.duration_s),
            detail=str(docking.detail),
            final_pose=final_pose,
            final_pose_frame=final_pose_frame,
            anchor_err_pos=float(docking.anchor_err_pos),
            anchor_err_yaw=float(docking.anchor_err_yaw),
            truth_anchor_err_pos=truth_pos,
            truth_anchor_err_yaw=truth_yaw,
            perception_locked=perception_locked,
            perception_locked_ever=perception_locked_ever,
            perception_lock_age_s=perception_lock_age_s)

    def _on_dock_feedback(self, feedback):
        msg = feedback.feedback
        self.get_logger().debug('对接反馈 phase=%d err=(%.3f, %.3f) elapsed=%.2f'
                                % (msg.phase, msg.err_pos, msg.err_yaw, msg.elapsed_s))

    def _on_work_feedback(self, feedback):
        msg = feedback.feedback
        self.get_logger().info(
            '机械臂作业进度：stage=%s %.0f%% (%d/%d)'
            % (msg.current_stage, float(msg.progress) * 100.0,
               int(msg.completed_count), int(msg.total_count)))

    # ---- 真值与报告 ----------------------------------------------------
    def _on_truth(self, msg):
        pose = msg.pose.pose
        yaw = quaternion_to_yaw(pose.orientation.x, pose.orientation.y,
                                pose.orientation.z, pose.orientation.w)
        with self._truth_lock:
            self._latest_truth = (pose.position.x, pose.position.y, yaw)
            self._latest_truth_frame = str(msg.header.frame_id or '').strip()

    # ---- 感知锁定（派工单 #14 第 3 项）--------------------------------
    def _on_perception_locked(self, msg):
        locked = bool(msg.data)
        with self._perception_lock:
            self._perception_locked = locked
            self._perception_locked_mono = time.monotonic()
            if locked:
                self._perception_locked_ever = True

    def _perception_lock_snapshot(self):
        """返回 (当前锁定标志, 本次对接期间是否曾锁定, 标志消息年龄秒)。"""
        with self._perception_lock:
            age = None
            if self._perception_locked_mono is not None:
                age = time.monotonic() - self._perception_locked_mono
            return (self._perception_locked, self._perception_locked_ever, age)

    def _reset_perception_lock_ever(self):
        with self._perception_lock:
            self._perception_locked_ever = False

    def _publish_report(self, report):
        msg = MissionReport()
        msg.header.frame_id = self._plan_frame or self._map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.map_id = str(report.get('map_id', ''))
        msg.completed = bool(report.get('completed', False))
        msg.stations_planned = int(report.get('stations_planned', 0))
        msg.stations_succeeded = int(report.get('stations_succeeded', 0))
        msg.plan_coverage = float(report.get('plan_coverage', 0.0) or 0.0)
        msg.total_duration_s = float(report.get('total_duration_s', 0.0))
        for entry in report.get('results', []):
            msg.results.append(self._result_msg(entry, msg.header.stamp))
        self._report_pub.publish(msg)

        path = self._write_json(report)
        degraded = int(report.get('stations_degraded_prior_only', 0) or 0)
        self.get_logger().info(
            '任务报告：completed=%s planned=%d succeeded=%d '
            'perception_locked_all=%s degraded_prior_only=%d -> %s'
            % (msg.completed, msg.stations_planned, msg.stations_succeeded,
               bool(report.get('perception_locked_all', False)), degraded, path))
        if degraded:
            self.get_logger().warn(
                '本次任务有 %d 个站是**感知未锁定**下判成功的（先验 TF 降级），'
                'anchor_err_* 不代表看见目标；实车请打开 require_perception_lock'
                % degraded)

    def _result_msg(self, entry, stamp):
        docking = DockingResult()
        frame_id = str(entry.get('final_pose_frame')
                       or self._plan_frame or self._map_frame)
        docking.header.frame_id = frame_id
        docking.header.stamp = stamp
        docking.station_id = int(entry.get('station_id', 0))
        docking.success = bool(entry.get('success', False))
        docking.anchor_err_pos = float(entry.get('anchor_err_pos', 0.0))
        docking.anchor_err_yaw = float(entry.get('anchor_err_yaw', 0.0))
        docking.failure_reason = int(entry.get('failure_reason', 0))
        docking.duration_s = float(entry.get('duration_s', 0.0))
        # MissionReport.msg / DockingResult.msg 没有锁定字段（不改接口包），
        # 这里把锁定状态压进 detail，保证 ROS 话题侧同样可见、不可静默。
        detail = str(entry.get('detail', ''))
        if entry.get('degraded_prior_only'):
            detail = '%s｜感知未锁定：先验 TF 降级' % detail
        elif entry.get('perception_locked_ever'):
            detail = '%s｜感知已锁定' % detail
        docking.detail = detail
        final_pose = entry.get('final_pose')
        if final_pose:
            docking.final_pose = _pose_stamped(
                frame_id, stamp,
                (final_pose['x'], final_pose['y'], final_pose['yaw']))
        return docking

    def _write_json(self, report):
        report_dir = os.path.expanduser(str(self.get_parameter('report_dir').value))
        try:
            os.makedirs(report_dir, exist_ok=True)
            filename = 'mission_report_%s.json' % datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(report_dir, filename)
            with open(path, 'w', encoding='utf-8') as handle:
                json.dump(report, handle, ensure_ascii=False, indent=2)
            return path
        except OSError as exc:
            self.get_logger().error('写 JSON 报告失败：%s' % exc)
            return '<failed: %s>' % exc


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _RCLError:
        # 外部 SIGINT 已触发 rcl_shutdown，spin 的 wait set 在下一轮初始化时失效
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        # SIGINT 时 rclpy 已自行 shutdown，重复调用会抛
        # "rcl_shutdown already called on the given context"。
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
