"""位姿来源抽象与多来源融合（纯 Python + numpy）。

两条来源：

- ``tf``：``pose_frame`` -> ``base_frame`` 的 TF，即 AMCL 输出。本仓库 8 轮
  实验里位置 RMS 0.07–0.14 m，且是**缓变偏差**，多帧平均消不掉；
- ``relative``：``geometry_msgs/PoseWithCovarianceStamped``，表示 base_link
  在**站位坐标系**下的位姿（AprilTag 等视觉观测走这条路）。

站位坐标系约定（假设，见 ``station_frame_from_nominal`` 参数）：站位系原点
与朝向取本次对接目标的 ``nominal_pose``，即"对接完成时 base_link 应处的位姿"
就是站位系原点，相对位姿为零表示已经到位。标签实际贴装位置未定（执行记录
阻塞项 5），该约定在标签几何标定后必须复核。

融合策略：

1. 每个来源各自在滑动窗内做稳健融合（复用 :class:`PoseFuser`）；
2. 两个来源都有效时按方差加权合并：``w = priority / max(var, floor)``，
   相对来源的 ``priority`` 再乘 ``priority_gain``，体现"相对源有效时优先"；
3. 相对来源过期或无效时退回 TF，反之亦然；只剩单来源时**原样返回**该来源
   的融合结果，保证未接相对源时行为与只跑 TF 完全一致。

方差来源：相对源优先用消息协方差（若全零则用默认先验），TF 用参数先验；
每帧再与窗口离散度平方取大值，避免"窗口内几乎不动"把方差压到 0。
"""
from dataclasses import dataclass, field
from typing import Dict, Optional

import numpy as np

from .pose_fusion import FusedEstimate, PoseFuser
from .se2 import as_pose, wrap_angle

SOURCE_TF = "tf"
SOURCE_RELATIVE = "relative"
SOURCE_ODOM_LOCKED = "odom_locked"

# 方差下限，防止除零；1e-6 对应 1 mm 标准差。
DEFAULT_VAR_FLOOR = 1e-6


def _compose_se2(a, b):
    a = as_pose(a)
    b = as_pose(b)
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1],
                     a[1] + s * b[0] + c * b[1],
                     wrap_angle(a[2] + b[2])])


def _invert_se2(pose):
    p = as_pose(pose)
    c, s = np.cos(p[2]), np.sin(p[2])
    return np.array([-c * p[0] - s * p[1],
                     s * p[0] - c * p[1],
                     wrap_angle(-p[2])])


def station_pose_to_frame(pose_station, station_origin):
    """站位系位姿 -> 目标坐标系位姿：``p_frame = station_origin ⊕ p_station``。

    两者都是 ``[x, y, yaw]``。站位系由 ``station_origin``（通常就是
    nominal_pose）定义。
    """
    p = as_pose(pose_station)
    o = as_pose(station_origin)
    c, s = np.cos(o[2]), np.sin(o[2])
    return np.array([o[0] + c * p[0] - s * p[1],
                     o[1] + s * p[0] + c * p[1],
                     wrap_angle(p[2] + o[2])])


def frame_pose_to_station(pose_frame, station_origin):
    """:func:`station_pose_to_frame` 的逆运算，用于单测往返。"""
    p = as_pose(pose_frame)
    o = as_pose(station_origin)
    c, s = np.cos(o[2]), np.sin(o[2])
    dx = p[0] - o[0]
    dy = p[1] - o[1]
    return np.array([c * dx + s * dy,
                     -s * dx + c * dy,
                     wrap_angle(p[2] - o[2])])


def variance_from_covariance(covariance, default_var_xy, default_var_yaw):
    """从 6x6 行主序协方差取 ``(var_xy, var_yaw)``。

    ``PoseWithCovarianceStamped`` 的协方差下标：x=0, y=7, yaw=35。
    位置方差取 x/y 平均；全零或非有限（很多发布者不填协方差）时退回默认值。
    """
    default_xy = float(default_var_xy)
    default_yaw = float(default_var_yaw)
    if default_xy <= 0.0 or default_yaw <= 0.0:
        raise ValueError("默认方差必须为正")
    try:
        values = [float(v) for v in covariance]
    except (TypeError, ValueError):
        return default_xy, default_yaw
    if len(values) != 36:
        return default_xy, default_yaw
    var_x, var_y, var_yaw = values[0], values[7], values[35]
    if not all(np.isfinite([var_x, var_y, var_yaw])):
        return default_xy, default_yaw
    var_xy = 0.5 * (var_x + var_y)
    if var_xy <= 0.0 and var_yaw <= 0.0:
        return default_xy, default_yaw
    # 单轴为 0 视为未填，逐项退回默认值，不把 0 当成"完美观测"。
    if var_xy <= 0.0:
        var_xy = default_xy
    if var_yaw <= 0.0:
        var_yaw = default_yaw
    return var_xy, var_yaw


@dataclass
class MultiEstimate:
    """多来源融合输出；``valid=False`` 时 ``pose`` 为 None。

    字段名与 :class:`FusedEstimate` 的 ``pose/valid/n_frames/n_raw/
    pos_dispersion/yaw_dispersion/age`` 保持一致，状态机（``DockingSequencer``）无需改动。
    """
    pose: Optional[np.ndarray]
    valid: bool
    source: str                       # "tf" / "relative" / "fused" / ""
    pos_dispersion: float             # 米
    yaw_dispersion: float             # 弧度
    age: float                        # 距最新观测的秒数
    n_frames: int = 0
    n_raw: int = 0
    reason: str = ""
    weights: Dict[str, float] = field(default_factory=dict)
    components: Dict[str, FusedEstimate] = field(default_factory=dict)

    @property
    def n_sources(self):
        return len(self.components)


def _invalid(reason, components, age=float("inf")):
    n_raw = max((int(est.n_raw) for est in components.values()), default=0)
    return MultiEstimate(
        pose=None, valid=False, source="", pos_dispersion=float("inf"),
        yaw_dispersion=float("inf"), age=age, n_frames=0, n_raw=n_raw,
        reason=reason, components=dict(components))


class MultiSourceFuser:
    """按来源分别做窗口融合，再按方差加权合并。

    ``priors`` 是每来源的方差先验 ``{source: (var_xy, var_yaw)}``，单位 m²/rad²。
    ``priority_gain`` 只作用于相对来源（>1 表示更信任相对源）。
    """

    def __init__(self, fusers, priors=None, priority_gain=4.0,
                 var_floor=DEFAULT_VAR_FLOOR, relative_source=SOURCE_RELATIVE,
                 enable_odom_lock=False, odom_lock_max_travel_m=1.50,
                 odom_drift_xy_per_m=0.02, odom_drift_yaw_per_m=0.02):
        if not fusers:
            raise ValueError("至少需要一个来源")
        self._fusers = dict(fusers)
        self._priors = {name: (0.0, 0.0) for name in self._fusers}
        for name, value in (priors or {}).items():
            if name not in self._fusers:
                raise KeyError(f"未知来源先验: {name}")
            var_xy, var_yaw = float(value[0]), float(value[1])
            if var_xy < 0.0 or var_yaw < 0.0:
                raise ValueError("方差先验不能为负")
            self._priors[name] = (var_xy, var_yaw)
        self.priority_gain = float(priority_gain)
        if self.priority_gain <= 0.0:
            raise ValueError("priority_gain 必须为正")
        self.var_floor = float(var_floor)
        if self.var_floor <= 0.0:
            raise ValueError("var_floor 必须为正")
        self.relative_source = relative_source
        self.enable_odom_lock = bool(enable_odom_lock)
        self.odom_lock_max_travel_m = float(odom_lock_max_travel_m)
        self.odom_drift_xy_per_m = float(odom_drift_xy_per_m)
        self.odom_drift_yaw_per_m = float(odom_drift_yaw_per_m)
        # 每条来源最近一帧的观测方差（相对源来自消息协方差）
        self._obs_var = {name: (None, None) for name in self._fusers}
        self._odom_pose = None
        self._prev_odom_pose = None
        self._travel_since_rel = 0.0
        self._locked_frame_from_odom = None
        self._locked_tfo_samples = []
        self._locked_var = (0.0004, 0.0004)
        self._locked_frames = 0

    # ------------------------------------------------------------- 观测输入
    def add(self, source, now, pose, var_xy=None, var_yaw=None):
        """追加一帧观测。``var_xy/var_yaw`` 为该帧的观测方差（可选）。"""
        if source not in self._fusers:
            raise KeyError(f"未知来源: {source}")
        self._fusers[source].add(now, pose)
        if var_xy is not None or var_yaw is not None:
            cur_xy, cur_yaw = self._obs_var[source]
            self._obs_var[source] = (
                cur_xy if var_xy is None else float(var_xy),
                cur_yaw if var_yaw is None else float(var_yaw))
        if (self.enable_odom_lock and source == self.relative_source
                and self._odom_pose is not None):
            tfo = _compose_se2(pose, _invert_se2(self._odom_pose))
            self._locked_tfo_samples.append(tfo)
            if len(self._locked_tfo_samples) > 10:
                self._locked_tfo_samples.pop(0)
            arr = np.asarray(self._locked_tfo_samples, dtype=float)
            med_xy = np.median(arr[:, :2], axis=0)
            med_yaw = wrap_angle(float(np.arctan2(
                np.mean(np.sin(arr[:, 2])), np.mean(np.cos(arr[:, 2])))))
            self._locked_frame_from_odom = np.array([med_xy[0], med_xy[1], med_yaw])
            self._travel_since_rel = 0.0

    def add_odom(self, _now, odom_pose):
        """更新 ``odom -> base_link`` 位姿，供相对源丢帧时做里程计锁定推算。"""
        pose = as_pose(odom_pose)
        if self._prev_odom_pose is not None:
            dx = pose[0] - self._prev_odom_pose[0]
            dy = pose[1] - self._prev_odom_pose[1]
            self._travel_since_rel += float(np.hypot(dx, dy))
        self._prev_odom_pose = pose
        self._odom_pose = pose

    def reset(self):
        for fuser in self._fusers.values():
            fuser.reset()
        for name in self._obs_var:
            self._obs_var[name] = (None, None)
        self._odom_pose = None
        self._prev_odom_pose = None
        self._travel_since_rel = 0.0
        self._locked_frame_from_odom = None
        self._locked_tfo_samples = []
        self._locked_frames = 0

    def __len__(self):
        return sum(len(f) for f in self._fusers.values())

    # ------------------------------------------------------------- 融合
    def _source_variance(self, source, estimate):
        """单来源当前方差：先验、观测方差、窗口离散度三者取最大。"""
        if source == SOURCE_ODOM_LOCKED:
            return (max(float(estimate.pos_dispersion) ** 2, self.var_floor),
                    max(float(estimate.yaw_dispersion) ** 2, self.var_floor))
        prior_xy, prior_yaw = self._priors[source]
        obs_xy, obs_yaw = self._obs_var[source]
        # 先验始终作为下限：窗口内几乎不动时离散度接近 0，若直接用它算权重，
        # 权重会被噪声放得极大，与"AMCL 是缓变偏差"的事实矛盾。
        var_xy = max(prior_xy,
                     0.0 if obs_xy is None else obs_xy,
                     float(estimate.pos_dispersion) ** 2,
                     self.var_floor)
        var_yaw = max(prior_yaw,
                      0.0 if obs_yaw is None else obs_yaw,
                      float(estimate.yaw_dispersion) ** 2,
                      self.var_floor)
        return var_xy, var_yaw

    def fuse(self, now):
        """融合当前窗口，返回 :class:`MultiEstimate`。"""
        now = float(now)
        components = {}
        for name, fuser in self._fusers.items():
            components[name] = fuser.fuse(now)

        rel_est = components.get(self.relative_source)
        if (self.enable_odom_lock and rel_est is not None
                and rel_est.valid and rel_est.pose is not None
                and self._odom_pose is not None):
            self._locked_var = self._source_variance(self.relative_source, rel_est)
            self._locked_frames = int(rel_est.n_frames)
            self._travel_since_rel = 0.0

        valid = {name: est for name, est in components.items()
                 if est.valid and est.pose is not None}

        if (self.enable_odom_lock
                and self.relative_source not in valid
                and self._locked_frame_from_odom is not None
                and self._odom_pose is not None
                and self._travel_since_rel <= self.odom_lock_max_travel_m):
            pred_pose = _compose_se2(self._locked_frame_from_odom, self._odom_pose)
            var_xy = self._locked_var[0] + (
                self.odom_drift_xy_per_m * self._travel_since_rel) ** 2
            var_yaw = self._locked_var[1] + (
                self.odom_drift_yaw_per_m * self._travel_since_rel) ** 2
            lock_est = FusedEstimate(
                pose=pred_pose, valid=True,
                n_frames=max(1, self._locked_frames),
                n_raw=max(1, self._locked_frames),
                pos_dispersion=float(np.sqrt(var_xy)),
                yaw_dispersion=float(np.sqrt(var_yaw)),
                age=0.0, reason="odom_locked")
            components[SOURCE_ODOM_LOCKED] = lock_est
            valid[SOURCE_ODOM_LOCKED] = lock_est

        if not valid:
            reasons = "；".join(f"{name}: {est.reason or '无效'}"
                               for name, est in components.items())
            age = min((est.age for est in components.values()), default=float("inf"))
            return _invalid(f"无可用来源（{reasons}）", components, age)

        if len(valid) == 1:
            name, est = next(iter(valid.items()))
            # 单来源：原样返回，保证"没接相对源时与只跑 TF 完全一致"。
            return MultiEstimate(
                pose=np.array(est.pose, dtype=float), valid=True, source=name,
                pos_dispersion=float(est.pos_dispersion),
                yaw_dispersion=float(est.yaw_dispersion),
                age=float(est.age),
                n_frames=int(est.n_frames),
                n_raw=int(est.n_raw),
                reason="", weights={name: 1.0},
                components=components)

        weights = {}
        for name, est in valid.items():
            var_xy, _ = self._source_variance(name, est)
            weight = 1.0 / var_xy
            if name in (self.relative_source, SOURCE_ODOM_LOCKED):
                weight *= self.priority_gain
            weights[name] = float(weight)
        total_w = sum(weights.values())

        fused_xy = np.zeros(2)
        sum_sin = 0.0
        sum_cos = 0.0
        for name, est in valid.items():
            w = weights[name] / total_w
            fused_xy += w * np.asarray(est.pose[:2], dtype=float)
            sum_sin += w * np.sin(float(est.pose[2]))
            sum_cos += w * np.cos(float(est.pose[2]))
        fused_yaw = wrap_angle(np.arctan2(sum_sin, sum_cos))

        # 合并后的离散度用于状态机的可信度门槛。注意这里必须用**融合后估计的
        # 方差** 1/Σ(1/var_i)，而不是各来源方差的加权平均：加权平均会把一个
        # 高方差兜底源（TF 先验 0.04 m²）当成真实不确定度摊到融合结果上，
        # 使 sqrt 后长期逼近 0.15 m 的门限；大角度原位旋转时相对源窗口离散度
        # 一变大就会假性越限，被状态机误判成"位姿估计丢失"（M2-1 case_1）。
        inv_sum = 0.0
        inv_sum_yaw = 0.0
        for name, est in valid.items():
            var_xy, v_yaw = self._source_variance(name, est)
            inv_sum += 1.0 / max(var_xy, self.var_floor)
            inv_sum_yaw += 1.0 / max(v_yaw, self.var_floor)
        var_pos = 1.0 / max(inv_sum, 1.0 / self.var_floor)
        var_yaw = 1.0 / max(inv_sum_yaw, 1.0 / self.var_floor)
        return MultiEstimate(
            pose=np.array([fused_xy[0], fused_xy[1], fused_yaw]),
            valid=True, source="fused",
            pos_dispersion=float(np.sqrt(var_pos)),
            yaw_dispersion=float(np.sqrt(var_yaw)),
            age=max(0.0, min(float(est.age) for est in valid.values())),
            n_frames=max(int(est.n_frames) for est in valid.values()),
            n_raw=max(int(est.n_raw) for est in valid.values()),
            reason="",
            weights={k: v / total_w for k, v in weights.items()},
            components=components)
