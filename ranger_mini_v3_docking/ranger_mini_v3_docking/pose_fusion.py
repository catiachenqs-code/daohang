"""多帧 SE(2) 位姿观测的滑动窗稳健融合（纯 Python + numpy）。

设计动机：AMCL 在本仓库 8 轮实验中的位置 RMS 为 0.07–0.14 m，单帧估计不能
直接用于毫米级对接。这里在时间窗内做：

- 位置：分量中位数，再按“到中位数的径向距离”的 MAD 剔除离群帧；
- yaw：对存活帧做圆均值（sin/cos 平均，天然处理 ±pi 回绕）；
- 离散度：位置给出存活帧径向残差 RMS，yaw 给出圆标准差。

窗口内有效帧不足、最新观测过期、或剔除后帧数不足时返回无效估计，
调用方（状态机）据此进入“估计丢失”处理。
"""
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .se2 import as_pose, wrap_angle

# MAD 到高斯标准差的换算系数
MAD_TO_SIGMA = 1.4826


@dataclass
class FusedEstimate:
    """一次融合的输出；``valid=False`` 时 ``pose`` 为 None。"""
    pose: Optional[np.ndarray]
    valid: bool
    n_frames: int          # 参与融合的存活帧数
    n_raw: int             # 窗口内原始帧数
    pos_dispersion: float  # 米
    yaw_dispersion: float  # 弧度
    age: float             # 距最新观测的秒数
    reason: str = ""       # 无效原因（人读）


def _invalid(n_raw, age, reason):
    return FusedEstimate(
        pose=None, valid=False, n_frames=0, n_raw=n_raw,
        pos_dispersion=float("inf"), yaw_dispersion=float("inf"),
        age=age, reason=reason)


class PoseFuser:
    """滑动时间窗内的稳健位姿融合器。时间由调用方传入。"""

    def __init__(self, window_s=0.50, min_frames=8, stale_s=0.25,
                 mad_k=3.0, min_gate_m=0.30):
        if min_frames < 1:
            raise ValueError("min_frames 必须 >= 1")
        if window_s <= 0.0 or stale_s <= 0.0:
            raise ValueError("window_s / stale_s 必须为正")
        self.window_s = float(window_s)
        self.min_frames = int(min_frames)
        self.stale_s = float(stale_s)
        self.mad_k = float(mad_k)
        self.min_gate_m = float(min_gate_m)
        self._samples = []  # [(now, np.ndarray[3])]

    def reset(self):
        """清空所有历史观测。"""
        self._samples = []

    def add(self, now, pose):
        """追加一帧观测，并丢弃窗口外的旧帧。"""
        p = as_pose(pose)
        if not np.all(np.isfinite(p)):
            raise ValueError(f"位姿含非有限值: {pose}")
        self._samples.append((float(now), p))
        self._prune(now)

    def _prune(self, now):
        cutoff = float(now) - self.window_s
        self._samples = [s for s in self._samples if s[0] >= cutoff]

    def __len__(self):
        return len(self._samples)

    def fuse(self, now):
        """融合当前窗口；时间窗内帧不足/过期时返回无效估计。"""
        now = float(now)
        self._prune(now)
        n_raw = len(self._samples)
        if n_raw == 0:
            return _invalid(0, float("inf"), "窗口内无观测")
        newest = max(s[0] for s in self._samples)
        age = now - newest
        if age > self.stale_s:
            return _invalid(n_raw, age, f"最新观测已过期 {age:.3f}s")
        if n_raw < self.min_frames:
            return _invalid(n_raw, age, f"有效帧不足 {n_raw}/{self.min_frames}")

        stamps = np.array([s[0] for s in self._samples])
        poses = np.array([s[1] for s in self._samples], dtype=float)
        # 用时间加权？现阶段等权即可：控制环 20 Hz、窗口 0.3 s，权重差异可忽略。
        _ = stamps
        pos = poses[:, :2]
        med = np.median(pos, axis=0)
        radial = np.hypot(pos[:, 0] - med[0], pos[:, 1] - med[1])
        med_r = float(np.median(radial))
        mad_r = float(np.median(np.abs(radial - med_r)))
        robust_sigma = MAD_TO_SIGMA * mad_r
        gate = max(self.mad_k * robust_sigma, self.min_gate_m)
        keep = radial <= gate
        n_keep = int(np.count_nonzero(keep))
        if n_keep < self.min_frames:
            return _invalid(
                n_raw, age, f"MAD 剔除后帧数不足 {n_keep}/{self.min_frames}")

        kept = poses[keep]
        kept_pos = kept[:, :2]
        fused_xy = np.median(kept_pos, axis=0)
        res = np.hypot(kept_pos[:, 0] - fused_xy[0],
                       kept_pos[:, 1] - fused_xy[1])
        pos_dispersion = float(np.sqrt(np.mean(res ** 2)))

        yaws = kept[:, 2]
        mean_sin = float(np.mean(np.sin(yaws)))
        mean_cos = float(np.mean(np.cos(yaws)))
        fused_yaw = wrap_angle(math.atan2(mean_sin, mean_cos))
        resultant = min(1.0, max(1e-12, math.hypot(mean_sin, mean_cos)))
        yaw_dispersion = float(math.sqrt(-2.0 * math.log(resultant)))

        pose = np.array([fused_xy[0], fused_xy[1], fused_yaw])
        return FusedEstimate(
            pose=pose, valid=True, n_frames=n_keep, n_raw=n_raw,
            pos_dispersion=pos_dispersion, yaw_dispersion=yaw_dispersion,
            age=max(0.0, age), reason="")
