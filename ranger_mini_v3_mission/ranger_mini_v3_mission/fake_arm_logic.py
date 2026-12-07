#!/usr/bin/env python3
"""假机械臂作业纯逻辑：可达判定 + 脚本化失败（用于触发补站与联锁测试）。"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable, Optional, Set, Tuple


@dataclass
class FakeArmConfig:
    """假机械臂几何与脚本参数（默认数值来自 stationplan 假设值）。"""

    arm_offset_x: float = 0.25
    arm_offset_y: float = 0.0
    arm_offset_z: float = 0.0
    r_min: float = 0.40
    r_max: float = 1.15
    z_min: float = -0.20
    z_max: float = 1.30
    fail_once_node_ids: Tuple[int, ...] = ()
    always_unreachable_node_ids: Tuple[int, ...] = ()
    leave_unstowed: bool = False


@dataclass(frozen=True)
class FakeArmWorkResult:
    success: bool
    completed_node_ids: Tuple[int, ...]
    unreachable_node_ids: Tuple[int, ...]
    detail: str


class FakeArmEvaluator:
    """根据 ``target_in_base`` 检验分配节点的机械臂可达性并回报够不着的节点。"""

    def __init__(self, config: Optional[FakeArmConfig] = None):
        self.config = config or FakeArmConfig()
        self._failed_once: Set[int] = set()
        self._always_bad: Set[int] = {
            int(v) for v in self.config.always_unreachable_node_ids
        }
        self._fail_once_targets: Set[int] = {
            int(v) for v in self.config.fail_once_node_ids
        }

    def reset(self):
        self._failed_once.clear()

    def evaluate(
        self,
        target_in_base: Tuple[float, float, float],
        nodes: Iterable[Tuple[int, float, float, float]],
    ) -> FakeArmWorkResult:
        tx, ty, tyaw = (
            float(target_in_base[0]),
            float(target_in_base[1]),
            float(target_in_base[2]),
        )
        c, s = math.cos(tyaw), math.sin(tyaw)
        completed = []
        unreachable = []

        for nid, nx, ny, nz in nodes:
            nid = int(nid)
            if nid in self._always_bad:
                unreachable.append(nid)
                continue
            if nid in self._fail_once_targets and nid not in self._failed_once:
                self._failed_once.add(nid)
                unreachable.append(nid)
                continue

            bx = tx + c * float(nx) - s * float(ny)
            by = ty + s * float(nx) + c * float(ny)
            bz = float(nz)

            r = math.hypot(bx - self.config.arm_offset_x, by - self.config.arm_offset_y)
            dz = bz - self.config.arm_offset_z
            if (self.config.r_min <= r <= self.config.r_max
                    and self.config.z_min <= dz <= self.config.z_max):
                completed.append(nid)
            else:
                unreachable.append(nid)

        ok = len(unreachable) == 0
        detail = (
            f"完成 {len(completed)}/{len(completed) + len(unreachable)} 个节点"
            if ok
            else f"存在够不着节点: {unreachable}"
        )
        return FakeArmWorkResult(
            success=ok,
            completed_node_ids=tuple(completed),
            unreachable_node_ids=tuple(unreachable),
            detail=detail,
        )
