"""校验本包纯 Python 常量与冻结接口的数值一致。

接口包已装在 ~/ranger_ws/install；若当前环境没有 ROS 接口，跳过。
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking import sequencer as sq  # noqa: E402

DockToStation = pytest.importorskip(
    "ranger_mini_v3_interfaces.action").DockToStation
DockingResult = pytest.importorskip(
    "ranger_mini_v3_interfaces.msg").DockingResult


def test_phase_constants_match_interface():
    assert sq.PHASE_IDLE == DockToStation.Feedback.PHASE_IDLE
    assert sq.PHASE_STAGING == DockToStation.Feedback.PHASE_STAGING
    assert sq.PHASE_SETTLING == DockToStation.Feedback.PHASE_SETTLING
    assert sq.PHASE_APPROACH == DockToStation.Feedback.PHASE_APPROACH
    assert sq.PHASE_FINE_ALIGN == DockToStation.Feedback.PHASE_FINE_ALIGN
    assert sq.PHASE_VERIFY == DockToStation.Feedback.PHASE_VERIFY
    assert sq.PHASE_DONE == DockToStation.Feedback.PHASE_DONE


def test_failure_constants_match_interface():
    assert sq.FAIL_NONE == DockingResult.FAIL_NONE
    assert sq.FAIL_TIMEOUT == DockingResult.FAIL_TIMEOUT
    assert sq.FAIL_TARGET_LOST == DockingResult.FAIL_TARGET_LOST
    assert sq.FAIL_OUT_OF_TOLERANCE == DockingResult.FAIL_OUT_OF_TOLERANCE
    assert sq.FAIL_COLLISION == DockingResult.FAIL_COLLISION
    assert sq.FAIL_ABORTED == DockingResult.FAIL_ABORTED
    assert sq.FAIL_STAGING == DockingResult.FAIL_STAGING
    assert sq.FAIL_INVALID_GOAL == DockingResult.FAIL_INVALID_GOAL
