"""Pure-Python scenario validation tests (no ROS required).

Runs under `colcon test` on Ubuntu, or plain `pytest`/`python -m pytest`
anywhere (including Windows) for pre-deploy sanity.
"""
from pathlib import Path

import pytest

from ranger_mini_v3_navigation import scenario_utils as su

SCENARIO_DIR = Path(__file__).resolve().parents[1] / "scenarios"
SHIPPED = ["baseline_static.yaml", "pile_offpath.yaml", "pile_light.yaml",
           "pile_heavy.yaml", "pile_doorblock.yaml", "pile_extreme.yaml"]


@pytest.mark.parametrize("name", SHIPPED)
def test_shipped_scenarios_valid(name):
    meta, events = su.load_scenario(SCENARIO_DIR / name)
    assert meta["world"] == "laboratory"
    assert meta["hold_after_last"] >= 0.0
    # 事件按 t 升序
    ts = [float(e["t"]) for e in events]
    assert ts == sorted(ts)


def test_baseline_has_no_events():
    meta, events = su.load_scenario(SCENARIO_DIR / "baseline_static.yaml")
    assert events == []


def test_pose_cli_args_skips_zero():
    args = su.pose_cli_args([8.0, 0.0, 0.27, 0.0, 0.0, 1.5707963])
    assert args == ["-x", "8.000000", "-z", "0.270000", "-Y", "1.570796"]


def test_validate_catches_bad_action():
    errors = su.validate({"id": "x", "world": "laboratory", "hold_after_last": 1},
                         [{"t": 1.0, "action": "explode", "name": "a"}])
    assert any("action" in e for e in errors)


def test_validate_catches_bad_pose():
    errors = su.validate({"id": "x", "world": "laboratory", "hold_after_last": 1},
                         [{"t": 1.0, "action": "spawn", "name": "a",
                           "model": "m", "pose": [1, 2]}])
    assert any("pose" in e for e in errors)


def test_delete_after_spawn_is_allowed():
    errors = su.validate({"id": "x", "world": "laboratory", "hold_after_last": 1},
                         [{"t": 1.0, "action": "spawn", "name": "a",
                           "model": "m", "pose": [0, 0, 0.27, 0, 0, 0]},
                          {"t": 2.0, "action": "delete", "name": "a"}])
    assert errors == []
