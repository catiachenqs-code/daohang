"""Scenario parsing/validation utilities.

Pure Python (no rclpy) so the shipped scenarios can be validated on any
machine, including Windows and CI, without a ROS environment.
"""
import json
import os
from pathlib import Path

import yaml

DEFAULT_WORLD = "laboratory"
DEFAULT_MODEL = "rebar_mesh_5x5"
VALID_ACTIONS = ("spawn", "delete", "move")

# 仿真包中已存在的静态参照物（laboratory.sdf），供挑 spawn 位置时避开：
#   rebar_vertical (2.8, 4.75) / rebar_flat (4.0, 1.85) / 墙: west x=1.2,
#   east x=11.3, north y=5.5, partition_south (5.7, 1.8), partition_north (5.7, 4.9)
# 机器人出生点 (2.3, 2.4)。房间内部大致 x in (1.5, 11.0), y in (0.4, 5.2)。


def load_scenario(path):
    """Load and return (meta, events) from a scenario YAML file."""
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError(f"scenario file must be a YAML mapping: {path}")
    meta = data.get("scenario") or {}
    events = data.get("events") or []
    meta.setdefault("id", Path(path).stem)
    meta.setdefault("world", DEFAULT_WORLD)
    meta.setdefault("hold_after_last", 30.0)
    meta.setdefault("description", "")
    errors = validate(meta, events)
    if errors:
        raise ValueError("scenario validation failed:\n  - " + "\n  - ".join(errors))
    # 按 t 升序执行；同刻事件保持文件顺序（稳定排序）
    events = sorted(events, key=lambda e: float(e["t"]))
    return meta, events


def validate(meta, events):
    """Return a list of human-readable validation errors (empty == valid)."""
    errors = []
    if not isinstance(events, list):
        return [f"'events' must be a list, got {type(events).__name__}"]

    names_seen = set()
    for i, ev in enumerate(events):
        where = f"events[{i}]"
        if not isinstance(ev, dict):
            errors.append(f"{where}: must be a mapping")
            continue
        action = ev.get("action")
        if action not in VALID_ACTIONS:
            errors.append(f"{where}: action must be one of {VALID_ACTIONS}, got {action!r}")
            continue
        if "t" not in ev:
            errors.append(f"{where}: missing required key 't' (sim-time seconds)")
        else:
            try:
                if float(ev["t"]) < 0.0:
                    errors.append(f"{where}: 't' must be >= 0")
            except (TypeError, ValueError):
                errors.append(f"{where}: 't' must be a number, got {ev['t']!r}")

        if action in ("spawn", "move"):
            if "name" not in ev:
                errors.append(f"{where}: {action} requires 'name'")
            pose = ev.get("pose")
            if not (isinstance(pose, list) and len(pose) == 6):
                errors.append(
                    f"{where}: {action} requires 'pose' as [x, y, z, roll, pitch, yaw]")
            else:
                try:
                    [float(v) for v in pose]
                except (TypeError, ValueError):
                    errors.append(f"{where}: 'pose' entries must be numbers")
            if action == "spawn":
                if str(ev.get("name")) in names_seen:
                    errors.append(
                        f"{where}: duplicate spawn name {ev.get('name')!r} "
                        "(re-spawn after delete is fine only if a delete precedes it)")
        if action == "delete" and "name" not in ev:
            errors.append(f"{where}: delete requires 'name'")

        if action == "spawn":
            names_seen.add(str(ev.get("name")))
        elif action == "delete":
            names_seen.discard(str(ev.get("name")))
    return errors


def resolve_model_sdf(model, models_dir):
    """Return absolute path to <models_dir>/<model>/model.sdf, or None."""
    p = Path(models_dir) / model / "model.sdf"
    return str(p) if p.is_file() else None


def find_models_dir():
    """Locate ranger_mini_v3_gazebo/models via ament index (ROS machines only)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        gz_share = get_package_share_directory("ranger_mini_v3_gazebo")
        candidate = Path(gz_share) / "models"
        if candidate.is_dir():
            return str(candidate)
    except Exception:
        pass
    # 源码空间兜底：与本项目同级（均在 <ws>/src 下时）
    here = Path(__file__).resolve()
    for parent in here.parents:
        cand = parent / "ranger_mini_v3_gazebo" / "models"
        if cand.is_dir():
            return str(cand)
    return None


def pose_cli_args(pose):
    """Convert [x,y,z,r,p,yaw] into ros_gz_sim create CLI flags (non-zero only)."""
    x, y, z, r, p, yaw = (float(v) for v in pose)
    args = []
    for flag, val in (("-x", x), ("-y", y), ("-z", z),
                      ("-R", r), ("-P", p), ("-Y", yaw)):
        if abs(val) > 1e-9:
            args += [flag, f"{val:.6f}"]
    return args


def make_event(scenario_id, seq, planned_t, exec_t, action, name, model,
               pose, tag, result, detail=""):
    """Build one change-event record; also the JSONL/wire format."""
    ev = {
        "scenario": scenario_id,
        "seq": seq,
        "planned_t": planned_t,       # 剧本设定的仿真时刻 (s)
        "exec_t": exec_t,             # 实际执行的仿真时刻 (s)
        "action": action,
        "name": name,
        "model": model,
        "pose": pose,
        "tag": tag,                   # 语义标签：material_pile / structure / ...
        "result": result,             # ok | failed
        "detail": detail,
    }
    return ev


def encode_event(ev):
    return json.dumps(ev, ensure_ascii=False)
