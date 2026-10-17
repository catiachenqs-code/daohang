"""变化事件感知误差注入（纯逻辑，可单测）。

为什么需要它：现有实验把“变化事件”当成完美输入（动作/位置/语义标签都由剧本
给定），因此只验证了“地图更新策略”，没有验证“变化感知”。本模块在事件流上
注入四类真实系统一定会遇到的错误，用来测策略的鲁棒性：

  - FN（漏检）：事件被丢弃，物理变化仍在，地图不更新；
  - FP（误检）：凭空多一个 spawn 事件，物理上不存在，地图被错误标记；
  - pose noise：位置有高斯误差，补丁会偏；
  - tag flip：material_pile <-> structure 语义标签翻转。

设计约束：不修改输入 dict；随机源可复现（seed）；FP 名字带前缀，便于事后
从日志里剔除/统计。
"""
import copy
import math
import random

DEFAULT_ROOM = ((1.5, 0.4), (11.0, 5.2))
DEFAULT_MODEL = "rebar_mesh_5x5"


def _rand_pose(rng, room_bounds, margin=0.6):
    (x0, y0), (x1, y1) = room_bounds
    x = rng.uniform(x0 + margin, x1 - margin)
    y = rng.uniform(y0 + margin, y1 - margin)
    yaw = rng.uniform(-math.pi, math.pi)
    return [round(x, 3), round(y, 3), 0.0, 0.0, 0.0, round(yaw, 4)]


def corrupt_event(ev, rng, fn_rate=0.0, fp_rate=0.0, pose_sigma=0.0,
                  tag_flip_rate=0.0, room_bounds=DEFAULT_ROOM,
                  fp_prefix="phantom", model=DEFAULT_MODEL):
    """单个真值事件 -> 0..2 个“感知到”的事件。

    返回列表：空列表表示漏检；一个元素是正常/带噪事件；两个元素表示额外
    产生了一个 FP 事件。
    """
    if rng.random() < float(fn_rate):
        return []

    out = copy.deepcopy(ev)
    injected = {}

    if pose_sigma and pose_sigma > 0 and out.get("pose"):
        p = list(out["pose"])
        p[0] = float(p[0]) + rng.gauss(0.0, float(pose_sigma))
        p[1] = float(p[1]) + rng.gauss(0.0, float(pose_sigma))
        if len(p) >= 6:
            p[5] = float(p[5]) + rng.gauss(0.0, float(pose_sigma) * 0.25)
        # 不要因为噪声把事件甩到房间外
        (x0, y0), (x1, y1) = room_bounds
        p[0] = max(x0, min(x1, p[0]))
        p[1] = max(y0, min(y1, p[1]))
        out["pose"] = p
        injected["pose_noise"] = True

    if tag_flip_rate and tag_flip_rate > 0 and rng.random() < float(tag_flip_rate):
        tag = out.get("tag", "material_pile")
        if tag == "material_pile":
            out["tag"] = "structure"
        elif tag == "structure":
            out["tag"] = "material_pile"
        injected["tag_flip"] = True

    if injected:
        out["perception_error"] = injected
    events = [out]

    if fp_rate and fp_rate > 0 and rng.random() < float(fp_rate):
        events.append({
            "t": ev.get("t", 0.0),
            "action": "spawn",
            "model": model,
            "name": f"{fp_prefix}_{rng.getrandbits(32):08x}",
            "pose": _rand_pose(rng, room_bounds),
            "tag": "material_pile",
            "perception_error": {"false_positive": True},
        })

    return events


def event_name(ev):
    return str(ev.get("name", "?"))
