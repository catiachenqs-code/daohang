"""感知误差注入的纯逻辑测试。"""
import copy
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.perception_errors import (  # noqa: E402
    corrupt_event, _rand_pose)


def ev(action="spawn", name="p1", x=8.0, y=2.6, tag="material_pile"):
    return {"t": 20.0, "action": action, "name": name, "tag": tag,
            "model": "rebar_mesh_5x5",
            "pose": [x, y, 0.0, 0.0, 0.0, 0.0]}


def test_fn_drops_event():
    out = corrupt_event(ev(), random.Random(1), fn_rate=1.0)
    assert out == []


def test_fp_adds_phantom():
    out = corrupt_event(ev(), random.Random(1), fp_rate=1.0, fp_prefix="ghost")
    assert len(out) == 2
    assert out[1]["name"].startswith("ghost_")
    assert out[1]["action"] == "spawn"
    assert out[1]["tag"] == "material_pile"
    assert out[1]["perception_error"]["false_positive"] is True


def test_pose_noise_changes_pose_and_stays_in_room():
    rng = random.Random(2)
    out = corrupt_event(ev(), rng, pose_sigma=0.5)[0]
    assert out["pose"][:2] != [8.0, 2.6]
    (x0, y0), (x1, y1) = ((1.5, 0.4), (11.0, 5.2))
    assert x0 <= out["pose"][0] <= x1
    assert y0 <= out["pose"][1] <= y1
    assert out["perception_error"]["pose_noise"] is True


def test_tag_flip():
    out = corrupt_event(ev(), random.Random(3), tag_flip_rate=1.0)[0]
    assert out["tag"] == "structure"


def test_input_not_mutated():
    original = ev()
    snapshot = copy.deepcopy(original)
    corrupt_event(original, random.Random(4), pose_sigma=1.0,
                  tag_flip_rate=1.0, fp_rate=1.0)
    assert original == snapshot


def test_seed_reproducible():
    a = corrupt_event(ev(), random.Random(7), fp_rate=1.0,
                      pose_sigma=0.3)[0]
    b = corrupt_event(ev(), random.Random(7), fp_rate=1.0,
                      pose_sigma=0.3)[0]
    assert a == b


def test_fp_names_unique():
    rng = random.Random(9)
    names = {corrupt_event(ev(name=f"p{i}"), rng, fp_rate=1.0)[1]["name"]
             for i in range(8)}
    assert len(names) == 8


def test_rand_pose_in_bounds():
    p = _rand_pose(random.Random(0), ((0.0, 0.0), (10.0, 5.0)), margin=0.5)
    assert 0.5 <= p[0] <= 9.5
    assert 0.5 <= p[1] <= 4.5
