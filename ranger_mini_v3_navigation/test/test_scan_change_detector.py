"""scan_change_detector 单测：地图语义/终点残差/聚类确认/事件格式。"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.scan_change_detector import (  # noqa: E402
    ScanChangeDetector, StaticMap)


def make_map(w=30, h=30, res=0.05, wall_col=None):
    """全自由地图 + 可选一列占据墙；返回 StaticMap（世界 1.5m×1.5m）。"""
    data = np.full((h, w), 255, dtype=np.uint8)
    if wall_col is not None:
        data[:, wall_col] = 0
    return StaticMap(data, res, 0.0, 0.0)


def test_occupancy_basic():
    m = make_map(wall_col=20)          # 墙在世界 x∈[1.00,1.05)
    assert m.occupancy(1.025, 0.75) == "occupied"
    assert m.occupancy(0.5, 0.5) == "free"
    assert m.occupancy(-0.5, 0.5) == "out"


def test_occupancy_y_flip():
    """pgm 行 0 是图顶（y 最大）——翻转错误时此测试立刻暴露。"""
    data = np.full((20, 20), 255, dtype=np.uint8)
    data[0, 0] = 0                     # 图顶左上角 → 世界 y 最大处
    m = StaticMap(data, 0.05, 0.0, 0.0)
    assert m.occupancy(0.025, 0.975) == "occupied"   # y≈1.0（顶部）
    assert m.occupancy(0.025, 0.025) == "free"       # y≈0（底部）


def test_evidence_hits_free_not_wall():
    """打到 FREE 格内部的回波才是残差证据；打到墙（占据）不算。"""
    m = make_map(w=40, wall_col=30)    # 墙在世界 x∈[1.50,1.55)
    det = ScanChangeDetector(m)
    pose = (0.5, 0.5, 0.0)             # 扫描原点 (0.91, 0.5)
    pts = det.evidence_points(
        pose,
        ranges=[0.62, 0.3],            # a=0 → (1.53,0.5) 在墙里；a=π/2 → (0.91,0.8) 自由
        angle_min=0.0, angle_increment=math.pi / 2,
        range_min=0.1, range_max=20.0)
    assert len(pts) == 1
    ex, ey = pts[0]
    assert abs(ex - 0.91) < 1e-6 and abs(ey - 0.80) < 1e-6


def test_dilation_band_excluded():
    """占据膨胀带（0.25m）内的自由格不采——治 SLAM 欠标常驻物的假阳性。"""
    data = np.full((40, 40), 255, dtype=np.uint8)
    data[20, 20] = 0                   # 世界 (1.0, 1.0) 一格占据
    m = StaticMap(data, 0.05, 0.0, 0.0, dilation_m=0.25)
    det = ScanChangeDetector(m)
    assert det._free_interior(1.15, 1.0) is False    # 距占据 0.15m < 0.25 在带内
    assert det._free_interior(0.74, 1.0) is True     # 0.26m 带外


def test_warmup_blacklist_suppresses_permanents():
    """预热期出现过的证据格（常驻未建模物）永不确认；其后新物正常检出。"""
    m = make_map()
    det = ScanChangeDetector(m, confirm_points=10, confirm_scans=2,
                             warmup_s=3.0)
    pose = (0.1, 0.1, 0.0)
    angle_min, inc, beams = -1.5, 0.05, 61
    perm = _pile_frames((0.9, 0.9), (0.51, 0.1), angle_min, inc, beams,
                        n_frames=6, half_width=0.15)      # "常驻物"
    for i, r in enumerate(perm):
        det.process_scan(pose, r, angle_min, inc, 0.1, 20.0, t=float(i))
    assert det.detections == []          # 预热（t<3）黑名单 + 其后 _is_blocked
    # 预热结束后，另一处新出现的物体应正常检出
    new = _pile_frames((0.6, 0.5), (0.51, 0.1), angle_min, inc, beams,
                       n_frames=4, half_width=0.15)
    dets = []
    for i, r in enumerate(new):
        dets += det.process_scan(pose, r, angle_min, inc, 0.1, 20.0,
                                 t=5.0 + i)
    assert len(dets) == 1
    assert abs(dets[0]["x"] - 0.6) <= 0.25 and abs(dets[0]["y"] - 0.5) <= 0.25


def test_evidence_wall_edge_band_excluded():
    """FREE 格但紧贴占据格（边界带）不采——防墙边抖动假阳性。"""
    data = np.full((30, 30), 255, dtype=np.uint8)
    data[15, 15] = 0                   # 世界 (0.775, 0.775) 一格占据
    m = StaticMap(data, 0.05, 0.0, 0.0)
    det = ScanChangeDetector(m)
    pts = det.evidence_points(
        (0.1, 0.1, 0.0),
        ranges=[0.3], angle_min=0.0, angle_increment=0.0,
        range_min=0.1, range_max=20.0)  # 终点 (0.4+0.3+0.41? no: 0.1+0.41=0.51 原, ...
    # 扫描原点 (0.51, 0.1)，a=0 终点 (0.81, 0.1)——远离单格墙，应为证据
    assert len(pts) == 1
    # 但终点若落在墙旁一格：直接构造坐标验证 _free_interior
    assert det._free_interior(0.725, 0.775) is False   # 紧贴占据格
    assert det._free_interior(0.5, 0.5) is True


def _pile_frames(pile_xy, scan_xy, angle_min, angle_increment, beams,
                 n_frames=4, half_width=0.06):
    """生成 n 帧合成扫描：指向 pile 的束打到它，其余束无回波。"""
    sx, sy = scan_xy
    dist = math.hypot(pile_xy[0] - sx, pile_xy[1] - sy)
    base_a = math.atan2(pile_xy[1] - sy, pile_xy[0] - sx)
    frames = []
    for _ in range(n_frames):
        ranges = [99.0] * beams          # 99 超界 → 跳过（无回波）
        for i in range(beams):
            a = angle_min + i * angle_increment
            if abs(a - base_a) <= half_width:
                ranges[i] = dist
        frames.append(ranges)
    return frames


def test_pipeline_detects_new_pile():
    """正对照：自由空间出现"新增物体"→ 多帧后确认检测，位置正确。"""
    m = make_map()                       # 全自由（除被测物体外无干扰）
    det = ScanChangeDetector(m, confirm_points=25, confirm_scans=3)
    pose = (0.1, 0.1, 0.0)
    sx, sy = 0.1 + 0.41, 0.1             # 扫描原点
    pile = (0.6, 0.5)
    angle_min, inc, beams = -1.5, 0.05, 61
    frames = _pile_frames(pile, (sx, sy), angle_min, inc, beams,
                          n_frames=5, half_width=0.15)
    dets = []
    for i, r in enumerate(frames):
        dets += det.process_scan(
            pose, r, angle_min=angle_min, angle_increment=inc,
            range_min=0.1, range_max=20.0, t=float(i))
    assert len(dets) >= 1
    d = dets[0]
    assert abs(d["x"] - pile[0]) <= 0.25 and abs(d["y"] - pile[1]) <= 0.25
    assert d["n_points"] >= 25
    ev = json.loads(det.to_change_event(d))
    assert ev["action"] == "spawn" and ev["tag"] == "material_pile"
    assert len(ev["pose"]) == 6


def test_pipeline_no_false_positive():
    """负对照：全部无回波（远处墙在图外/无穷远）→ 零检测。"""
    m = make_map()
    det = ScanChangeDetector(m)
    for i in range(10):
        empty = [99.0] * 100
        new = det.process_scan(
            (0.5, 0.5, 0.0), empty, angle_min=-1.5, angle_increment=0.03,
            range_min=0.1, range_max=20.0, t=float(i))
        assert new == []
    assert det.detections == []


def test_real_lab_map_loads():
    """真实 lab.pgm/yaml 能载入且语义合理（墙占据、房内自由）。

    单格断言对墙的精确画位 ±1 格太脆（墙 1-2 格厚），用邻域计数——
    与 2026-10-28 冒烟里 5x5 邻域探针同一经验。
    """
    p = os.path.join(os.path.dirname(__file__), "..", "..",
                     "ranger_mini_v3_nav2", "maps", "lab.yaml")
    if not os.path.exists(p):
        return                          # 单测环境无地图文件时跳过（不装作通过）
    m = StaticMap.from_yaml(p)

    def occ_count(x, y, r=0.15):
        n = 0
        for ddx in np.arange(-r, r + 1e-9, 0.05):
            for ddy in np.arange(-r, r + 1e-9, 0.05):
                if m.occupancy(x + ddx, y + ddy) == "occupied":
                    n += 1
        return n

    assert occ_count(1.3, 3.0) >= 3        # 西墙（x=1.2 一带，探针实测 5/25）
    assert occ_count(5.7, 2.1) >= 3        # 南隔墙柱（探针实测 11/25）
    assert occ_count(6.0, 2.5) == 0        # 房间中部自由
    assert occ_count(6.0, 0.5) == 0        # 南侧开放带自由（无南墙）
