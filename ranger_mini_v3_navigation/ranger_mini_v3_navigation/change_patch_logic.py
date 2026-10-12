"""轻档补丁的纯逻辑层：事件状态机 + 标记点云几何（无 ROS 依赖，可单测）。"""
import math


class PileTracker:
    """事件流 → 活跃料堆表。

    move 事件带新位姿直接更新；同名 spawn 视为更新（幂等）；
    tag 不在白名单的事件整条忽略（结构不动 = 语义分档）。
    """

    def __init__(self, enabled_tags=("material_pile",)):
        self.enabled_tags = tuple(enabled_tags)
        self.piles = {}   # name -> dict(x, y, tag)

    def apply(self, ev):
        """dict 事件 → 返回 (name, 动作)；被忽略返回 (None, 'ignored_*')。"""
        tag = ev.get("tag", "material_pile")
        if tag not in self.enabled_tags:
            return None, "ignored_tag"
        name = ev.get("name")
        action = ev.get("action")
        pose = ev.get("pose") or [0.0, 0.0]
        if not name or not action:
            return None, "ignored_schema"
        if action in ("spawn", "move"):
            self.piles[name] = {"x": float(pose[0]), "y": float(pose[1]),
                                "tag": tag}
            return name, action
        if action == "delete":
            self.piles.pop(name, None)
            return name, "delete"
        return None, "ignored_action"


def pile_cloud_points(piles, radius, ring_points, z):
    """活跃料堆表 → 标记点云坐标列表（每堆：圆环 + 圆心）。"""
    pts = []
    for p in piles.values():
        pts.append((p["x"], p["y"], z))
        for i in range(ring_points):
            a = 2.0 * math.pi * i / ring_points
            pts.append((p["x"] + radius * math.cos(a),
                        p["y"] + radius * math.sin(a), z))
    return pts
