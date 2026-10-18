"""变化幅度评估器：判断变化事件的规模 → 选择更新档位（纯逻辑，可单测）。

三档联动架构（W2 核心贡献）：
  轻档（change_costmap_patcher）：
    - 变化少（≤3 个事件）、影响范围小 → 补丁 costmap
    - 有三方 n=8 数据；heavy 条件下 SR +0.28，但 SPL p=0.046 是伪配对，属初步
  中档（slam_toolbox lifelong）：
    - 变化中等（4~7 个事件）、底图需更新 → 续建底图
    - 序列化加载/坐标扩展通过；变化→巡逻吸收的闭环冒烟未过
  重档（区域限制巡逻重建）：
    - 变化大量（≥8 个事件）或影响范围大（>30% 区域）→ 局部重建
    - 本模块只做评估 + 航点生成，未接执行器

判定依据（2026-10-13 A/B 实验驱动）：
  事件数量 × 影响范围 → 档位。阈值可调，默认值来自实验标定。
"""
import math


class ChangeAssessor:
    """变化事件流 → 更新档位选择 + 重建区域规划。

    参数：
      heavy_event_threshold : 触发重档的最少事件数（默认 8）
      heavy_area_ratio      : 触发重档的最小影响面积占比（默认 0.3）
      room_bounds           : 房间边界 [(x_min, y_min), (x_max, y_max)]
    """

    def __init__(self, heavy_event_threshold=8, heavy_area_ratio=0.3,
                 room_bounds=None):
        self.threshold = heavy_event_threshold
        self.area_ratio = heavy_area_ratio
        self.room_bounds = room_bounds or ((1.5, 0.4), (11.0, 5.2))
        self.events = []       # 活跃变化事件列表
        self.x_min, self.y_min = self.room_bounds[0]
        self.x_max, self.y_max = self.room_bounds[1]

    def add_event(self, ev):
        """注册一个变化事件（spawn/move，delete 减少）。

        2026-10-17 修订：move 必须**替换**同名事件而不是追加。
        旧实现会把一次挪位记成两条事件，导致事件数虚增、外接矩形被旧位置
        拉大，重档阈值被错误触发。
        """
        action = ev.get("action", "")
        name = ev.get("name", "?")
        if action in ("spawn", "move"):
            pose = ev.get("pose") or [0.0, 0.0]
            # 同名先删旧记录：spawn 幂等、move 更新位置。
            self.events = [e for e in self.events if e["name"] != name]
            self.events.append({
                "name": name,
                "x": float(pose[0]), "y": float(pose[1]),
                "action": action,
            })
        elif action == "delete":
            self.events = [e for e in self.events if e["name"] != name]

    def assess(self):
        """评估当前变化规模 → (tier, confidence, reason, region)。

        返回：
          tier       : "light" | "mid" | "heavy"
          confidence : 0.0~1.0
          reason     : 一句话判定依据
          region     : 重档时的重建区域 [(x_min,y_min),(x_max,y_max)]，其他档为 None
        """
        n = len(self.events)
        if n == 0:
            return ("light", 0.9, "无活跃变化", None)
        if n >= self.threshold:
            region = self._affected_region()
            return ("heavy", 0.9,
                    f"事件数 {n} ≥ 阈值 {self.threshold}，触发重档重建",
                    region)
        if self._affected_area_ratio() > self.area_ratio:
            region = self._affected_region()
            return ("heavy", 0.85,
                    f"影响面积占比 > {self.area_ratio:.0%}，触发重档重建",
                    region)
        if n >= 4:
            return ("mid", 0.8,
                    f"事件数 {n} 在中档范围 [{4},{self.threshold})，"
                    "建议 lifelong 续建", None)
        return ("light", 0.85,
                f"事件数 {n} < 4，轻档 costmap 补丁足够", None)

    def _affected_region(self, margin=2.0):
        """所有活跃事件的外接矩形 + 安全边距。"""
        if not self.events:
            return None
        xs = [e["x"] for e in self.events]
        ys = [e["y"] for e in self.events]
        x_min = max(self.x_min, min(xs) - margin)
        y_min = max(self.y_min, min(ys) - margin)
        x_max = min(self.x_max, max(xs) + margin)
        y_max = min(self.y_max, max(ys) + margin)
        return ((x_min, y_min), (x_max, y_max))

    def _affected_area_ratio(self):
        """受影响区域面积 / 房间总面积。"""
        region = self._affected_region(margin=1.0)
        if not region:
            return 0.0
        (rx_min, ry_min), (rx_max, ry_max) = region
        area = (rx_max - rx_min) * (ry_max - ry_min)
        total = (self.x_max - self.x_min) * (self.y_max - self.y_min)
        return min(1.0, area / total) if total > 0 else 0.0

    def region_waypoints(self, spacing=2.0):
        """重档时生成重建区域的巡逻航点（网格覆盖）。

        在受影响区域内生成 spacing 间距的网格点，
        机器人按此巡逻即可覆盖整个重建区域。
        """
        region = self._affected_region()
        if not region:
            return []
        (x_min, y_min), (x_max, y_max) = region
        wpts = []
        y = y_min + spacing / 2
        row = 0
        while y < y_max:
            x = x_min + spacing / 2
            while x < x_max:
                # 蛇形路径：偶数行从左到右，奇数行从右到左
                if row % 2 == 1:
                    wpts.append((x_max - spacing / 2 - (x - x_min - spacing / 2), y))
                else:
                    wpts.append((x, y))
                x += spacing
            y += spacing
            row += 1
        return wpts


def ev(name, x, y, action="spawn"):
    return {"action": action, "name": name, "tag": "material_pile",
            "pose": [x, y, 0.0, 0.0, 0.0, 0.0]}
