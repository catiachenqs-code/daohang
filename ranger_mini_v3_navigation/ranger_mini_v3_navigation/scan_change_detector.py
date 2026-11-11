"""scan-to-map 残差变化检测器（F3 感知前端核心，纯逻辑，可单测）。

原理：静态地图说"这里是空的"（FREE），激光却打到了东西（有限距离回波）
—— 差值即"环境变了"。把所有落在 FREE 格的扫描终点收集起来，
按空间邻近聚类，多帧累计确认后输出一处"新增障碍"检测。

这是仿真里 scenario_runner 真值注入的实车替代前端：它只依赖
/scan + 位姿 + 静态地图三样，输出与 scenario_runner 同格式的
change_event JSON（{"action","name","tag","pose"}），下游
classifier/patcher 管线零改动。

v1 范围（2026-10-28 离线原型）：
  - 只检测"新增"（spawn/move 到达位）——终点落 FREE 格；
  - 不检测"消失"（需要整条光线的穿越检查，v2 再做）；
  - tag 先按 enabled_tags 白名单给 material_pile（真实分类是后续工作，
    原型阶段下游只认这个 tag）。

坐标系约定：位姿是 base_link 在 map 系下的 (x, y, yaw)；
扫描 frame 到 base_link 的安装偏移由调用方传入（真机/仿真均为
rslidar 前置 0.41m，见 ranger_mini_v3_with_arm.xacro rslidar_joint）。
"""
import math

import numpy as np


# ---------------------------------------------------------------- 地图
class StaticMap:
    """栅格地图 + 世界坐标占用查询（trinary pgm/yaml，nav2 map_saver 同款）。

    dilation_m：占据栅格向自由区膨胀的半径。SLAM 地图对细杆/网状物
    欠标（实测常驻竖放钢筋堆 0.58m 宽只标了 4 格）——激光打在堆体
    未标部分会读作 FREE 造成假阳性；把占据向外膨胀一圈权当"不确定带"，
    残差证据只在膨胀带之外的自由区采集。代价：紧贴已知障碍的变化
    （v1 不覆盖的场景）天然探测不到。
    """

    def __init__(self, data, resolution, origin_x, origin_y,
                 occupied_thresh=0.65, free_thresh=0.25, negate=0,
                 dilation_m=0.25):
        # data: uint8 (h, w)，255=白(自由) 0=黑(占据) 205=灰(未知，map_saver trinary)
        self.data = data
        self.res = float(resolution)
        self.ox = float(origin_x)
        self.oy = float(origin_y)
        self.h, self.w = data.shape
        occ_frac = self._occupancy_fraction(negate)
        self.free = occ_frac <= free_thresh
        self.occ = occ_frac >= occupied_thresh
        self.no_go = self._dilate(self.occ, dilation_m)

    @classmethod
    def from_yaml(cls, path):
        import yaml
        with open(path, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        img = _read_pgm(_sibling(path, meta["image"]))
        return cls(img, meta["resolution"],
                   meta["origin"][0], meta["origin"][1],
                   meta.get("occupied_thresh", 0.65),
                   meta.get("free_thresh", 0.25),
                   meta.get("negate", 0))

    def _occupancy_fraction(self, negate):
        f = self.data.astype(np.float32) / 255.0
        return 1.0 - f if not negate else f

    def _dilate(self, mask, radius_m):
        """圆形结构元膨胀（numpy 平移实现，小图开销可忽略）。"""
        if radius_m <= 0:
            return mask.copy()
        k = int(math.ceil(radius_m / self.res))
        out = mask.copy()
        for dx in range(-k, k + 1):
            for dy in range(-k, k + 1):
                if dx * dx + dy * dy > k * k:
                    continue          # 圆盘近似：只保留半径内的平移
                out |= np.roll(np.roll(mask, dx, axis=1), dy, axis=0)
        return out

    def occupancy(self, x, y):
        """世界坐标 → 'free' | 'occupied' | 'unknown' | 'out'（图外）。"""
        col = int((x - self.ox) / self.res)
        row = int((y - self.oy) / self.res)
        if not (0 <= col < self.w and 0 <= row < self.h):
            return "out"
        # pgm 行 0 是图顶（y 最大）——map_saver 约定需翻转
        r = self.h - 1 - row
        if self.free[r, col]:
            return "free"
        if self.occ[r, col]:
            return "occupied"
        return "unknown"

    def no_go_at(self, x, y):
        """该点是否落在占据膨胀带内（图外也算 no-go）。"""
        col = int((x - self.ox) / self.res)
        row = int((y - self.oy) / self.res)
        if not (0 <= col < self.w and 0 <= row < self.h):
            return True
        return bool(self.no_go[self.h - 1 - row, col])


def _read_pgm(path):
    with open(path, "rb") as f:
        magic = f.readline().strip()
        if magic != b"P5":
            raise ValueError(f"只支持 P5 二进制 pgm：{path}")
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = (int(v) for v in line.split())
        maxval = int(f.readline())
        raw = f.read(w * h)
        data = np.frombuffer(raw, dtype=np.uint8).reshape(h, w)
        if maxval != 255:   # 罕见 16 位 pgm，本项目不会遇到，防御性缩放
            data = (data.astype(np.float32) / maxval * 255).astype(np.uint8)
        return data


def _sibling(yaml_path, image):
    import os
    return image if os.path.isabs(image) else os.path.join(
        os.path.dirname(yaml_path), image)


# ---------------------------------------------------------------- 检测器
class ScanChangeDetector:
    """逐帧喂扫描，累计确认后产出"新增障碍"检测。

    参数：
      map_            : StaticMap
      lidar_offset    : (dx, dy) 扫描 frame 在 base_link 系的安装偏移
      max_range       : 只信这个距离内的回波（远端位姿误差放大残差噪声）
      cell            : 聚类网格粒度（m），也是证据点的去重粒度
      confirm_points  : 一簇累计证据点数达到此值才算确认（多帧累计）
      confirm_scans   : 且至少出现在这么多帧里（抗单帧毛刺）
      warmup_s        : 预热时长（秒，相对首帧）。预热期内的证据格进
                        黑名单永不确认——它们是"地图没标到的常驻物"
                        （SLAM 欠标），不是变化。实车语义 = 首圈巡逻
                        建参考；离线验证时用剧本首个事件时刻作下界。
    """

    def __init__(self, map_, lidar_offset=(0.41, 0.0), max_range=12.0,
                 cell=0.25, confirm_points=25, confirm_scans=3,
                 warmup_s=0.0):
        self.map = map_
        self.dx, self.dy = lidar_offset
        self.max_range = max_range
        self.cell = cell
        self.confirm_points = confirm_points
        self.confirm_scans = confirm_scans
        self.warmup_s = float(warmup_s)
        self.clusters = {}      # key "cx,cy"(格坐标) -> dict(points,scans,first_t,...)
        self.detections = []    # 已确认的检测（按确认时间序）
        self.blocked = set()    # 预热期出现过的证据格（含 8 邻域查询）
        self._t0 = None

    def evidence_points(self, pose, ranges, angle_min, angle_increment,
                        range_min, range_max):
        """一帧扫描 → 落在地图 FREE 格的回波终点（世界系）。

        位姿误差会让远处终点在 FREE/OCCUPIED 边界抖动，所以只取
        明确落在 FREE 内部（离已占据格 ≥1 格）的点，边界带一律不采。
        """
        px, py, yaw = pose
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        # 扫描 frame 原点（base_link 前置偏移旋转到世界系）
        sx = px + cos_y * self.dx - sin_y * self.dy
        sy = py + sin_y * self.dx + cos_y * self.dy
        pts = []
        r_hi = min(range_max, self.max_range)
        for i, r in enumerate(ranges):
            if not (range_min <= r <= r_hi):
                continue
            a = angle_min + i * angle_increment
            ex = sx + math.cos(yaw + a) * r
            ey = sy + math.sin(yaw + a) * r
            if self._free_interior(ex, ey):
                pts.append((ex, ey))
        return pts

    def _free_interior(self, x, y):
        m = self.map
        if m.occupancy(x, y) != "free":
            return False
        return not m.no_go_at(x, y)   # 膨胀带（墙边/欠标障碍带）不采

    def _cluster_key(self, ex, ey):
        """证据点归属的簇键：8 邻域已有簇就并入（增量单链合并）。

        物体（料堆 0.58m 宽）常横跨 cell(0.25m) 边界——不合并的话
        一处变化的证据被劈成两簇，各自永远够不到确认门槛。
        """
        cx = int(math.floor(ex / self.cell))
        cy = int(math.floor(ey / self.cell))
        direct = f"{cx},{cy}"
        if direct in self.clusters:
            return direct
        for ddx in (-1, 0, 1):
            for ddy in (-1, 0, 1):
                if ddx == 0 and ddy == 0:
                    continue
                nk = f"{cx + ddx},{cy + ddy}"
                if nk in self.clusters:
                    return nk
        return direct

    def _is_blocked(self, ex, ey):
        """点及其 8 邻域格是否在预热黑名单里。"""
        cx = int(math.floor(ex / self.cell))
        cy = int(math.floor(ey / self.cell))
        for ddx in (-1, 0, 1):
            for ddy in (-1, 0, 1):
                if f"{cx + ddx},{cy + ddy}" in self.blocked:
                    return True
        return False

    def process_scan(self, pose, ranges, angle_min, angle_increment,
                     range_min, range_max, t=None):
        """喂一帧。返回本帧新确认的检测列表（首次达标的簇）。"""
        if self._t0 is None:
            self._t0 = t if t is not None else 0.0
        in_warmup = (t - self._t0) < self.warmup_s
        pts = self.evidence_points(
            pose, ranges, angle_min, angle_increment, range_min, range_max)
        confirmed_now = []
        touched = set()
        for ex, ey in pts:
            direct = f"{int(math.floor(ex / self.cell))},{int(math.floor(ey / self.cell))}"
            if in_warmup:
                self.blocked.add(direct)   # 常驻未建模物：黑名单，永不确认
                continue
            if self._is_blocked(ex, ey):
                continue
            key = self._cluster_key(ex, ey)
            cl = self.clusters.get(key)
            if cl is None:
                cl = {"n": 0, "scans": 0, "first_t": t,
                      "sx": 0.0, "sy": 0.0, "done": False}
                self.clusters[key] = cl
            cl["n"] += 1
            cl["sx"] += ex
            cl["sy"] += ey
            touched.add(key)
        # 多帧门限只数"本簇真收到点"的帧（同一帧塞够 25 点也算 1 帧）
        for key in touched:
            cl = self.clusters[key]
            cl["scans"] += 1
            if cl["n"] >= self.confirm_points and \
                    cl["scans"] >= self.confirm_scans and not cl["done"]:
                cl["done"] = True
                det = {
                    "x": cl["sx"] / cl["n"],
                    "y": cl["sy"] / cl["n"],
                    "n_points": cl["n"],
                    "first_t": cl["first_t"],
                    "confirm_t": t,
                    "cell": key,
                }
                self.detections.append(det)
                confirmed_now.append(det)
        return confirmed_now

    def to_change_event(self, det, name=None, tag="material_pile"):
        """检测 → 下游 patcher 同款事件 JSON 字符串。"""
        ev = {
            "action": "spawn",
            "name": name or f"scan_det_{det['cell'].replace(',', '_')}",
            "tag": tag,
            "pose": [round(det["x"], 3), round(det["y"], 3), 0.0, 0.0, 0.0, 0.0],
        }
        import json
        return json.dumps(ev, ensure_ascii=False)
