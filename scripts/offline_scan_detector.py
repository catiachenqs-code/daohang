#!/usr/bin/env python3
"""F3 感知前端离线验证：scan-to-map 残差检测器 × 真实实验 rosbag。

纯 Windows 侧运行（rosbags 库解码 db3，不依赖 ROS/WSL），对
ranger_mini_v3_navigation/scan_change_detector.py 做离线回放验证：

  正对照：experiments/pile_light/run_N/bag —— t=20s 在 (8.0,2.6) 出现新料堆，
          t=60s 挪到 (9.6,4.3)。期望：两处先后各出一个检测，位置误差 <0.6m。
  负对照：experiments/baseline/run_N/bag —— 无任何变化。期望：零检测。

用法（Git Bash，D:\\导航 下）：
  python scripts/offline_scan_detector.py experiments/pile_light/run_1/bag \
      --gt 20,8.0,2.6 --gt 60,9.6,4.3
  python scripts/offline_scan_detector.py experiments/baseline/run_1/bag

证据口径：单 bag = "本轮观察到"，n≥3 且一致才说"检测器可用"（守则二）。
位姿源 /ground_truth/odom（仿真世界坐标 = 地图坐标）；t 用扫描头时间戳
（仿真钟）。v1 只测"新增"（move 的到达位算新增，离开位不测——消失检测 v2）。
"""
import argparse
import bisect
import math
import os
import sys

_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# 注意：插入的是 ament 包外层目录（setup.py 所在层，与 test 文件同款路径），
# 从仓库根插 '.' 会让无 __init__.py 的外层目录以命名空间包身份遮蔽内层真包。
sys.path.insert(0, os.path.join(_REPO, "ranger_mini_v3_navigation"))

from ranger_mini_v3_navigation.scan_change_detector import (  # noqa: E402
    ScanChangeDetector, StaticMap)

from rosbags.rosbag2 import Reader                      # noqa: E402
from rosbags.typesys import Stores, get_typestore       # noqa: E402


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bag", help="rosbag2 目录（含 metadata.yaml）")
    ap.add_argument("--map", default=os.path.join(
        _REPO, "ranger_mini_v3_nav2", "maps", "lab.yaml"))
    ap.add_argument("--gt", action="append", default=[],
                    help="真值事件 t,x,y（可重复给多个）")
    ap.add_argument("--scan-topic", default="/scan")
    ap.add_argument("--pose-topic", default="/ground_truth/odom")
    ap.add_argument("--max-range", type=float, default=12.0)
    ap.add_argument("--confirm-points", type=int, default=25)
    ap.add_argument("--confirm-scans", type=int, default=3)
    ap.add_argument("--hit-radius", type=float, default=0.6)
    args = ap.parse_args()

    static_map = StaticMap.from_yaml(args.map)
    det = ScanChangeDetector(
        static_map, max_range=args.max_range,
        confirm_points=args.confirm_points,
        confirm_scans=args.confirm_scans)

    typestore = get_typestore(Stores.ROS2_HUMBLE)
    odom_t, odom_pose = [], []          # 平行数组：时间戳秒 + (x, y, yaw)
    scans = []                          # (t, msg)
    with Reader(args.bag) as reader:
        want = {args.scan_topic, args.pose_topic}
        for conn, _tstamp, raw in reader.messages(
                connections=[c for c in reader.connections
                             if c.topic in want]):
            msg = typestore.deserialize_cdr(raw, conn.msgtype)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if conn.topic == args.pose_topic:
                p = msg.pose.pose
                odom_t.append(t)
                odom_pose.append((p.position.x, p.position.y,
                                  yaw_from_quat(p.orientation)))
            else:
                scans.append((t, msg))

    if not odom_t or not scans:
        print(f"FAIL bag 缺话题：pose {len(odom_t)} 条 / scan {len(scans)} 条")
        return 2
    print(f"bag: {len(scans)} 帧扫描, {len(odom_t)} 条位姿；"
          f"首位姿 {odom_pose[0][0]:.2f},{odom_pose[0][1]:.2f},"
          f"yaw {math.degrees(odom_pose[0][2]):.0f}°（期望≈2.3,2.4,90°）")

    def pose_at(t):
        i = bisect.bisect_left(odom_t, t)
        i = min(max(i, 0), len(odom_t) - 1)
        return odom_pose[i]

    t0 = scans[0][0]
    n_ev = 0
    for t, msg in scans:
        new = det.process_scan(
            pose_at(t), list(msg.ranges),
            msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max, t=t)
        n_ev += len(new)
        for d in new:
            print(f"  [检测] t=+{t - t0:6.1f}s  ({d['x']:.2f}, {d['y']:.2f})"
                  f"  n={d['n_points']}  首见=+{d['first_t'] - t0:.1f}s")

    # ---- 评分 ----
    gts = []
    for g in args.gt:
        t, x, y = (float(v) for v in g.split(","))
        gts.append((t + t0, x, y))
    ok = True
    for gt_t, gx, gy in gts:
        hits = [d for d in det.detections
                if math.hypot(d["x"] - gx, d["y"] - gy) <= args.hit_radius
                and d["confirm_t"] >= gt_t - 1.0]
        if hits:
            d = min(hits, key=lambda d: abs(d["confirm_t"] - gt_t))
            print(f"HIT  真值({gx},{gy})@+{gt_t - t0:.0f}s → "
                  f"检测({d['x']:.2f},{d['y']:.2f})@+{d['confirm_t'] - t0:.1f}s"
                  f"  延迟 {d['confirm_t'] - gt_t:.1f}s  "
                  f"误差 {math.hypot(d['x'] - gx, d['y'] - gy):.2f}m")
        else:
            print(f"MISS 真值({gx},{gy})@+{gt_t - t0:.0f}s 无命中检测")
            ok = False
    matched = set()
    for gt_t, gx, gy in gts:
        for d in det.detections:
            if math.hypot(d["x"] - gx, d["y"] - gy) <= args.hit_radius:
                matched.add(id(d))
    fps = [d for d in det.detections if id(d) not in matched]
    for d in fps:
        print(f"FP?  未匹配检测 ({d['x']:.2f}, {d['y']:.2f})"
              f"@+{d['confirm_t'] - t0:.1f}s  n={d['n_points']}")
    if not gts:
        print(f"（负对照模式）总检测数 = {len(det.detections)}，"
              f"期望 0")
        ok = len(det.detections) == 0
    else:
        print(f"总计：检测 {len(det.detections)} 处，真值 {len(gts)} 处，"
              f"未匹配 {len(fps)} 处")
        ok = ok and not fps
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
