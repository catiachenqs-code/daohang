#!/usr/bin/env python3
"""航点巡逻驱动器 v3：订阅里程计，P 控制发 /cmd_vel 依次走航点。

v3 改动（2026-10-28）：
  - /odom 兜底：同时订阅 /ground_truth/odom 与 /odom（仿真里两者恒等），
    谁有消息用谁——2026-10-14 中档冒烟第 2/3 轮死于真值话题数据面断流，
    双订阅消掉这一失败模式；心跳与断流探针带来源标注
v2 改动：
  - 心跳日志（含位姿/目标/指令），无论走到哪一步每5s必打一行
  - 旋转卡死诊断：持续大航向差时打印 ROTATION_STUCK（方向符号问题的活证据）
  - 全部 print 立即 flush；从 Linux 家目录运行（避开 /mnt 9p 抖动）
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

WPTS = [
    (3.5, 3.2), (5.0, 3.4), (6.5, 3.4),
    (8.0, 4.4), (9.3, 4.4), (10.4, 4.0),   # 东北角
    (10.4, 2.0),                            # 沿东墙南下（v2: 补东墙观测）
    (9.8, 1.2), (8.2, 1.0),                 # 东南角压南（v3）
    (6.5, 0.9), (4.5, 0.9), (2.8, 1.0),     # v3: 南带横扫（实测南侧开放无边，纯覆盖自由空间）
    (2.6, 1.4), (2.6, 3.2), (3.2, 4.4),
    (5.0, 4.2), (8.0, 4.4), (10.4, 4.0),    # v3.1: 北侧回程后东墙复扫一遍（东墙曾变淡）
    (10.4, 2.0), (9.5, 3.0),
    (2.3, 2.4),
]


def parse_waypoints(argv):
    """--waypoints "x1,y1;x2,y2;..."（中/重档扫描航点，2026-10-28）。

    解析失败返回 None（退回默认全房 WPTS），不让拼写错误静默吞掉航点——
    解析出空列表时 raise，因为"零航点扫描"必然是调用侧 bug。
    """
    if "--waypoints" not in argv:
        return None
    i = argv.index("--waypoints")
    if i + 1 >= len(argv):
        raise SystemExit("--waypoints 需要一个参数")
    wpts = []
    try:
        for pair in argv[i + 1].split(";"):
            xs, ys = pair.split(",")
            wpts.append((float(xs), float(ys)))
    except ValueError as e:
        raise SystemExit(f"--waypoints 格式非法（应为 x,y;x,y）：{e}")
    if not wpts:
        raise SystemExit("--waypoints 解析出 0 个航点")
    return wpts


CLI_WPTS = parse_waypoints(sys.argv[1:])
if CLI_WPTS:
    WPTS = CLI_WPTS   # 模块级重绑定：闭包读全局名，天然生效

V = 0.18
W_ANG = 0.35
REACH = 0.25
STALL = 40.0
TOTAL = 1200.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init()
    node = rclpy.create_node("patrol_driver")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)
    st = {
        "pose": None, "i": 0, "stall_t": time.monotonic(),
        "hb_t": 0.0, "pub_cnt": 0, "rot_since": None, "t0": time.monotonic(),
        "done": False,
    }

    def on_odom(m, src):
        p = m.pose.pose
        st["pose"] = (p.position.x, p.position.y, yaw_of(p.orientation))
        st["src"] = src
        st["last_msg"] = time.monotonic()

    node.create_subscription(Odometry, "/ground_truth/odom",
                             lambda m: on_odom(m, "gt"), 10)
    node.create_subscription(Odometry, "/odom",
                             lambda m: on_odom(m, "odom"), 10)

    def heartbeat(tag):
        now = time.monotonic()
        if now - st["hb_t"] > 5.0:
            st["hb_t"] = now
            p = st["pose"]
            ps = f"({p[0]:.2f},{p[1]:.2f},{p[2]:+.2f})" if p else "无"
            tgt = WPTS[min(st["i"], len(WPTS) - 1)]
            src = st.get("src", "-")
            print(f"[hb] {tag} 位姿{ps}({src}) WP{st['i']}{tgt} 已发{st['pub_cnt']}",
                  flush=True)
            if p and now - st.get("last_msg", now) > 5.0:
                print(f"[probe] 里程计断流 {now - st['last_msg']:.1f}s"
                      f"（最后来源 {src}）", flush=True)

    def tick():
        if st["done"]:
            return
        if st["pose"] is None:
            heartbeat("等odom")
            return
        now = time.monotonic()
        x, y, th = st["pose"]

        if now - st["stall_t"] > STALL:
            print(f"[patrol] WP{st['i']} 超时未达，跳过", flush=True)
            st["i"] += 1
            st["stall_t"] = now
            st["rot_since"] = None
        if st["i"] >= len(WPTS):
            pub.publish(Twist())
            print("[patrol] PATROL_DONE", flush=True)
            if CLI_WPTS:
                print("[patrol] REBUILD_DONE", flush=True)
            st["done"] = True
            rclpy.shutdown()
            return

        tx, ty = WPTS[st["i"]]
        dx, dy = tx - x, ty - y
        d = math.hypot(dx, dy)
        if d < REACH:
            print(f"[patrol] WP{st['i']} ({tx},{ty}) 已到达", flush=True)
            st["i"] += 1
            st["stall_t"] = now
            st["rot_since"] = None
            return

        tgt = math.atan2(dy, dx)
        err = math.atan2(math.sin(tgt - th), math.cos(tgt - th))
        t = Twist()
        if abs(err) > 0.6:
            t.angular.z = W_ANG * (1.0 if err > 0 else -1.0)
            if st["rot_since"] is None:
                st["rot_since"] = now
            elif now - st["rot_since"] > 15.0:
                print(f"[patrol] ROTATION_STUCK err={err:+.2f} th={th:+.2f} "
                      f"tgt={tgt:+.2f}（持续纯转15s+，疑似转向符号问题）",
                      flush=True)
                st["rot_since"] = now
        else:
            st["rot_since"] = None
            t.angular.z = max(-W_ANG, min(W_ANG, 1.5 * err))
            t.linear.x = V if abs(err) < 0.3 else 0.08
        pub.publish(t)
        st["pub_cnt"] += 1
        heartbeat("行进" if t.linear.x else "转向")

    def watchdog():
        if time.monotonic() - st["t0"] > TOTAL and not st["done"]:
            pub.publish(Twist())
            print("[patrol] 总时长超限，停车收工", flush=True)
            st["done"] = True
            rclpy.shutdown()

    node.create_timer(0.1, tick)
    node.create_timer(5.0, watchdog)
    try:
        rclpy.spin(node)
    except Exception as e:
        print(f"[patrol] spin异常退出: {type(e).__name__}: {e}", flush=True)


if __name__ == "__main__":
    main()
