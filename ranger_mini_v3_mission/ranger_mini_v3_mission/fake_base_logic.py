"""假底盘的纯逻辑：独轮车积分、带噪声的位姿估计、导航到点的滑行插值。

无 ROS import，可单测。仅用于无 Gazebo/Nav2 的联调，不代表任何真实底盘的动力学。
故意与仿真底盘链路保持同一约束：只响应 vx 与 wz，忽略 vy
（cmd_vel_to_joints.py 只读 linear.x 与 angular.z）。
"""
import math
import random


def wrap_angle(a):
    """规范化到 (-pi, pi]。"""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def step_unicycle(pose, vx, wz, dt):
    """独轮车一步积分（中点法）。pose = (x, y, yaw)。"""
    x, y, yaw = pose
    mid = yaw + 0.5 * wz * dt
    return (x + vx * math.cos(mid) * dt,
            y + vx * math.sin(mid) * dt,
            wrap_angle(yaw + wz * dt))


def clamp(v, limit):
    return max(-limit, min(limit, v))


class NoisyEstimator:
    """位姿估计 = 真值 + 高斯噪声（固定种子）。sigma 为 0 时原样返回。"""

    def __init__(self, sigma_xy=0.0, sigma_yaw=0.0, seed=0):
        self._sxy = float(sigma_xy)
        self._syaw = float(sigma_yaw)
        self._rng = random.Random(seed)

    def estimate(self, pose):
        if self._sxy <= 0.0 and self._syaw <= 0.0:
            return pose
        return (pose[0] + self._rng.gauss(0.0, self._sxy),
                pose[1] + self._rng.gauss(0.0, self._sxy),
                wrap_angle(pose[2] + self._rng.gauss(0.0, self._syaw)))


def goal_with_error(goal, sigma_xy, sigma_yaw, rng):
    """模拟 Nav2 到点后的残余误差：目标 + 高斯扰动。"""
    return (goal[0] + rng.gauss(0.0, sigma_xy) if sigma_xy > 0 else goal[0],
            goal[1] + rng.gauss(0.0, sigma_xy) if sigma_xy > 0 else goal[1],
            wrap_angle(goal[2] + (rng.gauss(0.0, sigma_yaw) if sigma_yaw > 0 else 0.0)))


def glide_pose(start, end, frac):
    """start→end 的线性插值（yaw 取最短弧）。frac 取 [0, 1]。"""
    f = max(0.0, min(1.0, frac))
    dyaw = wrap_angle(end[2] - start[2])
    return (start[0] + (end[0] - start[0]) * f,
            start[1] + (end[1] - start[1]) * f,
            wrap_angle(start[2] + dyaw * f))
