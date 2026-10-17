"""速度限幅的纯逻辑（无 ROS 依赖，可单测）。"""

DEFAULT_MIN_SCALE = 0.2
DEFAULT_MAX_SCALE = 1.0


def clamp_scale(scale, min_scale=DEFAULT_MIN_SCALE, max_scale=DEFAULT_MAX_SCALE):
    """把外部速度比例夹到 [min_scale, max_scale]；非法值回退 1.0。"""
    try:
        s = float(scale)
    except (TypeError, ValueError):
        return 1.0
    if s != s:  # NaN
        return 1.0
    return max(float(min_scale), min(float(max_scale), s))


def scale_twist(linear_x, angular_z, scale):
    """按比例缩放 Twist 的线速度/角速度；返回 (linear_x, angular_z)。"""
    s = clamp_scale(scale)
    return float(linear_x) * s, float(angular_z) * s
