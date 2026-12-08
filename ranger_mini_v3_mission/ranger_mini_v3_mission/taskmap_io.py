#!/usr/bin/env python3
"""S1 任务地图读写：YAML <-> TaskMap 的纯 Python 实现。

设计约定：
- 本模块不 import rclpy；ROS 消息类由调用方以参数传入（taskmap_to_msg），
  这样单测可以只测解析/校验逻辑，节点里再传入真实消息类。
- 归一化后的数据是普通 dict，字段见 `validate_taskmap_data`。
- 角度统一回绕到 (-pi, pi]。
"""

from __future__ import annotations

import math

import numpy as np

DEFAULT_FRAME_ID = 'map'

# RebarNode 状态合法取值（与接口包一致）。
VALID_NODE_STATES = (0, 1, 2, 3)


class TaskMapError(ValueError):
    """任务地图 YAML 内容不合法（缺字段、类型错误、数值越界等）。"""


def wrap_angle(angle):
    """把角度回绕到 (-pi, pi]。"""
    wrapped = math.fmod(float(angle) + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def yaw_to_quaternion(yaw):
    """yaw -> 单位四元数的 (z, w)（roll=pitch=0）。"""
    half = 0.5 * float(yaw)
    return math.sin(half), math.cos(half)


def quaternion_to_yaw(x, y, z, w):
    """单位四元数 -> yaw，只取绕 +Z 的转角。"""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _as_float(value, field):
    if not _is_number(value):
        raise TaskMapError('%s 必须是数字，实际为 %r' % (field, value))
    result = float(value)
    if not math.isfinite(result):
        raise TaskMapError('%s 必须是有限数，实际为 %r' % (field, value))
    return result


def _as_non_negative(value, field):
    result = _as_float(value, field)
    if result < 0.0:
        raise TaskMapError('%s 不能为负，实际为 %r' % (field, result))
    return result


def _parse_vector3(raw, field, default=(0.0, 0.0, 0.0)):
    """解析 [x,y,z] 或 {x,y,z}，缺项用 default。"""
    if raw is None:
        return dict(zip(('x', 'y', 'z'), default))
    if isinstance(raw, dict):
        values = []
        for key, fallback in zip(('x', 'y', 'z'), default):
            if key in raw:
                values.append(_as_float(raw[key], '%s.%s' % (field, key)))
            else:
                values.append(float(fallback))
        return dict(zip(('x', 'y', 'z'), values))
    if isinstance(raw, (list, tuple)):
        if len(raw) not in (2, 3):
            raise TaskMapError('%s 序列长度必须为 2 或 3，实际为 %d' % (field, len(raw)))
        values = [_as_float(v, '%s[%d]' % (field, i)) for i, v in enumerate(raw)]
        values.extend([float(default[2])] * (3 - len(values)))
        return dict(zip(('x', 'y', 'z'), values))
    raise TaskMapError('%s 必须是 {x,y,z} 或 [x,y,z]，实际为 %r' % (field, raw))


def _parse_destination(raw):
    if raw is None:
        raise TaskMapError('缺少必填字段 destination')
    if isinstance(raw, dict):
        if 'x' not in raw or 'y' not in raw:
            raise TaskMapError('destination 必须包含 x、y')
        x = _as_float(raw['x'], 'destination.x')
        y = _as_float(raw['y'], 'destination.y')
        yaw = _as_float(raw.get('yaw', 0.0), 'destination.yaw')
    elif isinstance(raw, (list, tuple)):
        if len(raw) not in (2, 3):
            raise TaskMapError('destination 序列长度必须为 2 或 3，实际为 %d' % len(raw))
        x = _as_float(raw[0], 'destination[0]')
        y = _as_float(raw[1], 'destination[1]')
        yaw = _as_float(raw[2], 'destination[2]') if len(raw) == 3 else 0.0
    else:
        raise TaskMapError('destination 必须是 {x,y,yaw} 或 [x,y,yaw]，实际为 %r' % (raw,))
    return {'x': x, 'y': y, 'yaw': wrap_angle(yaw)}


def _parse_node(raw, index):
    prefix = 'nodes[%d]' % index
    if not isinstance(raw, dict):
        raise TaskMapError('%s 必须是映射（mapping）' % prefix)
    if 'id' not in raw:
        raise TaskMapError('%s 缺少 id' % prefix)
    node_id = raw['id']
    if isinstance(node_id, bool) or not isinstance(node_id, int):
        raise TaskMapError('%s.id 必须是整数，实际为 %r' % (prefix, node_id))
    if node_id < 0:
        raise TaskMapError('%s.id 不能为负' % prefix)
    if 'position' not in raw:
        raise TaskMapError('%s 缺少 position' % prefix)
    position = _parse_vector3(raw['position'], prefix + '.position')
    approach = _parse_vector3(raw.get('approach'), prefix + '.approach')
    state = raw.get('state', 0)
    if isinstance(state, bool) or not isinstance(state, int) or state not in VALID_NODE_STATES:
        raise TaskMapError('%s.state 必须是 %s 之一，实际为 %r'
                           % (prefix, VALID_NODE_STATES, state))
    confidence = _as_float(raw.get('confidence', 1.0), prefix + '.confidence')
    if not 0.0 <= confidence <= 1.0:
        raise TaskMapError('%s.confidence 必须在 [0,1] 内，实际为 %r' % (prefix, confidence))
    return {
        'id': node_id,
        'position': position,
        'approach': approach,
        'state': state,
        'confidence': confidence,
    }


def validate_taskmap_data(data):
    """校验并归一化任务地图字典，返回新 dict；不合法时抛 TaskMapError。"""
    if not isinstance(data, dict):
        raise TaskMapError('任务地图根节点必须是映射（mapping）')

    map_id = data.get('map_id')
    if not isinstance(map_id, str) or not map_id.strip():
        raise TaskMapError('map_id 必须是非空字符串，实际为 %r' % (map_id,))
    frame_id = data.get('frame_id', DEFAULT_FRAME_ID)
    if not isinstance(frame_id, str) or not frame_id.strip():
        raise TaskMapError('frame_id 必须是非空字符串，实际为 %r' % (frame_id,))

    destination = _parse_destination(data.get('destination'))

    extent = _parse_vector3(data.get('extent'), 'extent')
    for key, value in extent.items():
        if value < 0.0:
            raise TaskMapError('extent.%s 不能为负，实际为 %r' % (key, value))

    pitch_x = _as_non_negative(data.get('pitch_x', 0.0), 'pitch_x')
    pitch_y = _as_non_negative(data.get('pitch_y', 0.0), 'pitch_y')

    raw_nodes = data.get('nodes', [])
    if raw_nodes is None:
        raw_nodes = []
    if not isinstance(raw_nodes, (list, tuple)):
        raise TaskMapError('nodes 必须是列表')
    nodes = [_parse_node(raw, i) for i, raw in enumerate(raw_nodes)]
    seen = set()
    for node in nodes:
        if node['id'] in seen:
            raise TaskMapError('nodes 中存在重复 id=%d' % node['id'])
        seen.add(node['id'])

    return {
        'map_id': map_id.strip(),
        'frame_id': frame_id.strip(),
        'destination': destination,
        'extent': extent,
        'pitch_x': pitch_x,
        'pitch_y': pitch_y,
        'nodes': nodes,
    }


def apply_gaussian_noise(data, sigma, seed=0):
    """对 destination 与各 node 的 x/y 加独立高斯噪声（返回新 dict）。

    用 numpy 固定种子生成器，同一份输入 + 同一个 seed 结果完全一致。
    抽样顺序：destination.x, destination.y，然后按 nodes 顺序逐个 x/y。
    """
    sigma = _as_non_negative(sigma, 'noise_sigma')
    result = {
        'map_id': data['map_id'],
        'frame_id': data['frame_id'],
        'destination': dict(data['destination']),
        'extent': dict(data['extent']),
        'pitch_x': data['pitch_x'],
        'pitch_y': data['pitch_y'],
        'nodes': [],
    }
    if sigma == 0.0:
        result['nodes'] = [
            {**node, 'position': dict(node['position']), 'approach': dict(node['approach'])}
            for node in data['nodes']
        ]
        return result

    rng = np.random.default_rng(seed)

    def noisy(value):
        return float(value + rng.normal(0.0, sigma))

    result['destination']['x'] = noisy(result['destination']['x'])
    result['destination']['y'] = noisy(result['destination']['y'])
    for node in data['nodes']:
        new_node = {
            **node,
            'position': dict(node['position']),
            'approach': dict(node['approach']),
        }
        new_node['position']['x'] = noisy(new_node['position']['x'])
        new_node['position']['y'] = noisy(new_node['position']['y'])
        result['nodes'].append(new_node)
    return result


def load_taskmap_yaml(path, noise_sigma=0.0, seed=0):
    """读取 YAML -> 校验 -> 可选噪声，返回归一化 dict。"""
    import yaml  # 延迟导入，纯逻辑测试环境没有 yaml 时也能用其它函数

    try:
        with open(path, 'r', encoding='utf-8') as handle:
            raw = yaml.safe_load(handle)
    except FileNotFoundError:
        raise TaskMapError('任务地图文件不存在：%s' % path)
    except yaml.YAMLError as exc:
        raise TaskMapError('任务地图 YAML 解析失败：%s' % exc)
    data = validate_taskmap_data(raw)
    return apply_gaussian_noise(data, noise_sigma, seed)


def taskmap_to_msg(data, task_map_cls):
    """归一化 dict -> 接口包 TaskMap 消息（消息类由调用方传入）。"""
    msg = task_map_cls()
    msg.header.frame_id = data['frame_id']
    msg.map_id = data['map_id']

    dest = data['destination']
    msg.destination.position.x = dest['x']
    msg.destination.position.y = dest['y']
    msg.destination.position.z = 0.0
    z, w = yaw_to_quaternion(dest['yaw'])
    msg.destination.orientation.z = z
    msg.destination.orientation.w = w

    msg.extent.x = data['extent']['x']
    msg.extent.y = data['extent']['y']
    msg.extent.z = data['extent']['z']
    msg.pitch_x = data['pitch_x']
    msg.pitch_y = data['pitch_y']

    # ROS 2 Python 的序列字段是 list，元素需要显式构造后 append。
    from ranger_mini_v3_interfaces.msg import RebarNode
    for node in data['nodes']:
        rebar = RebarNode()
        msg.nodes.append(rebar)
        rebar.id = node['id']
        rebar.position.x = node['position']['x']
        rebar.position.y = node['position']['y']
        rebar.position.z = node['position']['z']
        rebar.approach.x = node['approach']['x']
        rebar.approach.y = node['approach']['y']
        rebar.approach.z = node['approach']['z']
        rebar.state = node['state']
        rebar.confidence = node['confidence']
    return msg


def msg_to_data(msg):
    """接口包 TaskMap 消息 -> 归一化 dict（用于往返一致性检查）。"""
    dest_yaw = quaternion_to_yaw(
        msg.destination.orientation.x,
        msg.destination.orientation.y,
        msg.destination.orientation.z,
        msg.destination.orientation.w,
    )
    nodes = []
    for rebar in msg.nodes:
        nodes.append({
            'id': int(rebar.id),
            'position': {'x': rebar.position.x, 'y': rebar.position.y, 'z': rebar.position.z},
            'approach': {'x': rebar.approach.x, 'y': rebar.approach.y, 'z': rebar.approach.z},
            'state': int(rebar.state),
            'confidence': float(rebar.confidence),
        })
    return {
        'map_id': msg.map_id,
        'frame_id': msg.header.frame_id,
        'destination': {'x': msg.destination.position.x,
                        'y': msg.destination.position.y,
                        'yaw': wrap_angle(dest_yaw)},
        'extent': {'x': msg.extent.x, 'y': msg.extent.y, 'z': msg.extent.z},
        'pitch_x': float(msg.pitch_x),
        'pitch_y': float(msg.pitch_y),
        'nodes': nodes,
    }


def filter_taskmap_data(data, keep_node_ids):
    """按保留的节点 ID 过滤任务地图 dict，供补站重规划使用。"""
    keep = {int(v) for v in keep_node_ids}
    return {
        'map_id': data['map_id'],
        'frame_id': data['frame_id'],
        'destination': dict(data['destination']),
        'extent': dict(data['extent']),
        'pitch_x': data['pitch_x'],
        'pitch_y': data['pitch_y'],
        'nodes': [
            {**n, 'position': dict(n['position']), 'approach': dict(n['approach'])}
            for n in data['nodes']
            if int(n['id']) in keep
        ],
    }


def filter_taskmap_msg(msg, keep_node_ids):
    """按保留节点 ID 构造过滤后的 ``TaskMap`` ROS 消息（补站用）。"""
    keep = {int(v) for v in keep_node_ids}
    out = type(msg)()
    out.header = msg.header
    out.map_id = msg.map_id
    out.destination = msg.destination
    out.extent = msg.extent
    out.pitch_x = msg.pitch_x
    out.pitch_y = msg.pitch_y
    out.nodes = [node for node in msg.nodes if int(node.id) in keep]
    return out


def load_target_prior_yaml(path):
    """从任务 YAML 可选读取 ``target_prior`` 块；不存在时返回 None。"""
    import yaml

    try:
        with open(path, 'r', encoding='utf-8') as handle:
            raw = yaml.safe_load(handle) or {}
    except (FileNotFoundError, yaml.YAMLError):
        return None
    prior = raw.get('target_prior')
    if not isinstance(prior, dict):
        return None
    kind_raw = prior.get('target_type', 'flat')
    if isinstance(kind_raw, int):
        target_type = int(kind_raw)
    else:
        target_type = 0 if str(kind_raw).strip().lower() == 'vertical' else 1
    rough = _parse_destination(prior.get('rough_pose'))
    size = _parse_vector3(prior.get('size'), 'target_prior.size')
    return {
        'frame_id': str(prior.get('frame_id', 'map')).strip() or 'map',
        'target_id': str(prior.get('target_id', raw.get('map_id', 'target'))),
        'target_type': target_type,
        'rough_pose': rough,
        'size': size,
        'z_min': _as_float(prior.get('z_min', 0.05), 'target_prior.z_min'),
        'z_max': _as_float(prior.get('z_max', 0.80), 'target_prior.z_max'),
    }


def _parse_half_pair(raw, field):
    """解析 ``outer_half`` / ``inner_half``：支持 [x, y] 或 {x, y}。"""
    if isinstance(raw, dict):
        values = []
        for key in ('x', 'y'):
            if key not in raw:
                raise TaskMapError('%s 必须包含 x、y' % field)
            values.append(_as_non_negative(raw[key], '%s.%s' % (field, key)))
        return values
    if isinstance(raw, (list, tuple)):
        if len(raw) != 2:
            raise TaskMapError('%s 序列长度必须为 2，实际为 %d' % (field, len(raw)))
        return [_as_non_negative(v, '%s[%d]' % (field, i)) for i, v in enumerate(raw)]
    raise TaskMapError('%s 必须是 {x,y} 或 [x,y]，实际为 %r' % (field, raw))


def load_support_prior_yaml(path):
    """从任务 YAML 可选读取 ``support_prior`` 块；不存在时返回 None。

    几何模型为目标系下**同心双矩形面框**：外框半尺寸 ``outer_half``、内框半尺寸
    ``inner_half``（单框场景填 0）。未声明支撑的任务不发布该话题，感知侧 100%
    走原有拟合路径（向后兼容）。
    """
    import yaml

    try:
        with open(path, 'r', encoding='utf-8') as handle:
            raw = yaml.safe_load(handle) or {}
    except (FileNotFoundError, yaml.YAMLError):
        return None
    support = raw.get('support_prior')
    if not isinstance(support, dict):
        return None
    outer = _parse_half_pair(support.get('outer_half'), 'support_prior.outer_half')
    inner_raw = support.get('inner_half', [0.0, 0.0])
    inner = _parse_half_pair(inner_raw, 'support_prior.inner_half')
    for axis in (0, 1):
        if inner[axis] >= outer[axis]:
            raise TaskMapError(
                'support_prior.inner_half 必须小于 outer_half（轴 %d：%.3f >= %.3f）'
                % (axis, inner[axis], outer[axis]))
    enabled = support.get('enabled', True)
    if not isinstance(enabled, bool):
        raise TaskMapError('support_prior.enabled 必须是布尔值，实际为 %r' % (enabled,))
    return {
        'frame_id': str(support.get('frame_id', 'map')).strip() or 'map',
        'target_id': str(support.get('target_id', raw.get('map_id', 'target'))),
        'enabled': enabled,
        'outer_half_x': outer[0],
        'outer_half_y': outer[1],
        'inner_half_x': inner[0],
        'inner_half_y': inner[1],
    }
