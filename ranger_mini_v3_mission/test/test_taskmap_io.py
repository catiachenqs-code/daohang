#!/usr/bin/env python3
"""taskmap_io 单测：YAML <-> TaskMap 往返、非法输入、噪声确定性。"""

import math
import os

import numpy as np
import pytest
import yaml

from ranger_mini_v3_interfaces.msg import TaskMap

from ranger_mini_v3_mission.taskmap_io import (TaskMapError, apply_gaussian_noise,
                                               filter_taskmap_data, filter_taskmap_msg,
                                               load_support_prior_yaml,
                                               load_target_prior_yaml, load_taskmap_yaml,
                                               msg_to_data, taskmap_to_msg,
                                               validate_taskmap_data, wrap_angle)

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.dirname(HERE)
DEST_EXAMPLE = os.path.join(PKG_ROOT, 'config', 'destination_example.yaml')
GRID_EXAMPLE = os.path.join(PKG_ROOT, 'config', 'synthetic_grid_example.yaml')


def _write_yaml(tmp_path, data, name='map.yaml'):
    path = tmp_path / name
    with open(path, 'w', encoding='utf-8') as handle:
        yaml.safe_dump(data, handle, allow_unicode=True)
    return path


def _base_data():
    return {
        'map_id': 'unit_test',
        'frame_id': 'map',
        'destination': {'x': 1.5, 'y': -2.0, 'yaw': 0.4},
        'extent': [0.5, 0.3, 0.0],
        'pitch_x': 0.2,
        'pitch_y': 0.25,
        'nodes': [
            {'id': 3, 'position': [1.0, 2.0, 0.5],
             'approach': [0.0, 0.0, -1.0], 'state': 2, 'confidence': 0.7},
        ],
    }


@pytest.mark.parametrize('path', [DEST_EXAMPLE, GRID_EXAMPLE])
def test_example_yaml_taskmap_roundtrip(path):
    data = load_taskmap_yaml(path)
    msg = taskmap_to_msg(data, TaskMap)
    back = msg_to_data(msg)

    assert back['map_id'] == data['map_id']
    assert back['frame_id'] == 'map'
    assert back['destination']['x'] == pytest.approx(data['destination']['x'])
    assert back['destination']['y'] == pytest.approx(data['destination']['y'])
    assert back['destination']['yaw'] == pytest.approx(data['destination']['yaw'])
    assert back['extent'] == pytest.approx(data['extent'])
    assert back['pitch_x'] == pytest.approx(data['pitch_x'])
    assert back['pitch_y'] == pytest.approx(data['pitch_y'])
    assert len(back['nodes']) == len(data['nodes'])
    for got, want in zip(back['nodes'], data['nodes']):
        assert got['id'] == want['id']
        assert got['position']['x'] == pytest.approx(want['position']['x'])
        assert got['position']['y'] == pytest.approx(want['position']['y'])
        assert got['approach']['z'] == pytest.approx(want['approach']['z'])
        assert got['state'] == want['state']
        assert got['confidence'] == pytest.approx(want['confidence'])


def test_destination_example_values():
    data = load_taskmap_yaml(DEST_EXAMPLE)
    assert data['map_id'] == 'destination_example'
    assert data['destination']['x'] == pytest.approx(3.5)
    assert data['destination']['y'] == pytest.approx(3.2)
    assert data['destination']['yaw'] == pytest.approx(0.0)
    assert data['nodes'] == []


def test_sequence_destination_and_defaults():
    data = validate_taskmap_data({
        'map_id': 'seq', 'destination': [1.0, 2.0, math.pi / 2],
    })
    assert data['frame_id'] == 'map'
    assert data['destination']['yaw'] == pytest.approx(math.pi / 2)
    assert data['extent'] == {'x': 0.0, 'y': 0.0, 'z': 0.0}
    assert data['pitch_x'] == 0.0
    assert data['nodes'] == []


def test_yaw_is_wrapped():
    data = validate_taskmap_data({
        'map_id': 'yaw', 'destination': {'x': 0.0, 'y': 0.0, 'yaw': 4.0},
    })
    assert data['destination']['yaw'] == pytest.approx(wrap_angle(4.0))
    assert -math.pi < data['destination']['yaw'] <= math.pi


@pytest.mark.parametrize('mutation, expected', [
    (lambda d: d.pop('map_id'), 'map_id'),
    (lambda d: d.pop('destination'), 'destination'),
    (lambda d: d['destination'].pop('x'), 'destination'),
    (lambda d: d.__setitem__('pitch_x', -0.1), 'pitch_x'),
    (lambda d: d.__setitem__('extent', [0.1, -1.0, 0.0]), 'extent.y'),
    (lambda d: d['nodes'][0].pop('id'), 'nodes[0]'),
    (lambda d: d['nodes'][0].__setitem__('state', 9), 'state'),
    (lambda d: d['nodes'][0].__setitem__('confidence', 1.5), 'confidence'),
    (lambda d: d['nodes'].append({'id': 3, 'position': [0, 0, 0]}), '重复'),
])
def test_invalid_data_raises_with_field(tmp_path, mutation, expected):
    raw = _base_data()
    mutation(raw)
    path = _write_yaml(tmp_path, raw)
    with pytest.raises(TaskMapError) as excinfo:
        load_taskmap_yaml(path)
    assert expected in str(excinfo.value)


def test_missing_file_raises():
    with pytest.raises(TaskMapError) as excinfo:
        load_taskmap_yaml('/nonexistent/taskmap.yaml')
    assert '不存在' in str(excinfo.value)


def test_node_roundtrip_keeps_state_and_confidence():
    raw = _base_data()
    data = validate_taskmap_data(raw)
    back = msg_to_data(taskmap_to_msg(data, TaskMap))
    node = back['nodes'][0]
    assert node['id'] == 3
    assert node['state'] == 2
    assert node['confidence'] == pytest.approx(0.7)
    assert node['position']['z'] == pytest.approx(0.5)


def test_noise_deterministic_and_zero_sigma_exact(tmp_path):
    path = _write_yaml(tmp_path, _base_data())

    first = load_taskmap_yaml(path, noise_sigma=0.1, seed=7)
    second = load_taskmap_yaml(path, noise_sigma=0.1, seed=7)
    assert first == second

    # 用同样的 numpy 生成器独立复算期望值：destination.x, y，然后 node1 x, y。
    rng = np.random.default_rng(7)
    base = validate_taskmap_data(_base_data())
    expect_dx = base['destination']['x'] + rng.normal(0.0, 0.1)
    expect_dy = base['destination']['y'] + rng.normal(0.0, 0.1)
    expect_nx = base['nodes'][0]['position']['x'] + rng.normal(0.0, 0.1)
    expect_ny = base['nodes'][0]['position']['y'] + rng.normal(0.0, 0.1)
    assert first['destination']['x'] == pytest.approx(expect_dx)
    assert first['destination']['y'] == pytest.approx(expect_dy)
    assert first['nodes'][0]['position']['x'] == pytest.approx(expect_nx)
    assert first['nodes'][0]['position']['y'] == pytest.approx(expect_ny)

    other = load_taskmap_yaml(path, noise_sigma=0.1, seed=8)
    assert other['destination']['x'] != pytest.approx(first['destination']['x'])

    clean = load_taskmap_yaml(path, noise_sigma=0.0, seed=7)
    assert clean['destination']['x'] == pytest.approx(base['destination']['x'])
    assert clean['destination']['y'] == pytest.approx(base['destination']['y'])


def test_filter_taskmap_data_and_msg_for_replan():
    raw = _base_data()
    raw['nodes'].extend([
        {'id': 5, 'position': [0.2, 0.4, 0.5]},
        {'id': 8, 'position': [-0.2, 0.4, 0.5]},
    ])
    data = validate_taskmap_data(raw)
    filtered_dict = filter_taskmap_data(data, [8, 3])
    assert [n['id'] for n in filtered_dict['nodes']] == [3, 8]

    msg = taskmap_to_msg(data, TaskMap)
    filtered_msg = filter_taskmap_msg(msg, [5])
    assert filtered_msg.map_id == msg.map_id
    assert filtered_msg.header.frame_id == msg.header.frame_id
    assert [n.id for n in filtered_msg.nodes] == [5]


def test_load_target_prior_yaml_variants(tmp_path):
    flat_cfg = os.path.join(PKG_ROOT, 'config', 'target_flat_task.yaml')
    vert_cfg = os.path.join(PKG_ROOT, 'config', 'target_vertical_task.yaml')
    table_cfg = os.path.join(PKG_ROOT, 'config', 'target_rebar_table_task.yaml')

    p_flat = load_target_prior_yaml(flat_cfg)
    assert p_flat is not None and p_flat['target_type'] == 1
    assert p_flat['size']['x'] == pytest.approx(0.58)

    p_vert = load_target_prior_yaml(vert_cfg)
    assert p_vert is not None and p_vert['target_type'] == 0

    p_table = load_target_prior_yaml(table_cfg)
    # V5 方案（总调度 2026-12-08 拍板，派工单 #15）：感知目标改为**台车下方金属框**
    # （cart_frame box 1.54x0.74x0.20，世界 z 0.100-0.300），不再用台面/网片尺寸。
    # 依据：AIMemory/m2_2_offline_visibility_bz0.31.log —— 相机离地 0.23 m 低于台面板
    # z 0.300-0.330 m，台面板遮挡导致原高度带（0.28-0.48）内零有效观测。
    assert p_table is not None and p_table['size'] == pytest.approx(
        {'x': 1.54, 'y': 0.74, 'z': 0.30})
    assert p_table['z_min'] == pytest.approx(0.10)
    assert p_table['z_max'] == pytest.approx(0.34)

    # V5 同时声明 support_prior（方案 A 支撑反推，outer 0.77/0.37，inner 0 = 无中空支撑面）
    table_support = load_support_prior_yaml(table_cfg)
    assert table_support is not None
    assert table_support['enabled'] is True
    assert table_support['target_id'] == 'rebar_tying_table'
    assert table_support['outer_half_x'] == pytest.approx(0.77)
    assert table_support['outer_half_y'] == pytest.approx(0.37)
    assert table_support['inner_half_x'] == pytest.approx(0.0)
    assert table_support['inner_half_y'] == pytest.approx(0.0)

    # 无 target_prior 块及不存在的文件均返回 None
    assert load_target_prior_yaml(DEST_EXAMPLE) is None
    assert load_target_prior_yaml(str(tmp_path / 'missing.yaml')) is None


def test_load_support_prior_yaml_variants(tmp_path):
    """派工单 #11 第二段：可选支撑外廓先验（同心双矩形面框）。"""
    flat_cfg = os.path.join(PKG_ROOT, 'config', 'target_flat_task.yaml')
    support = load_support_prior_yaml(flat_cfg)
    assert support is not None
    assert support['enabled'] is True
    assert support['outer_half_x'] == pytest.approx(0.36)
    assert support['outer_half_y'] == pytest.approx(0.36)
    assert support['inner_half_x'] == pytest.approx(0.16)
    assert support['inner_half_y'] == pytest.approx(0.16)

    # 未声明 support_prior 的任务返回 None（感知侧 100% 走原有拟合路径）
    assert load_support_prior_yaml(DEST_EXAMPLE) is None
    assert load_support_prior_yaml(str(tmp_path / 'missing.yaml')) is None

    # 单框场景：inner_half 缺省为 0
    single = _write_yaml(tmp_path, {
        'map_id': 'single_frame',
        'support_prior': {'outer_half': {'x': 0.80, 'y': 0.40}},
    }, name='single.yaml')
    data = load_support_prior_yaml(str(single))
    assert data['inner_half_x'] == pytest.approx(0.0)
    assert data['inner_half_y'] == pytest.approx(0.0)

    # inner >= outer 必须报错
    bad = _write_yaml(tmp_path, {
        'map_id': 'bad',
        'support_prior': {'outer_half': [0.36, 0.36], 'inner_half': [0.40, 0.16]},
    }, name='bad.yaml')
    with pytest.raises(TaskMapError):
        load_support_prior_yaml(str(bad))


def test_noise_sigma_negative_rejected():
    base = validate_taskmap_data(_base_data())
    with pytest.raises(TaskMapError) as excinfo:
        apply_gaussian_noise(base, -0.1, 0)
    assert 'noise_sigma' in str(excinfo.value)
