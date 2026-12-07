"""cloud_ops 单元测试：高度带与水平 ROI 裁剪、3x3 栅格去噪、PointCloud2 编解码。"""
import struct
from types import SimpleNamespace

import numpy as np
import pytest

from ranger_mini_v3_targetperception.cloud_ops import (
    crop_height_and_roi,
    denoise_xy,
    pack_xyz_to_pointcloud2_fields,
    unpack_pointcloud2_xyz,
)


def test_crop_height_and_roi_filters_z_radius_and_nonfinite():
    pts = np.array([
        [1.0, 2.0, 0.30],      # 中心，合法
        [1.3, 2.4, 0.10],      # r=0.50 (边界), z=0.10 (下界)，保留
        [1.0, 2.5, 0.60],      # r=0.50 (边界), z=0.60 (上界)，保留
        [1.0, 2.0, 0.09],      # 低于 z_min，剔除
        [1.0, 2.0, 0.61],      # 高于 z_max，剔除
        [1.51, 2.0, 0.30],     # 超出半径 0.50，剔除
        [np.nan, 2.0, 0.30],   # 非有限值，剔除
        [1.0, np.inf, 0.30],   # 非有限值，剔除
    ])
    out = crop_height_and_roi(
        pts, z_min=0.10, z_max=0.60, center_xy=(1.0, 2.0), roi_radius=0.50
    )
    assert out.shape == (3, 3)
    np.testing.assert_allclose(out[:, 2], [0.30, 0.10, 0.60])


def test_crop_height_and_roi_empty_and_all_nan():
    empty = crop_height_and_roi(
        np.empty((0, 3)), z_min=0.0, z_max=1.0, center_xy=(0.0, 0.0), roi_radius=1.0
    )
    assert empty.shape == (0, 3)

    all_nan = crop_height_and_roi(
        np.array([[np.nan, 0.0, 0.5]]), z_min=0.0, z_max=1.0, center_xy=(0.0, 0.0), roi_radius=1.0
    )
    assert all_nan.shape == (0, 3)


def test_denoise_xy_removes_isolated_outliers_and_keeps_clusters():
    cluster = np.array([
        [0.101, 0.201],
        [0.105, 0.205],
        [0.118, 0.215],  # 相邻 2cm 格，计入 3x3 邻域
        [0.122, 0.218],
    ])
    outliers = np.array([
        [0.80, 0.80],
        [-0.60, 0.90],
    ])
    pts = np.vstack([cluster, outliers])
    cleaned = denoise_xy(pts, cell_size=0.02, min_neighbors=3)
    assert cleaned.shape == (4, 2)
    np.testing.assert_allclose(cleaned, cluster)


def test_denoise_xy_edge_cases_preserve_nonempty():
    assert denoise_xy(np.empty((0, 2))).shape == (0, 2)

    tiny = np.array([[0.0, 0.0], [1.0, 1.0]])
    np.testing.assert_allclose(denoise_xy(tiny, min_neighbors=4), tiny)

    # 全部孤立时触发保护，原样返回而非返回空数组
    all_isolated = np.array([[0.0, 0.0], [0.5, 0.5], [1.0, 1.0], [1.5, 1.5]])
    protected = denoise_xy(all_isolated, cell_size=0.02, min_neighbors=3)
    assert protected.shape == (4, 2)


def test_pack_and_unpack_pointcloud2_roundtrip_and_stride():
    pts = np.array([
        [0.1, -0.2, 0.3],
        [0.4, 0.5, 0.6],
        [np.nan, 0.0, 0.0],
        [0.7, -0.8, 0.9],
    ], dtype=np.float32)
    blob, n_pts, step = pack_xyz_to_pointcloud2_fields(pts)
    assert n_pts == 4
    assert step == 12

    fields = [
        SimpleNamespace(name="x", offset=0, datatype=7),
        SimpleNamespace(name="y", offset=4, datatype=7),
        SimpleNamespace(name="z", offset=8, datatype=7),
    ]
    msg = SimpleNamespace(
        width=4, height=1, point_step=12, is_bigendian=False, fields=fields, data=blob
    )
    unpacked = unpack_pointcloud2_xyz(msg, stride_step=1)
    assert unpacked.shape == (3, 3)
    np.testing.assert_allclose(unpacked, pts[[0, 1, 3]], rtol=1e-6)

    strided = unpack_pointcloud2_xyz(msg, stride_step=2)
    # 采样索引 0 和 2，其中索引 2 含 NaN 被剔除 -> 仅剩索引 0
    assert strided.shape == (1, 3)
    np.testing.assert_allclose(strided[0], pts[0], rtol=1e-6)


def test_unpack_pointcloud2_bigendian_and_errors():
    # 大端序且字段顺序 z, y, x + 填充字节 (point_step=16)
    blob = struct.pack(">ffff", 3.0, 2.0, 1.0, 99.0)
    fields = [
        SimpleNamespace(name="z", offset=0, datatype=7),
        SimpleNamespace(name="y", offset=4, datatype=7),
        SimpleNamespace(name="x", offset=8, datatype=7),
    ]
    msg = SimpleNamespace(
        width=1, height=1, point_step=16, is_bigendian=True, fields=fields, data=blob
    )
    pts = unpack_pointcloud2_xyz(msg)
    np.testing.assert_allclose(pts, [[1.0, 2.0, 3.0]])

    bad_step = SimpleNamespace(width=1, height=1, point_step=8, fields=fields, data=blob)
    with pytest.raises(ValueError, match="point_step"):
        unpack_pointcloud2_xyz(bad_step)

    missing_z = SimpleNamespace(
        width=1, height=1, point_step=12, fields=fields[1:], data=blob
    )
    with pytest.raises(ValueError, match="缺少"):
        unpack_pointcloud2_xyz(missing_z)
