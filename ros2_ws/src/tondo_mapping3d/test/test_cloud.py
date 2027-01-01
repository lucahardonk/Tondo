"""Test pytest per il modulo tondo_mapping3d.cloud (puro Python + NumPy).

I test girano senza ROS installato: usano solo pytest, numpy e il modulo cloud.
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tondo_mapping3d.cloud import (  # noqa: E402
    CloudData,
    decode_pointcloud2,
    encode_pointcloud2,
    make_pointcloud2_fields,
    subsample_cloud,
    transform_cloud,
    voxel_downsample,
)


# ---------------------------------------------------------------------------
# Helper per la costruzione di payload PointCloud2 binari
# ---------------------------------------------------------------------------

FIELDS_XYZ_RGB = [
    {'name': 'x', 'offset': 0, 'datatype': 7, 'count': 1},
    {'name': 'y', 'offset': 4, 'datatype': 7, 'count': 1},
    {'name': 'z', 'offset': 8, 'datatype': 7, 'count': 1},
    {'name': 'rgb', 'offset': 12, 'datatype': 6, 'count': 1},
]

FIELDS_XYZ = [
    {'name': 'x', 'offset': 0, 'datatype': 7, 'count': 1},
    {'name': 'y', 'offset': 4, 'datatype': 7, 'count': 1},
    {'name': 'z', 'offset': 8, 'datatype': 7, 'count': 1},
]


def _build_payload(xyz, rgb=None, point_step=16, bigendian=False):
    """Costruisce i byte di un payload PointCloud2 con campi x,y,z[,rgb]."""
    n = xyz.shape[0]
    endian = '>' if bigendian else '<'
    buf = np.zeros((n, point_step), dtype=np.uint8)
    xyz_b = np.ascontiguousarray(xyz, dtype=np.float32).astype(endian + 'f4')
    buf[:, :12] = xyz_b.view(np.uint8).reshape(n, 12)
    if rgb is not None:
        packed = (
            (rgb[:, 0].astype(np.uint32) << 16)
            | (rgb[:, 1].astype(np.uint32) << 8)
            | rgb[:, 2].astype(np.uint8).astype(np.uint32)
        )
        rgb_b = packed.astype(endian + 'u4')
        buf[:, 12:16] = rgb_b.view(np.uint8).reshape(n, 4)
    return buf.tobytes()


def _decode(data, fields, point_step, row_step, height, width,
            bigendian=False, stride=1):
    return decode_pointcloud2(
        data, fields, point_step, row_step, height, width,
        is_bigendian=bigendian, stride=stride,
    )


def _make_cloud(n, seed=0):
    """Nuvola deterministica con xyz e rgb noti."""
    rng = np.random.default_rng(seed)
    xyz = rng.random((n, 3), dtype=np.float32)
    rgb = rng.integers(0, 256, size=(n, 3), dtype=np.uint8)
    return CloudData(xyz=xyz, rgb=rgb)


# ---------------------------------------------------------------------------
# CloudData
# ---------------------------------------------------------------------------

def test_clouddata_valid():
    xyz = np.zeros((5, 3), dtype=np.float32)
    rgb = np.zeros((5, 3), dtype=np.uint8)
    cloud = CloudData(xyz=xyz, rgb=rgb)
    assert cloud.xyz.dtype == np.float32
    assert cloud.rgb.dtype == np.uint8
    assert cloud.xyz.shape == (5, 3)
    assert cloud.rgb.shape == (5, 3)


def test_clouddata_len():
    xyz = np.zeros((7, 3), dtype=np.float32)
    rgb = np.zeros((7, 3), dtype=np.uint8)
    cloud = CloudData(xyz=xyz, rgb=rgb)
    assert len(cloud) == 7


def test_clouddata_xyz_wrong_shape():
    with pytest.raises(ValueError):
        CloudData(xyz=np.zeros((3, 2), dtype=np.float32),
                  rgb=np.zeros((3, 3), dtype=np.uint8))


def test_clouddata_xyz_1d():
    with pytest.raises(ValueError):
        CloudData(xyz=np.zeros(3, dtype=np.float32),
                  rgb=np.zeros((3, 3), dtype=np.uint8))


def test_clouddata_rgb_wrong_shape():
    with pytest.raises(ValueError):
        CloudData(xyz=np.zeros((3, 3), dtype=np.float32),
                  rgb=np.zeros((3, 2), dtype=np.uint8))


def test_clouddata_length_mismatch():
    with pytest.raises(ValueError):
        CloudData(xyz=np.zeros((3, 3), dtype=np.float32),
                  rgb=np.zeros((2, 3), dtype=np.uint8))


# ---------------------------------------------------------------------------
# decode_pointcloud2
# ---------------------------------------------------------------------------

def test_decode_basic_rgb_packed():
    xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    rgb = np.array([[255, 128, 0], [10, 20, 30]], dtype=np.uint8)
    data = _build_payload(xyz, rgb, point_step=16)
    cloud = _decode(data, FIELDS_XYZ_RGB, 16, 32, 1, 2)
    assert cloud.xyz.shape == (2, 3)
    assert cloud.rgb.shape == (2, 3)
    np.testing.assert_array_equal(cloud.rgb, rgb)
    np.testing.assert_allclose(cloud.xyz, xyz, rtol=0, atol=1e-6)


def test_decode_without_rgb_field():
    xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    data = _build_payload(xyz, rgb=None, point_step=12)
    cloud = _decode(data, FIELDS_XYZ, 12, 24, 1, 2)
    assert cloud.xyz.shape == (2, 3)
    np.testing.assert_array_equal(cloud.rgb, np.zeros((2, 3), dtype=np.uint8))


def test_decode_drops_nan_inf_points():
    xyz = np.array([
        [1.0, 2.0, 3.0],
        [np.nan, 0.0, 0.0],
        [0.0, np.inf, 0.0],
        [4.0, 5.0, 6.0],
    ], dtype=np.float32)
    rgb = np.array([[1, 2, 3], [4, 5, 6], [7, 8, 9], [10, 11, 12]],
                    dtype=np.uint8)
    data = _build_payload(xyz, rgb, point_step=16)
    cloud = _decode(data, FIELDS_XYZ_RGB, 16, 64, 1, 4)
    assert len(cloud) == 2
    np.testing.assert_allclose(cloud.xyz, [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]],
                               rtol=0, atol=1e-6)
    np.testing.assert_array_equal(cloud.rgb, [[1, 2, 3], [10, 11, 12]])


def test_decode_stride_greater_than_one():
    xyz = np.arange(12, dtype=np.float32).reshape(4, 3)
    rgb = np.arange(12, dtype=np.uint8).reshape(4, 3)
    data = _build_payload(xyz, rgb, point_step=16)
    cloud = _decode(data, FIELDS_XYZ_RGB, 16, 64, 1, 4, stride=2)
    assert len(cloud) == 2
    np.testing.assert_allclose(cloud.xyz, xyz[::2], rtol=0, atol=1e-6)
    np.testing.assert_array_equal(cloud.rgb, rgb[::2])


def test_decode_stride_less_than_one_raises():
    data = _build_payload(np.zeros((1, 3), dtype=np.float32),
                          np.zeros((1, 3), dtype=np.uint8), point_step=16)
    with pytest.raises(ValueError):
        _decode(data, FIELDS_XYZ_RGB, 16, 16, 1, 1, stride=0)


def test_decode_height_width_less_than_one_raises():
    data = _build_payload(np.zeros((1, 3), dtype=np.float32),
                          np.zeros((1, 3), dtype=np.uint8), point_step=16)
    with pytest.raises(ValueError):
        _decode(data, FIELDS_XYZ_RGB, 16, 16, 0, 1)
    with pytest.raises(ValueError):
        _decode(data, FIELDS_XYZ_RGB, 16, 16, 1, 0)


def test_decode_data_too_short_raises():
    data = _build_payload(np.zeros((4, 3), dtype=np.float32),
                          np.zeros((4, 3), dtype=np.uint8), point_step=16)
    with pytest.raises(ValueError):
        _decode(data[:10], FIELDS_XYZ_RGB, 16, 64, 1, 4)


def test_decode_missing_field_raises():
    data = _build_payload(np.zeros((1, 3), dtype=np.float32),
                          np.zeros((1, 3), dtype=np.uint8), point_step=16)
    missing_z = [f for f in FIELDS_XYZ_RGB if f['name'] != 'z']
    with pytest.raises(ValueError):
        _decode(data, missing_z, 16, 16, 1, 1)


def test_decode_unsupported_datatype_raises():
    data = _build_payload(np.zeros((1, 3), dtype=np.float32),
                          np.zeros((1, 3), dtype=np.uint8), point_step=16)
    bad_fields = [
        {'name': 'x', 'offset': 0, 'datatype': 99, 'count': 1},
        {'name': 'y', 'offset': 4, 'datatype': 7, 'count': 1},
        {'name': 'z', 'offset': 8, 'datatype': 7, 'count': 1},
    ]
    with pytest.raises(ValueError):
        _decode(data, bad_fields, 16, 16, 1, 1)


def test_decode_row_step_incoerent_raises():
    data = _build_payload(np.zeros((2, 3), dtype=np.float32),
                          np.zeros((2, 3), dtype=np.uint8), point_step=16)
    # width=2, point_step=16 -> row_step deve essere >= 32
    with pytest.raises(ValueError):
        _decode(data, FIELDS_XYZ_RGB, 16, 16, 1, 2)


def test_decode_big_endian():
    xyz = np.array([[1.5, -2.5, 3.25], [0.5, 0.25, -0.125]], dtype=np.float32)
    rgb = np.array([[1, 2, 3], [4, 5, 6]], dtype=np.uint8)
    data = _build_payload(xyz, rgb, point_step=16, bigendian=True)
    cloud = _decode(data, FIELDS_XYZ_RGB, 16, 32, 1, 2, bigendian=True)
    assert len(cloud) == 2
    np.testing.assert_allclose(cloud.xyz, xyz, rtol=0, atol=1e-6)
    assert cloud.rgb.shape == (2, 3)
    assert cloud.rgb.dtype == np.uint8


# ---------------------------------------------------------------------------
# transform_cloud
# ---------------------------------------------------------------------------

def test_transform_translation():
    cloud = _make_cloud(4)
    matrix = np.eye(4)
    matrix[0, 3] = 10.0
    matrix[1, 3] = 20.0
    matrix[2, 3] = 30.0
    out = transform_cloud(cloud, matrix)
    expected = cloud.xyz.astype(np.float64) + np.array([10.0, 20.0, 30.0])
    np.testing.assert_allclose(out.xyz, expected, rtol=0, atol=1e-4)
    np.testing.assert_array_equal(out.rgb, cloud.rgb)


def test_transform_rotation_90_z():
    xyz = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float32)
    rgb = np.array([[1, 2, 3], [4, 5, 6]], dtype=np.uint8)
    cloud = CloudData(xyz=xyz, rgb=rgb)
    matrix = np.array([
        [0.0, -1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=np.float64)
    out = transform_cloud(cloud, matrix)
    expected = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]], dtype=np.float32)
    np.testing.assert_allclose(out.xyz, expected, rtol=0, atol=1e-5)
    np.testing.assert_array_equal(out.rgb, rgb)


def test_transform_colors_preserved():
    cloud = _make_cloud(6)
    matrix = np.eye(4)
    matrix[0, 3] = 5.0
    out = transform_cloud(cloud, matrix)
    np.testing.assert_array_equal(out.rgb, cloud.rgb)


def test_transform_matrix_not_4x4_raises():
    cloud = _make_cloud(3)
    with pytest.raises(ValueError):
        transform_cloud(cloud, np.eye(3))
    with pytest.raises(ValueError):
        transform_cloud(cloud, np.zeros((2, 2)))


# ---------------------------------------------------------------------------
# subsample_cloud
# ---------------------------------------------------------------------------

def test_subsample_stride_one():
    cloud = _make_cloud(10)
    out = subsample_cloud(cloud, 1)
    assert len(out) == 10
    np.testing.assert_array_equal(out.xyz, cloud.xyz)
    np.testing.assert_array_equal(out.rgb, cloud.rgb)


def test_subsample_stride_two():
    cloud = _make_cloud(10)
    out = subsample_cloud(cloud, 2)
    assert len(out) == 5
    np.testing.assert_array_equal(out.xyz, cloud.xyz[::2])
    np.testing.assert_array_equal(out.rgb, cloud.rgb[::2])


def test_subsample_stride_less_than_one_raises():
    cloud = _make_cloud(5)
    with pytest.raises(ValueError):
        subsample_cloud(cloud, 0)


# ---------------------------------------------------------------------------
# voxel_downsample
# ---------------------------------------------------------------------------

def test_voxel_same_voxel_averaged():
    xyz = np.array([[0.01, 0.01, 0.01], [0.02, 0.02, 0.02]], dtype=np.float32)
    rgb = np.array([[10, 20, 30], [30, 40, 50]], dtype=np.uint8)
    cloud = CloudData(xyz=xyz, rgb=rgb)
    out = voxel_downsample(cloud, voxel_size=0.05)
    assert len(out) == 1
    np.testing.assert_allclose(out.xyz, [[0.015, 0.015, 0.015]],
                               rtol=0, atol=1e-5)
    np.testing.assert_array_equal(out.rgb, [[20, 30, 40]])


def test_voxel_different_voxels_not_averaged():
    xyz = np.array([[0.01, 0.0, 0.0], [0.1, 0.0, 0.0]], dtype=np.float32)
    rgb = np.array([[10, 10, 10], [200, 200, 200]], dtype=np.uint8)
    cloud = CloudData(xyz=xyz, rgb=rgb)
    out = voxel_downsample(cloud, voxel_size=0.05)
    assert len(out) == 2
    np.testing.assert_array_equal(out.rgb, [[10, 10, 10], [200, 200, 200]])


def test_voxel_size_zero_raises():
    cloud = _make_cloud(5)
    with pytest.raises(ValueError):
        voxel_downsample(cloud, voxel_size=0.0)
    with pytest.raises(ValueError):
        voxel_downsample(cloud, voxel_size=-0.05)


def test_voxel_max_points_less_than_one_raises():
    cloud = _make_cloud(5)
    with pytest.raises(ValueError):
        voxel_downsample(cloud, voxel_size=0.05, max_points=0)


def test_voxel_empty_cloud_returns_empty():
    cloud = CloudData(xyz=np.empty((0, 3), dtype=np.float32),
                      rgb=np.empty((0, 3), dtype=np.uint8))
    out = voxel_downsample(cloud, voxel_size=0.05)
    assert len(out) == 0
    assert out.xyz.shape == (0, 3)
    assert out.rgb.shape == (0, 3)


def test_voxel_small_max_points_applies_stride():
    xyz = (np.arange(10, dtype=np.float32) * 0.1).reshape(10, 1)
    xyz = np.hstack([xyz, np.zeros((10, 2), dtype=np.float32)])
    rgb = np.tile(np.arange(1, 11, dtype=np.uint8).reshape(10, 1), (1, 3))
    cloud = CloudData(xyz=xyz, rgb=rgb)
    out = voxel_downsample(cloud, voxel_size=0.05, max_points=5)
    assert len(out) == 5


# ---------------------------------------------------------------------------
# make_pointcloud2_fields
# ---------------------------------------------------------------------------

def test_make_pointcloud2_fields():
    fields = make_pointcloud2_fields()
    assert len(fields) == 4
    names = [f['name'] for f in fields]
    assert names == ['x', 'y', 'z', 'rgb']
    offsets = [f['offset'] for f in fields]
    assert offsets == [0, 4, 8, 12]
    datatypes = [f['datatype'] for f in fields]
    assert datatypes == [7, 7, 7, 6]
    assert all(f['count'] == 1 for f in fields)


# ---------------------------------------------------------------------------
# encode_pointcloud2
# ---------------------------------------------------------------------------

def test_encode_roundtrip_xyz_and_rgb():
    cloud = _make_cloud(8)
    msg = encode_pointcloud2(cloud)
    decoded = _decode(
        msg['data'], msg['fields'], msg['point_step'], msg['row_step'],
        msg['height'], msg['width'], msg['is_bigendian'],
    )
    assert len(decoded) == len(cloud)
    np.testing.assert_allclose(decoded.xyz, cloud.xyz, rtol=0, atol=1e-6)
    np.testing.assert_array_equal(decoded.rgb, cloud.rgb)


def test_encode_fields_correct():
    cloud = _make_cloud(3)
    msg = encode_pointcloud2(cloud)
    fields = msg['fields']
    assert [f['name'] for f in fields] == ['x', 'y', 'z', 'rgb']
    assert [f['offset'] for f in fields] == [0, 4, 8, 12]
    assert [f['datatype'] for f in fields] == [7, 7, 7, 6]


def test_encode_point_step_height_width():
    n = 6
    cloud = _make_cloud(n)
    msg = encode_pointcloud2(cloud)
    assert msg['point_step'] == 16
    assert msg['height'] == 1
    assert msg['width'] == n
    assert msg['row_step'] == 16 * n
    assert len(msg['data']) == 16 * n
