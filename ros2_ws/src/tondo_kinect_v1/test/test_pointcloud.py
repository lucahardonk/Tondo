"""Tests for the pure RGB-D to PointCloud2 array conversion."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from tondo_kinect_v1.pointcloud import rgbd_to_arrays


def test_rgbd_to_arrays_projects_depth_and_preserves_rgb():
    # Two pixels on a 1 m plane; intrinsics are deliberately simple.
    rgb = bytes((255, 0, 0, 0, 255, 0))
    depth = np.array([[1000, 2000]], dtype='<u2').tobytes()
    xyz, colors = rgbd_to_arrays(
        rgb, depth, width=2, height=1,
        intrinsics=(100.0, 100.0, 0.0, 0.0),
    )
    assert xyz.shape == (2, 3)
    assert colors.shape == (2,)
    np.testing.assert_allclose(xyz[0], [0.0, 0.0, 1.0])
    np.testing.assert_allclose(xyz[1], [0.02, 0.0, 2.0])
    assert colors.tolist() == [0xFF0000, 0x00FF00]


def test_invalid_depth_pixels_are_removed():
    rgb = bytes((1, 2, 3, 4, 5, 6))
    depth = np.array([[0, 1000]], dtype='<u2').tobytes()
    xyz, colors = rgbd_to_arrays(
        rgb, depth, width=2, height=1,
        intrinsics=(100.0, 100.0, 0.0, 0.0),
    )
    assert xyz.shape == (1, 3)
    assert colors.tolist() == [0x040506]
