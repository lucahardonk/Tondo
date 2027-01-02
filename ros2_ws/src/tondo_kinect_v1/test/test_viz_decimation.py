"""Unit tests for the split-viz decimation and subscriber-gating logic."""
import sys
import unittest

import numpy as np

sys.path.insert(0, 'src/tondo_kinect_v1')
from tondo_kinect_v1.pointcloud import decimate_cloud, packed_rgb_float, rgbd_to_arrays, rgbd_to_viz_arrays


class TestDecimation(unittest.TestCase):
    def _make_frames(self, width=64, height=48):
        """Synthetic RGB-D pair with a solid depth surface."""
        rgb = np.zeros((height, width, 3), dtype=np.uint8)
        rgb[..., 0] = 200  # red
        depth_mm = np.full((height, width), 1000, dtype=np.uint16)
        return rgb.tobytes(), depth_mm.tobytes()

    def test_rgbd_to_arrays_shapes(self):
        rgb_raw, depth_raw = self._make_frames()
        xyz, colors = rgbd_to_arrays(rgb_raw, depth_raw, 64, 48)
        self.assertEqual(xyz.shape[1], 3)
        self.assertEqual(colors.shape[0], xyz.shape[0])
        self.assertGreater(xyz.shape[0], 0)

    def test_decimate_cloud_reduces_points(self):
        rgb_raw, depth_raw = self._make_frames()
        xyz, colors = rgbd_to_arrays(rgb_raw, depth_raw, 64, 48)
        full_n = xyz.shape[0]
        xyz_d, colors_d = decimate_cloud(xyz, colors, width=64, height=48, stride=8)
        self.assertLess(xyz_d.shape[0], full_n)
        self.assertEqual(xyz_d.shape[0], colors_d.shape[0])

    def test_decimate_cloud_stride_1_keeps_all(self):
        rgb_raw, depth_raw = self._make_frames()
        xyz, colors = rgbd_to_arrays(rgb_raw, depth_raw, 64, 48)
        full_n = xyz.shape[0]
        xyz_d, colors_d = decimate_cloud(xyz, colors, width=64, height=48, stride=1)
        self.assertEqual(xyz_d.shape[0], full_n)

    def test_packed_rgb_float(self):
        colors = np.array([0xFF0000, 0x00FF00, 0x0000FF], dtype=np.uint32)
        packed = packed_rgb_float(colors)
        self.assertEqual(packed.dtype, np.float32)
        self.assertEqual(packed.shape, (3,))

    def test_decimation_ratio(self):
        """stride 8 should keep roughly 1/64 of valid points."""
        rgb_raw, depth_raw = self._make_frames()
        xyz, colors = rgbd_to_arrays(rgb_raw, depth_raw, 64, 48)
        full_n = xyz.shape[0]
        xyz_d, _ = decimate_cloud(xyz, colors, width=64, height=48, stride=8)
        ratio = xyz_d.shape[0] / full_n
        self.assertLess(ratio, 0.05, f'decimation ratio {ratio} too high')
        self.assertGreater(ratio, 0.003, f'decimation ratio {ratio} too low')

    def test_viz_grid_and_k_nearest(self):
        """Grid stride 2 keeps 1/4 of pixels; K nearest are kept."""
        rgb_raw, _ = self._make_frames()
        depth_mm = np.full((48, 64), 3000, dtype=np.uint16)
        depth_mm[:, :32] = 1000
        xyz, colors = rgbd_to_viz_arrays(rgb_raw, depth_mm.tobytes(), 64, 48,
                                         stride=2, max_points=0)
        self.assertEqual(xyz.shape[0], 24 * 32)
        xyz, colors = rgbd_to_viz_arrays(rgb_raw, depth_mm.tobytes(), 64, 48,
                                         stride=2, max_points=100)
        self.assertEqual(xyz.shape[0], 100)
        self.assertEqual(colors.shape[0], 100)
        self.assertTrue(np.allclose(xyz[:, 2], 1.0))


if __name__ == '__main__':
    unittest.main()
