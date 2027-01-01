"""Pure NumPy conversion helpers for Kinect RGB-D point clouds."""

import numpy as np


DEFAULT_INTRINSICS = (525.0, 525.0, 319.5, 239.5)


def rgbd_to_arrays(rgb_raw, depth_raw, width, height, intrinsics=DEFAULT_INTRINSICS):
    """Return ``(xyz, packed_rgb)`` for valid depth pixels.

    ``intrinsics`` is ``(fx, fy, cx, cy)`` in pixels.  Depth is in millimetres
    and RGB is tightly packed RGB8.  The returned colors use the 0xRRGGBB
    representation used by PointCloud2's packed RGB float field.
    """
    fx, fy, cx, cy = (float(value) for value in intrinsics)
    if fx <= 0 or fy <= 0:
        raise ValueError('focal lengths must be positive')
    expected = width * height
    if len(rgb_raw) != expected * 3 or len(depth_raw) != expected * 2:
        raise ValueError('RGB-D buffer size does not match width/height')

    rgb = np.frombuffer(rgb_raw, dtype=np.uint8).reshape(height, width, 3)
    depth = np.frombuffer(depth_raw, dtype='<u2').reshape(height, width)
    valid = depth > 0
    v, u = np.nonzero(valid)
    z = depth[v, u].astype(np.float32) / 1000.0
    x = (u.astype(np.float32) - cx) * z / fx
    y = (v.astype(np.float32) - cy) * z / fy
    xyz = np.column_stack((x, y, z)).astype(np.float32)
    pixels = rgb[v, u].astype(np.uint32)
    colors = (pixels[:, 0] << 16) | (pixels[:, 1] << 8) | pixels[:, 2]
    return xyz, colors


def packed_rgb_float(colors):
    """Pack 0xRRGGBB integers into the float32 representation of PointField.rgb."""
    colors = np.asarray(colors, dtype=np.uint32)
    return colors.view(np.float32)
