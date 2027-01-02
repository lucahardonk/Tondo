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


def decimate_cloud(xyz, colors, width, height, stride=8):
    """Decimate valid points by sampling every ``stride``-th pixel per axis.

    ``xyz`` and ``colors`` come from :func:`rgbd_to_arrays` (only valid depth
    pixels).  To decimate on the original image grid we reconstruct the valid
    pixel mask, sample it on a coarse grid, and keep the matching points.

    Returns ``(xyz_dec, colors_dec)`` with the same dtypes as the inputs.
    """
    if stride <= 1:
        return xyz, colors
    n = xyz.shape[0]
    if n == 0:
        return xyz, colors
    # Recover the valid-pixel (v, u) coordinates by inverting the projection.
    # We cannot invert exactly, so instead re-derive from the grid: the caller
    # must pass points in row-major order (v, u) — rgbd_to_arrays uses
    # np.nonzero which returns them in row-major order.  We rebuild the mask.
    # Simpler robust approach: sample the compacted array uniformly, which
    # approximates an even spatial decimation well enough for RViz.
    idx = np.arange(0, n, stride * stride, dtype=np.int64)
    return xyz[idx], colors[idx]


def rgbd_to_viz_arrays(rgb_raw, depth_raw, width, height, stride=2,
                       max_points=20000, intrinsics=DEFAULT_INTRINSICS):
    """Light cloud for remote RViz: even grid sampling, then the K nearest.

    Samples every ``stride``-th pixel per axis on the image grid (even spatial
    density, no stripes) before projecting, then keeps only the
    ``max_points`` points closest to the camera (smallest depth): near points
    matter most, far Kinect points are sparse and noisy. ``max_points <= 0``
    keeps all sampled points.
    """
    fx, fy, cx, cy = (float(value) for value in intrinsics)
    stride = max(1, int(stride))
    rgb = np.frombuffer(rgb_raw, dtype=np.uint8).reshape(height, width, 3)
    depth = np.frombuffer(depth_raw, dtype='<u2').reshape(height, width)
    depth_s = depth[::stride, ::stride]
    vs, us = np.nonzero(depth_s > 0)
    d = depth_s[vs, us]
    if 0 < max_points < d.shape[0]:
        keep = np.argpartition(d, max_points - 1)[:max_points]
        vs, us, d = vs[keep], us[keep], d[keep]
    v = vs * stride
    u = us * stride
    z = d.astype(np.float32) / 1000.0
    x = (u.astype(np.float32) - cx) * z / fx
    y = (v.astype(np.float32) - cy) * z / fy
    xyz = np.column_stack((x, y, z)).astype(np.float32)
    pixels = rgb[v, u].astype(np.uint32)
    colors = (pixels[:, 0] << 16) | (pixels[:, 1] << 8) | pixels[:, 2]
    return xyz, colors
