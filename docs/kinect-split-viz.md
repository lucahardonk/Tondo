# Kinect split-viz: light topics for remote RViz

## Problem

A single synchronous capture callback (~325 ms/frame) spent 2/3 of its time
blocked in DDS UDP sends. A remote RViz over Wi-Fi subscribed to the full
point cloud (4.3 MB/frame) and RGB (0.9 MB/frame), starving the onboard
consumers. Measured with displays off: RGB 14.4 Hz, cloud 8.3 Hz, tag
detection 9.5 Hz.

## Solution

The capture now runs in its own thread, isolated from DDS publish stalls.
Onboard consumers keep **full resolution** (640x480 RGB @ 15 Hz, full cloud).
The remote viewer gets **light topics** only.

| Topic | What | Rate | Who |
|---|---|---|---|
| `/kinect/rgb/image_raw` | Full RGB 640x480 | 15 Hz | Onboard (april tag, sharpen) |
| `/kinect/depth/image_raw` | Full depth | 15 Hz | Onboard |
| `/kinect/depth/points` | Full coloured cloud | on subscriber | Onboard (map3d) |
| `/kinect/depth/points_viz` | Light cloud: 1 pixel every 2 per axis, then the K=20000 points nearest to the camera | 2 Hz | Remote RViz |
| `/kinect/rgb/image_raw/compressed` | JPEG (cv2.imencode) | 5 Hz | Remote RViz |

## Parameters (`config/kinect_v1.yaml`)

| Param | Default | Meaning |
|---|---|---|
| `viz_decimation` | 2 | Grid step in pixels per axis, applied on the image before projecting |
| `viz_max_points` | 20000 | Keep the K points nearest to the camera (~320 KB/msg, ~0.6 MB/s at 2 Hz); 0 keeps all |
| `viz_rate` | 2.0 | Hz, decimated cloud publish rate |
| `viz_rgb_rate` | 5.0 | Hz, compressed RGB rate |
| `enable_viz_cloud` | true | Enable `points_viz` |
| `enable_viz_rgb` | true | Enable compressed RGB |
| `enable_pointcloud` | true | Enable full `/kinect/depth/points` (only when subscribed) |

## How it works

1. **Capture thread** reads libfreenect RGB + depth frames at `fps` (15 Hz).
   It publishes full-res RGB/depth immediately and caches the latest pair.
2. **Timer** publishes the full point cloud only when `/kinect/depth/points`
   has subscribers (`get_subscription_count()`).
3. **Viz thread** publishes `points_viz` (grid-sampled, K nearest) at `viz_rate` and
   compressed RGB at `viz_rgb_rate`, each only when subscribed.
4. Depth image and accel topics are also skipped when unsubscribed.

Because RGB capture/publish is in a separate thread from cloud generation,
a slow Wi-Fi subscriber on the cloud can no longer block RGB, sharpen, or
AprilTag.

## RViz configs

Updated to use the light topics:

- `docker/rviz/mapping3d.rviz`: PointCloud2 -> `/kinect/depth/points_viz`,
  Image -> `/kinect/rgb/image_raw/compressed`
- `docker/rviz/tondo_mapping.rviz`: same changes

## map3d

`map3d` already decimates internally (`point_stride: 8`). It stays subscribed
to the **full** cloud — it needs the density for mapping. No change made.

## How to test

### With RViz open (light topics only)

```
# Terminal 1: launch the node
ros2 launch tondo_kinect_v1 kinect_v1.launch.py

# Terminal 2: subscribe to light topics
ros2 topic hz /kinect/depth/points_viz        # expect ~2 Hz
ros2 topic hz /kinect/rgb/image_raw/compressed # expect ~5 Hz
ros2 topic hz /kinect/rgb/image_raw           # expect ~15 Hz (full res)
```

Open RViz with `docker/rviz/mapping3d.rviz`. The PointCloud2 display should
show the decimated cloud; the Image display the compressed RGB.

### Wi-Fi TX bytes

Compare before/after:

```
# Before: remote RViz on full topics
#   ~4.3 MB/frame cloud @ 8 Hz + 0.9 MB RGB @ 14 Hz = ~46 MB/s
# After: remote RViz on light topics
#   ~67 KB/frame cloud @ 2 Hz + ~60 KB JPEG @ 5 Hz = ~0.4 MB/s
```

Use `ip -s link` on the remote or `ros2 topic bw` to measure.

### Displays off

Expected onboard rates (unchanged from the measured baseline):

```
ros2 topic hz /kinect/rgb/image_raw            # ~14.4 Hz
ros2 topic hz /kinect/depth/points             # ~8.3 Hz (only if subscribed)
```

## Tested on the robot (2027-01-02) — light topics keep onboard rates, full cloud does not

| RViz on the NUC shows | RGB / sharp / AprilTag |
|---|---|
| nothing (RViz closed) | 14.9 Hz (old code: RGB 14.4, tag 9.5) |
| full `/kinect/depth/points` | **3.5 Hz**: never display the full cloud over Wi-Fi |
| `points_viz` + raw `image_raw` | 13.9 Hz |
| `points_viz` + `image_raw/compressed` | 14.9 Hz |

**RViz on Jazzy, how to see the JPEG.** There is no Transport Hint field: type the
topic `/kinect/rgb/image_raw/compressed` by hand (it is not in the dropdown), RViz
picks the transport from the suffix. Set Reliability Policy to `Best Effort`
(the publisher is best effort). The RViz image needs `ros-jazzy-image-transport-plugins`.
The JPEG is encoded from RGB converted to BGR, format `rgb8; jpeg compressed bgr8`.
