#!/usr/bin/env python3
"""ROS 2 node for the Microsoft Kinect v1 (Xbox NUI) camera and motor.

Publishes RGB + depth video with camera info, the tilt angle and the
accelerometer vector; accepts tilt and LED commands. Every libfreenect call is
guarded, so an unplugged camera or a missing libfreenect_sync only produces
throttled warnings -- the node keeps running and recovers on its own.

Split pipeline (2027-01): RGB capture/publish runs in its own thread so a slow
DDS send on the full point cloud (remote RViz over Wi-Fi) never blocks RGB,
sharpen, or AprilTag. The full cloud is computed/published only when it has
subscribers; RViz gets light topics instead:
  /kinect/depth/points_viz          1/2 grid, K nearest points @ 2 Hz
  /kinect/rgb/image_raw/compressed  JPEG via cv2.imencode @ 5 Hz
"""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState, PointCloud2, PointField
from std_msgs.msg import Float32, String

from tondo_kinect_v1.freenect_driver import (
    DEFAULT_HEIGHT,
    DEFAULT_WIDTH,
    FreenectDriverError,
    FreenectSyncDriver,
    build_camera_info_dict,
    clamp_tilt_degrees,
    parse_led_mode,
)
from tondo_kinect_v1.pointcloud import (
    decimate_cloud,
    rgbd_to_viz_arrays,
    packed_rgb_float,
    rgbd_to_arrays,
)
from tondo_kinect_v1.tilt import (
    TILT_STATUS_MOVING,
    TiltFeedbackFilter,
    accelerometer_mks,
    joint_angle_radians,
)

RGB_ENCODING = 'rgb8'
DEPTH_ENCODING = '16UC1'
RGB_ITEMSIZE = 3
DEPTH_ITEMSIZE = 2


def _assign_camera_info(msg: CameraInfo, info: dict) -> None:
    msg.header.frame_id = info['frame_id']
    msg.width = info['width']
    msg.height = info['height']
    msg.distortion_model = info['distortion_model']
    msg.d = list(info['D'])
    msg.k = list(info['K'])
    msg.r = list(info['R'])
    msg.p = list(info['P'])
    msg.binning_x = info['binning_x']
    msg.binning_y = info['binning_y']
    roi = info['roi']
    msg.roi.x_offset = roi['x_offset']
    msg.roi.y_offset = roi['y_offset']
    msg.roi.height = roi['height']
    msg.roi.width = roi['width']
    msg.roi.do_rectify = roi['do_rectify']


class KinectV1Node(Node):
    """Streams Kinect v1 RGB-D and drives the tilt motor / LED ring."""

    def __init__(self) -> None:
        super().__init__('kinect_v1_node')

        self.declare_parameter('fps', 15.0)
        self.declare_parameter('device_index', 0)
        self.declare_parameter('rgb_frame_id', 'camera_link_optical')
        self.declare_parameter('depth_frame_id', 'camera_link_optical')
        self.declare_parameter('enable_rgb', True)
        self.declare_parameter('enable_depth', True)
        self.declare_parameter('enable_tilt_led', True)
        self.declare_parameter('state_publish_rate', 10.0)
        self.declare_parameter('enable_pointcloud', True)
        self.declare_parameter('pointcloud_frame_id', 'camera_link_optical')
        self.declare_parameter('tilt_source', 'fused')
        self.declare_parameter('tilt_filter_cutoff_hz', 2.0)
        self.declare_parameter('tilt_accel_g_tolerance', 0.25)
        self.declare_parameter('tilt_joint_name', 'base_camera_joint')
        self.declare_parameter('tilt_joint_sign', -1.0)
        self.declare_parameter('tilt_joint_limit', 0.55)
        # --- split-viz (light topics for remote RViz over Wi-Fi) ---
        self.declare_parameter('viz_decimation', 2)
        self.declare_parameter('viz_max_points', 20000)
        self.declare_parameter('viz_rate', 2.0)
        self.declare_parameter('viz_rgb_rate', 5.0)
        self.declare_parameter('enable_viz_cloud', True)
        self.declare_parameter('enable_viz_rgb', True)

        fps = float(self.get_parameter('fps').value)
        if not math.isfinite(fps) or fps <= 0.0:
            self.get_logger().warn('invalid fps %r, falling back to 15.0' % (fps,))
            fps = 15.0
        self._period = 1.0 / fps
        self._rgb_frame_id = str(self.get_parameter('rgb_frame_id').value)
        self._depth_frame_id = str(self.get_parameter('depth_frame_id').value)
        self._enable_rgb = bool(self.get_parameter('enable_rgb').value)
        self._enable_depth = bool(self.get_parameter('enable_depth').value)
        self._enable_tilt_led = bool(self.get_parameter('enable_tilt_led').value)
        self._enable_pointcloud = bool(self.get_parameter('enable_pointcloud').value)
        self._pointcloud_frame_id = str(self.get_parameter('pointcloud_frame_id').value)

        self._viz_decimation = max(1, int(self.get_parameter('viz_decimation').value))
        self._viz_max_points = int(self.get_parameter('viz_max_points').value)
        viz_rate = float(self.get_parameter('viz_rate').value)
        self._viz_period = 1.0 / viz_rate if viz_rate > 0.0 else 0.0
        viz_rgb_rate = float(self.get_parameter('viz_rgb_rate').value)
        self._viz_rgb_period = 1.0 / viz_rgb_rate if viz_rgb_rate > 0.0 else 0.0
        self._enable_viz_cloud = bool(self.get_parameter('enable_viz_cloud').value)
        self._enable_viz_rgb = bool(self.get_parameter('enable_viz_rgb').value)

        state_rate = float(self.get_parameter('state_publish_rate').value)
        self._state_period = 1.0 / state_rate if state_rate > 0.0 else 0.0

        try:
            self._tilt_filter = TiltFeedbackFilter(
                source=str(self.get_parameter('tilt_source').value),
                cutoff_hz=float(self.get_parameter('tilt_filter_cutoff_hz').value),
                accel_g_tolerance=float(
                    self.get_parameter('tilt_accel_g_tolerance').value),
            )
        except (TypeError, ValueError) as exc:
            self.get_logger().warn(
                'invalid tilt feedback parameters: %s; using defaults' % exc)
            self._tilt_filter = TiltFeedbackFilter()
        self._tilt_joint_name = str(self.get_parameter('tilt_joint_name').value)
        if not self._tilt_joint_name:
            self._tilt_joint_name = 'base_camera_joint'
        self._tilt_joint_sign = float(self.get_parameter('tilt_joint_sign').value)
        if self._tilt_joint_sign not in (-1.0, 1.0):
            self.get_logger().warn('tilt_joint_sign must be -1 or 1; using -1')
            self._tilt_joint_sign = -1.0
        self._tilt_joint_limit = float(self.get_parameter('tilt_joint_limit').value)
        if not math.isfinite(self._tilt_joint_limit) or self._tilt_joint_limit <= 0.0:
            self.get_logger().warn('tilt_joint_limit must be positive; using 0.55')
            self._tilt_joint_limit = 0.55

        self._driver: Optional[FreenectSyncDriver] = None
        self._streaming = False
        self._last_state_mono = 0.0
        self._lib_warned = False
        self._last_rgb_frame = None
        self._last_depth_frame = None
        self._last_viz_cloud_mono = 0.0
        self._last_viz_rgb_mono = 0.0
        # Latest captured frames shared between the capture and viz threads.
        self._frame_lock = threading.Lock()
        self._capture_stop = threading.Event()

        self._rgb_pub = self.create_publisher(
            Image, '/kinect/rgb/image_raw', qos_profile_sensor_data)
        self._rgb_info_pub = self.create_publisher(
            CameraInfo, '/kinect/rgb/camera_info', qos_profile_sensor_data)
        self._depth_pub = self.create_publisher(
            Image, '/kinect/depth/image_raw', qos_profile_sensor_data)
        self._depth_info_pub = self.create_publisher(
            CameraInfo, '/kinect/depth/camera_info', qos_profile_sensor_data)
        self._tilt_pub = self.create_publisher(
            Float32, '/kinect/tilt/state', qos_profile_sensor_data)
        self._accel_pub = self.create_publisher(
            Vector3Stamped, '/kinect/imu/accel', qos_profile_sensor_data)
        self._joint_state_pub = self.create_publisher(
            JointState, '/joint_states', 10)
        self._pointcloud_pub = self.create_publisher(
            PointCloud2, '/kinect/depth/points', qos_profile_sensor_data)
        self._viz_cloud_pub = self.create_publisher(
            PointCloud2, '/kinect/depth/points_viz', qos_profile_sensor_data)
        self._viz_rgb_pub = self.create_publisher(
            CompressedImage, '/kinect/rgb/image_raw/compressed', qos_profile_sensor_data)

        if self._enable_tilt_led:
            self.create_subscription(
                Float32, '/kinect/tilt/cmd', self._on_tilt_cmd, 10)
            self.create_subscription(
                String, '/kinect/led/cmd', self._on_led_cmd, 10)

        # Capture thread: reads libfreenect frames (blocking USB calls) at fps.
        self._capture_thread = threading.Thread(
            target=self._capture_loop, daemon=True)
        self._capture_thread.start()
        # Viz thread: publishes decimated cloud + compressed RGB at low rate.
        self._viz_thread = threading.Thread(
            target=self._viz_loop, daemon=True)
        self._viz_thread.start()

        # State/tilt timer (cheap, no image processing).
        self.create_timer(self._period, self._on_timer)
        # Stall watchdog: libfreenect_sync blocks forever once the USB device
        # is marked dead, so a separate thread exits the process and Docker
        # (restart: unless-stopped) brings the container back up.
        self._stall_timeout = float(
            self.declare_parameter('stall_timeout', 5.0).value)
        self._last_frame_time = time.monotonic() + 15.0  # startup grace
        threading.Thread(target=self._stall_watchdog, daemon=True).start()
        self.get_logger().info(
            'kinect_v1_node ready (rgb=%s depth=%s tilt_led=%s fps=%.1f viz_dec=%d)'
            % (self._enable_rgb, self._enable_depth, self._enable_tilt_led,
               fps, self._viz_decimation))

    # ------------------------------------------------------------------ driver
    def _ensure_driver(self) -> Optional[FreenectSyncDriver]:
        """Return the driver, (re)loading libfreenect_sync if needed."""
        if self._driver is not None:
            return self._driver
        try:
            self._driver = FreenectSyncDriver(
                device_index=int(self.get_parameter('device_index').value))
        except (FreenectDriverError, OSError) as exc:
            if not self._lib_warned:
                self.get_logger().warn(
                    'Kinect unavailable: %s -- retrying in the background' % (exc,),
                    throttle_duration_sec=30.0)
                self._lib_warned = True
            return None
        self._lib_warned = False
        self.get_logger().info('libfreenect_sync loaded for device index %d'
                               % self._driver.device_index)
        return self._driver

    def _stall_watchdog(self) -> None:
        while True:
            time.sleep(1.0)
            if self._stall_timeout <= 0.0:
                continue
            idle = time.monotonic() - self._last_frame_time
            if idle > self._stall_timeout:
                self.get_logger().error(
                    'no Kinect frames for %.1f s (USB lost?) -- exiting so '
                    'the container restarts' % idle)
                os._exit(1)

    def _note_lost(self, reason: str) -> None:
        if self._streaming:
            self.get_logger().warn('Kinect stream lost: %s' % (reason,))
        self._streaming = False

    # ------------------------------------------------------------- capture loop
    def _capture_loop(self) -> None:
        """Blocking libfreenect reads at fps, isolated from DDS publish stalls."""
        while not self._capture_stop.is_set():
            t0 = time.monotonic()
            driver = self._ensure_driver()
            if driver is None:
                time.sleep(self._period)
                continue
            ok = True
            if self._enable_rgb:
                ok &= self._capture_rgb(driver)
            if self._enable_depth:
                ok &= self._capture_depth(driver)
            if ok and not self._streaming:
                self.get_logger().info('Kinect streaming restored')
            self._streaming = ok
            if ok:
                self._last_frame_time = time.monotonic()
            elapsed = time.monotonic() - t0
            sleep = self._period - elapsed
            if sleep > 0:
                self._capture_stop.wait(sleep)

    def _capture_rgb(self, driver: FreenectSyncDriver) -> bool:
        try:
            frame = driver.get_rgb()
        except Exception as exc:
            self._note_lost('RGB capture failed: %s' % (exc,))
            return False
        if frame is None:
            self._note_lost('no RGB frame from libfreenect_sync')
            return False
        raw, _timestamp = frame
        stamp = self.get_clock().now().to_msg()
        with self._frame_lock:
            self._last_rgb_frame = (raw, stamp)
        # Publish full-res RGB immediately from the capture thread; a slow
        # subscriber here does not block the depth/cloud capture below.
        if self._rgb_pub.get_subscription_count() > 0:
            self._publish_image(raw, self._rgb_pub, stamp, self._rgb_frame_id,
                                RGB_ENCODING, RGB_ITEMSIZE)
            self._publish_camera_info(self._rgb_info_pub, DEFAULT_WIDTH,
                                      DEFAULT_HEIGHT, self._rgb_frame_id, False,
                                      stamp)
        return True

    def _capture_depth(self, driver: FreenectSyncDriver) -> bool:
        try:
            frame = driver.get_depth()
        except Exception as exc:
            self._note_lost('depth capture failed: %s' % (exc,))
            return False
        if frame is None:
            self._note_lost('no depth frame from libfreenect_sync')
            return False
        raw, _timestamp = frame
        stamp = self.get_clock().now().to_msg()
        with self._frame_lock:
            self._last_depth_frame = (raw, stamp)
        if self._depth_pub.get_subscription_count() > 0:
            self._publish_image(raw, self._depth_pub, stamp, self._depth_frame_id,
                                DEPTH_ENCODING, DEPTH_ITEMSIZE)
            self._publish_camera_info(self._depth_info_pub, DEFAULT_WIDTH,
                                      DEFAULT_HEIGHT, self._depth_frame_id, True,
                                      stamp)
        return True

    # ---------------------------------------------------------------- viz loop
    def _viz_loop(self) -> None:
        """Publishes light topics: decimated cloud + compressed RGB, throttled."""
        while not self._capture_stop.is_set():
            now = time.monotonic()
            with self._frame_lock:
                rgb_frame = self._last_rgb_frame
                depth_frame = self._last_depth_frame

            # Decimated cloud for RViz (only when subscribed, at viz_rate).
            if (self._enable_viz_cloud and self._viz_period > 0.0
                    and rgb_frame is not None and depth_frame is not None
                    and self._viz_cloud_pub.get_subscription_count() > 0
                    and (now - self._last_viz_cloud_mono) >= self._viz_period):
                self._last_viz_cloud_mono = now
                self._publish_viz_cloud(rgb_frame, depth_frame)

            # Compressed RGB for RViz (only when subscribed, at viz_rgb_rate).
            if (self._enable_viz_rgb and self._viz_rgb_period > 0.0
                    and rgb_frame is not None
                    and self._viz_rgb_pub.get_subscription_count() > 0
                    and (now - self._last_viz_rgb_mono) >= self._viz_rgb_period):
                self._last_viz_rgb_mono = now
                self._publish_viz_rgb(rgb_frame)

            self._capture_stop.wait(0.1)

    def _publish_viz_cloud(self, rgb_frame, depth_frame) -> None:
        """Decimated cloud (every Nth point per axis) for remote RViz."""
        try:
            rgb_raw, _ = rgb_frame
            depth_raw, depth_stamp = depth_frame
            xyz_d, colors_d = rgbd_to_viz_arrays(
                rgb_raw, depth_raw, DEFAULT_WIDTH, DEFAULT_HEIGHT,
                stride=int(self._viz_decimation),
                max_points=self._viz_max_points,
            )
            packed_d = packed_rgb_float(colors_d)
            vertices = np.empty((xyz_d.shape[0], 4), dtype=np.float32)
            vertices[:, :3] = xyz_d
            vertices[:, 3] = packed_d
            cloud = PointCloud2()
            cloud.header.stamp = depth_stamp
            cloud.header.frame_id = self._pointcloud_frame_id
            cloud.height = 1
            cloud.width = int(xyz_d.shape[0])
            cloud.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            cloud.is_bigendian = False
            cloud.point_step = 16
            cloud.row_step = cloud.point_step * cloud.width
            cloud.data = vertices.tobytes()
            cloud.is_dense = True
            self._viz_cloud_pub.publish(cloud)
        except Exception as exc:
            if not getattr(self, '_viz_cloud_warned', False):
                self.get_logger().warning(f'Viz cloud publication failed: {exc}')
                self._viz_cloud_warned = True

    def _publish_viz_rgb(self, rgb_frame) -> None:
        """JPEG-compressed RGB for remote RViz (avoids image_transport dep)."""
        try:
            import cv2
            raw, stamp = rgb_frame
            img = np.frombuffer(raw, dtype=np.uint8).reshape(
                DEFAULT_HEIGHT, DEFAULT_WIDTH, 3)
            # Kinect gives RGB, OpenCV encodes BGR: convert so colors are right.
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode('.jpg', img,
                                   [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                return
            msg = CompressedImage()
            msg.header.frame_id = self._rgb_frame_id
            msg.header.stamp = stamp
            msg.format = 'rgb8; jpeg compressed bgr8'
            msg.data = buf.tobytes()
            self._viz_rgb_pub.publish(msg)
        except ImportError:
            if not getattr(self, '_cv2_warned', False):
                self.get_logger().warn(
                    'cv2 not available; skipping compressed RGB topic')
                self._cv2_warned = True
        except Exception as exc:
            if not getattr(self, '_viz_rgb_warned', False):
                self.get_logger().warning(f'Viz RGB publication failed: {exc}')
                self._viz_rgb_warned = True

    # ------------------------------------------------------------ point cloud
    def _publish_pointcloud(self) -> None:
        """Publish a coloured XYZ+rgb cloud from the cached RGB-D pair.

        Only computed/published when the full cloud has subscribers.
        """
        if self._pointcloud_pub.get_subscription_count() == 0:
            return
        with self._frame_lock:
            rgb_frame = self._last_rgb_frame
            depth_frame = self._last_depth_frame
        if rgb_frame is None or depth_frame is None:
            return
        try:
            rgb_raw, _ = rgb_frame
            depth_raw, depth_stamp = depth_frame
            xyz, colors = rgbd_to_arrays(
                rgb_raw, depth_raw, DEFAULT_WIDTH, DEFAULT_HEIGHT,
            )
            packed = packed_rgb_float(colors)
            vertices = np.empty((xyz.shape[0], 4), dtype=np.float32)
            vertices[:, :3] = xyz
            vertices[:, 3] = packed
            cloud = PointCloud2()
            cloud.header.stamp = depth_stamp
            cloud.header.frame_id = self._pointcloud_frame_id
            cloud.height = 1
            cloud.width = int(xyz.shape[0])
            cloud.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            cloud.is_bigendian = False
            cloud.point_step = 16
            cloud.row_step = cloud.point_step * cloud.width
            cloud.data = vertices.tobytes()
            cloud.is_dense = True
            self._pointcloud_pub.publish(cloud)
        except Exception as exc:
            if not getattr(self, '_pointcloud_warned', False):
                self.get_logger().warning(f'PointCloud2 publication failed: {exc}')
                self._pointcloud_warned = True

    def _publish_image(self, raw: bytes, pub, stamp, frame_id: str,
                       encoding: str, itemsize: int) -> None:
        msg = Image()
        msg.header.frame_id = frame_id
        msg.header.stamp = stamp
        msg.height = DEFAULT_HEIGHT
        msg.width = DEFAULT_WIDTH
        msg.encoding = encoding
        # libfreenect hands back little-endian buffers; ARM64 is little-endian
        # too, so 16UC1 depth needs no byte swapping.
        msg.is_bigendian = 0
        msg.step = DEFAULT_WIDTH * itemsize
        msg.data = raw
        pub.publish(msg)

    def _publish_camera_info(self, pub, width: int, height: int,
                             frame_id: str, is_depth: bool, stamp) -> None:
        msg = CameraInfo()
        _assign_camera_info(
            msg, build_camera_info_dict(width, height, frame_id, is_depth))
        msg.header.stamp = stamp
        pub.publish(msg)

    def _on_timer(self) -> None:
        driver = self._ensure_driver()
        if driver is None:
            self._publish_state(None)
            return

        # Full point cloud: only when subscribed (cheap check, no compute).
        if (self._enable_rgb and self._enable_depth
                and self._enable_pointcloud
                and self._pointcloud_pub.get_subscription_count() > 0):
            self._publish_pointcloud()
        self._publish_state(driver)

    # ------------------------------------------------------------------- state
    def _publish_state(self, driver: Optional[FreenectSyncDriver]) -> None:
        now = time.monotonic()
        if self._state_period and (now - self._last_state_mono) < self._state_period:
            return
        previous_state_mono = self._last_state_mono
        self._last_state_mono = now
        stamp = self.get_clock().now().to_msg()
        if driver is None:
            self._tilt_filter.reset()
            self._publish_joint_state(0.0, stamp)
            return
        try:
            state = driver.get_tilt_state()
        except Exception as exc:
            self._note_lost('tilt state failed: %s' % (exc,))
            self._tilt_filter.reset()
            self._publish_joint_state(0.0, stamp)
            return
        if state is None:
            self._tilt_filter.reset()
            self._publish_joint_state(0.0, stamp)
            return

        reported_angle = state.tilt_angle_degrees
        motor_angle = None
        if (reported_angle is not None
                and not (state.tilt_status & TILT_STATUS_MOVING)):
            motor_angle = reported_angle
        accel_mks = accelerometer_mks(
            state.accelerometer_x, state.accelerometer_y,
            state.accelerometer_z)
        dt = (now - previous_state_mono if previous_state_mono > 0.0
              else self._state_period or 0.1)
        tilt_degrees = self._tilt_filter.update(motor_angle, accel_mks, dt)
        self._publish_joint_state(
            joint_angle_radians(tilt_degrees, self._tilt_joint_sign,
                                self._tilt_joint_limit), stamp)

        if reported_angle is not None:
            angle = Float32()
            angle.data = float(reported_angle)
            self._tilt_pub.publish(angle)

        # Skip accel publish when nobody is listening (cheap check).
        if self._accel_pub.get_subscription_count() > 0:
            accel = Vector3Stamped()
            accel.header.frame_id = self._rgb_frame_id
            accel.header.stamp = stamp
            accel.vector.x = float(state.accelerometer_x)
            accel.vector.y = float(state.accelerometer_y)
            accel.vector.z = float(state.accelerometer_z)
            self._accel_pub.publish(accel)

    def _publish_joint_state(self, position: float, stamp) -> None:
        """Publish only the camera joint; wheel publishers own the others."""
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = [self._tilt_joint_name]
        msg.position = [float(position)]
        self._joint_state_pub.publish(msg)

    # ------------------------------------------------------------------ cmd io
    def _on_tilt_cmd(self, msg: Float32) -> None:
        if not self._enable_tilt_led:
            return
        requested = clamp_tilt_degrees(msg.data)
        raw = float(msg.data)
        if math.isfinite(raw) and float(requested) != raw:
            self.get_logger().warn(
                'tilt command %+.1f deg clamped to %+d deg' % (raw, requested))
        driver = self._ensure_driver()
        if driver is None:
            self.get_logger().warn(
                'dropping tilt command, Kinect unavailable',
                throttle_duration_sec=10.0)
            return
        try:
            driver.set_tilt(requested)
        except Exception as exc:
            self._note_lost('tilt command failed: %s' % (exc,))
            return
        self.get_logger().info('tilt set to %+d deg' % (requested,))

    def _on_led_cmd(self, msg: String) -> None:
        if not self._enable_tilt_led:
            return
        try:
            mode = parse_led_mode(msg.data)
        except ValueError as exc:
            self.get_logger().warn(str(exc))
            return
        driver = self._ensure_driver()
        if driver is None:
            self.get_logger().warn(
                'dropping LED command, Kinect unavailable',
                throttle_duration_sec=10.0)
            return
        try:
            driver.set_led(mode)
        except Exception as exc:
            self._note_lost('LED command failed: %s' % (exc,))
            return
        self.get_logger().info('LED set to %s (%d)'
                               % (msg.data.strip().lower(), mode))

    # ---------------------------------------------------------------- teardown
    def destroy_node(self) -> bool:
        self._capture_stop.set()
        if self._capture_thread.is_alive():
            self._capture_thread.join(timeout=2.0)
        if self._viz_thread.is_alive():
            self._viz_thread.join(timeout=2.0)
        driver = self._driver
        if driver is not None:
            try:
                driver.stop()
            except Exception as exc:
                self.get_logger().warn('freenect_sync_stop failed: %s' % (exc,))
            self._driver = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KinectV1Node()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
