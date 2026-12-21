#!/usr/bin/env python3
"""Direction-of-arrival ROS 2 node for the Kinect v1 4-mic linear array.

Captures the 4-channel microphone array (USB 045e:02ad) with PortAudio and
runs the GCC-PHAT estimator from :mod:`tondo_kinect_v1.doa_math`. The Kinect
needs vendor firmware to expose its audio interface, so a missing device is a
warned-about, retried condition rather than a crash.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32

from tondo_kinect_v1.doa_math import estimate_doa

MIC_COUNT = 4
AUDIO_DTYPE = 'int16'
RETRY_PERIOD = 10.0


class KinectAudioDoaNode(Node):
    """Publishes azimuth, confidence and RMS energy of the dominant source."""

    def __init__(self) -> None:
        super().__init__('kinect_audio_doa_node')

        self.declare_parameter('audio_device_hint', 'Kinect')
        self.declare_parameter('audio_sample_rate', 16000)
        self.declare_parameter('audio_chunk_size', 2048)
        self.declare_parameter('doa_min_energy', 0.005)

        self._hint = str(self.get_parameter('audio_device_hint').value)
        self._sample_rate = int(self.get_parameter('audio_sample_rate').value)
        self._chunk = int(self.get_parameter('audio_chunk_size').value)
        self._min_energy = float(self.get_parameter('doa_min_energy').value)
        if self._chunk <= 0:
            self.get_logger().warn(
                'invalid audio_chunk_size %r, using 2048' % (self._chunk,))
            self._chunk = 2048

        self._doa_pub = self.create_publisher(
            Float32, '/kinect/audio/doa', qos_profile_sensor_data)
        self._confidence_pub = self.create_publisher(
            Float32, '/kinect/audio/doa_confidence', qos_profile_sensor_data)
        self._energy_pub = self.create_publisher(
            Float32, '/kinect/audio/energy', qos_profile_sensor_data)

        self._sounddevice = None
        self._stream = None
        self._device_index: Optional[int] = None
        self._capture_timer = None
        self._retry_timer = None
        self._last_error = ''

        self._open_stream()

    # ------------------------------------------------------------------ capture
    def _import_sounddevice(self) -> bool:
        if self._sounddevice is not None:
            return True
        try:
            import sounddevice
        except ImportError as exc:
            self.get_logger().error(
                'sounddevice is not importable (%s). Install python3-sounddevice '
                'or "pip3 install --break-system-packages sounddevice", plus '
                'libportaudio2.' % (exc,))
            return False
        self._sounddevice = sounddevice
        return True

    def _find_device(self) -> Optional[int]:
        """Index of an input device with >= 4 channels matching the hint."""
        sd = self._sounddevice
        try:
            devices = sd.query_devices()
        except Exception as exc:
            self._last_error = 'PortAudio enumeration failed: %s' % (exc,)
            return None

        hint = self._hint.strip().lower()
        candidates = []
        for index, dev in enumerate(devices):
            try:
                inputs = int(dev.get('max_input_channels', 0))
            except (TypeError, ValueError):
                continue
            if inputs < MIC_COUNT:
                continue
            name = str(dev.get('name', ''))
            if not hint or hint in name.lower():
                candidates.append((index, name))
        if not candidates:
            self._last_error = (
                'no %d-channel input device matching %r. Check that the Kinect '
                'audio firmware is loaded (lsusb shows 045e:02ad) and that the '
                'device is visible to PortAudio.' % (MIC_COUNT, self._hint))
            return None
        index, name = candidates[0]
        if len(candidates) > 1:
            self.get_logger().warn(
                'several input devices match %r, using %d "%s" (others: %s)'
                % (self._hint, index, name,
                   ', '.join('%d "%s"' % pair for pair in candidates[1:])))
        else:
            self.get_logger().info('using audio device %d "%s"' % (index, name))
        return index

    def _open_stream(self) -> None:
        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self._retry_timer = None
        if self._stream is not None:
            return
        if not self._import_sounddevice():
            self._schedule_retry()
            return

        index = self._find_device()
        if index is None:
            self.get_logger().warn(self._last_error,
                                   throttle_duration_sec=30.0)
            self._schedule_retry()
            return

        sd = self._sounddevice
        try:
            stream = sd.InputStream(
                device=index,
                samplerate=self._sample_rate,
                channels=MIC_COUNT,
                dtype=AUDIO_DTYPE,
                blocksize=self._chunk,
                latency='low')
            stream.start()
        except Exception as exc:
            self._last_error = ('could not open audio device %d: %s. The Kinect '
                                'v1 mic array needs its firmware loaded before '
                                'PortAudio can use it.' % (index, exc))
            self.get_logger().warn(self._last_error,
                                   throttle_duration_sec=30.0)
            self._schedule_retry()
            return

        self._stream = stream
        self._device_index = index
        self._capture_timer = self.create_timer(
            self._chunk / float(self._sample_rate), self._on_capture)
        self.get_logger().info(
            'capturing %d ch @ %d Hz from device %d'
            % (MIC_COUNT, self._sample_rate, index))

    def _schedule_retry(self) -> None:
        if self._retry_timer is None:
            self._retry_timer = self.create_timer(RETRY_PERIOD, self._open_stream)

    def _close_stream(self) -> None:
        stream = self._stream
        self._stream = None
        self._device_index = None
        if stream is None:
            return
        for action in ('stop', 'close'):
            try:
                getattr(stream, action)()
            except Exception as exc:
                self.get_logger().debug('audio %s failed: %s' % (action, exc))

    # ------------------------------------------------------------------- cycle
    def _on_capture(self) -> None:
        stream = self._stream
        if stream is None:
            return
        try:
            frames, overflowed = stream.read(self._chunk)
        except Exception as exc:
            self.get_logger().warn(
                'audio capture failed (%s), reopening the stream' % (exc,))
            if self._capture_timer is not None:
                self._capture_timer.cancel()
                self._capture_timer = None
            self._close_stream()
            self._schedule_retry()
            return
        if overflowed:
            self.get_logger().debug('audio capture overrun',
                                    throttle_duration_sec=5.0)

        chunk = np.asarray(frames)
        if chunk.ndim == 1:
            chunk = chunk.reshape(-1, MIC_COUNT)

        try:
            azimuth, confidence, energy = estimate_doa(
                chunk,
                sample_rate=self._sample_rate,
                min_energy=self._min_energy)
        except Exception as exc:
            self.get_logger().warn('DOA estimation failed: %s' % (exc,))
            return

        self._publish(azimuth, confidence, energy)

    def _publish(self, azimuth: float, confidence: float, energy: float) -> None:
        doa = Float32()
        doa.data = float(azimuth)
        self._doa_pub.publish(doa)

        conf = Float32()
        conf.data = float(confidence)
        self._confidence_pub.publish(conf)

        rms = Float32()
        rms.data = float(energy)
        self._energy_pub.publish(rms)

    # ---------------------------------------------------------------- teardown
    def destroy_node(self) -> bool:
        if self._retry_timer is not None:
            self._retry_timer.cancel()
        if self._capture_timer is not None:
            self._capture_timer.cancel()
        self._close_stream()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KinectAudioDoaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
