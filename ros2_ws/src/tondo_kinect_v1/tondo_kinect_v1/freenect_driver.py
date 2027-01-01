"""ctypes bindings for libfreenect_sync (Microsoft Kinect v1 / Xbox NUI).

This module is deliberately free of ``rclpy`` and of any compiled extension:
everything is ``ctypes``, so it imports and unit-tests on any machine, with or
without a Kinect attached. ``FreenectSyncDriver`` accepts an injected library
object so the ROS 2 nodes can be exercised against a mock.

libfreenect_sync runs one background thread per device and serialises access,
which is why no locking is needed here.
"""

from __future__ import annotations

import ctypes
import math
from typing import Any, Dict, NamedTuple, Optional, Sequence, Tuple

from tondo_kinect_v1.tilt import tilt_degrees_from_raw

# freenect_video_format
FREENECT_VIDEO_RGB = 0
# freenect_depth_format
FREENECT_DEPTH_REGISTERED = 4
FREENECT_DEPTH_MM = 5

# Kinect v1 tilt mechanism stops around +/-30 degrees; libfreenect rejects
# anything outside that window.
TILT_MIN_DEGREES = -30
TILT_MAX_DEGREES = 30

# freenect_led_options
LED_MODES: Dict[str, int] = {
    'off': 0,
    'green': 1,
    'red': 2,
    'yellow': 3,
    'blink_green': 4,
    'blink_red_yellow': 6,
}

# SONAME order matters: distro packages ship versioned names.
LIBRARY_NAMES: Tuple[str, ...] = (
    'libfreenect_sync.so.0.5',
    'libfreenect_sync.so.0',
    'libfreenect_sync.so',
)

DEFAULT_WIDTH = 640
DEFAULT_HEIGHT = 480

# OpenNI/PrimeSense factory intrinsics, measured at 640x480.
RGB_INTRINSICS = (529.215, 529.215, 318.90, 237.60)
DEPTH_INTRINSICS = (571.60, 571.60, 320.50, 237.50)


class FreenectDriverError(RuntimeError):
    """Raised when libfreenect_sync cannot be loaded or used."""


class TiltState(NamedTuple):
    """Decoded ``freenect_raw_tilt_state``."""

    accelerometer_x: int
    accelerometer_y: int
    accelerometer_z: int
    tilt_angle_degrees: Optional[float]
    tilt_status: int


def clamp_tilt_degrees(angle: Any) -> int:
    """Return ``angle`` as an integer degrees value inside [-30, +30].

    Non-numeric, NaN and infinite inputs collapse to 0 (level) rather than
    propagating, because the caller is usually a ROS topic subscriber fed by
    external nodes.
    """
    try:
        value = float(angle)
    except (TypeError, ValueError):
        return 0
    if math.isnan(value) or math.isinf(value):
        return 0
    value = round(value)
    if value < TILT_MIN_DEGREES:
        return TILT_MIN_DEGREES
    if value > TILT_MAX_DEGREES:
        return TILT_MAX_DEGREES
    return int(value)


def parse_led_mode(name: Any) -> int:
    """Map a LED mode name (case/whitespace insensitive) to its enum value.

    Raises ValueError for unknown names so a typo on /kinect/led/cmd is
    reported instead of silently doing something else.
    """
    if isinstance(name, bytes):
        name = name.decode('utf-8', 'replace')
    if not isinstance(name, str):
        raise ValueError(
            'unknown Kinect LED mode %r, expected one of %s'
            % (name, ', '.join(sorted(LED_MODES)))
        )
    key = name.strip().lower().replace('-', '_').replace(' ', '_')
    if key not in LED_MODES:
        raise ValueError(
            'unknown Kinect LED mode %r, expected one of %s'
            % (name, ', '.join(sorted(LED_MODES)))
        )
    return LED_MODES[key]


def build_camera_info_dict(width: int,
                           height: int,
                           frame_id: str,
                           is_depth: bool) -> Dict[str, Any]:
    """Intrinsic calibration for a Kinect v1 stream, as a plain dict.

    The factory intrinsics are quoted for 640x480, so they are scaled with the
    requested resolution. ``is_depth`` selects the depth (unregistered) focal
    length, which differs from the RGB one.
    """
    width = int(width)
    height = int(height)
    fx, fy, cx, cy = DEPTH_INTRINSICS if is_depth else RGB_INTRINSICS
    sx = width / float(DEFAULT_WIDTH)
    sy = height / float(DEFAULT_HEIGHT)
    fx *= sx
    cx *= sx
    fy *= sy
    cy *= sy
    return {
        'frame_id': frame_id,
        'width': width,
        'height': height,
        'distortion_model': 'plumb_bob',
        'D': [0.0, 0.0, 0.0, 0.0, 0.0],
        'K': [fx, 0.0, cx,
              0.0, fy, cy,
              0.0, 0.0, 1.0],
        'R': [1.0, 0.0, 0.0,
              0.0, 1.0, 0.0,
              0.0, 0.0, 1.0],
        # No depth->RGB registration is applied by this driver, so P2 keeps the
        # depth focal length and tx stays 0.
        'P': [fx, 0.0, cx, 0.0,
              0.0, fy, cy, 0.0,
              0.0, 0.0, 1.0, 0.0],
        'binning_x': 0,
        'binning_y': 0,
        'roi': {'x_offset': 0, 'y_offset': 0,
                'height': height, 'width': width, 'do_rectify': False},
    }


class FreenectRawTiltState(ctypes.Structure):
    """Mirror of ``freenect_raw_tilt_state`` returned by the sync API."""

    _fields_ = [
        ('accelerometer_x', ctypes.c_int16),
        ('accelerometer_y', ctypes.c_int16),
        ('accelerometer_z', ctypes.c_int16),
        ('tilt_angle', ctypes.c_int8),
        ('tilt_status', ctypes.c_int32),
    ]


def load_library(names: Sequence[str] = LIBRARY_NAMES) -> ctypes.CDLL:
    """Load libfreenect_sync, trying the known SONAMEs in order."""
    errors = []
    for name in names:
        try:
            return ctypes.CDLL(name)
        except OSError as exc:  # missing SONAME is the common case
            errors.append('%s: %s' % (name, exc))
    raise FreenectDriverError(
        'unable to load libfreenect_sync (tried %s). Install libfreenect-dev '
        'and libusb-1.0-0, or build libfreenect for ARM64. Details: %s'
        % (', '.join(names), '; '.join(errors))
    )


class FreenectSyncDriver:
    """Thin, injectable wrapper over the libfreenect_sync entry points."""

    def __init__(self,
                 lib: Optional[Any] = None,
                 device_index: int = 0,
                 depth_format: int = FREENECT_DEPTH_MM,
                 width: int = DEFAULT_WIDTH,
                 height: int = DEFAULT_HEIGHT):
        self.lib = lib if lib is not None else load_library()
        self.device_index = int(device_index)
        self.depth_format = int(depth_format)
        self.width = int(width)
        self.height = int(height)
        self._configure_signatures()

    # ------------------------------------------------------------------ setup
    def _configure_signatures(self) -> None:
        lib = self.lib
        void_pp = ctypes.POINTER(ctypes.c_void_p)
        uint32_p = ctypes.POINTER(ctypes.c_uint32)
        tilt_pp = ctypes.POINTER(ctypes.POINTER(FreenectRawTiltState))

        def signature(name, argtypes, restype=ctypes.c_int):
            func = getattr(lib, name, None)
            if func is None:
                return None
            func.argtypes = argtypes
            func.restype = restype
            return func

        signature('freenect_sync_get_video',
                  [void_pp, uint32_p, ctypes.c_int, ctypes.c_int])
        signature('freenect_sync_get_depth',
                  [void_pp, uint32_p, ctypes.c_int, ctypes.c_int])
        signature('freenect_sync_set_tilt_degs',
                  [ctypes.c_int, ctypes.c_int])
        signature('freenect_sync_set_led',
                  [ctypes.c_int, ctypes.c_int])
        signature('freenect_sync_get_tilt_state',
                  [tilt_pp, ctypes.c_int])
        signature('freenect_sync_stop', [])

    @property
    def available(self) -> bool:
        return getattr(self.lib, 'freenect_sync_get_video', None) is not None

    # ------------------------------------------------------------------ video
    def _get_frame(self, func_name: str, fmt: int, nbytes: int):
        func = getattr(self.lib, func_name, None)
        if func is None:
            raise FreenectDriverError('libfreenect_sync is missing %s' % func_name)
        data = ctypes.c_void_p()
        timestamp = ctypes.c_uint32(0)
        # pointer() rather than byref() so a Python mock can write the out
        # parameters back through index assignment.
        rc = func(ctypes.pointer(data), ctypes.pointer(timestamp),
                  self.device_index, fmt)
        if rc != 0 or not data:
            return None
        raw = ctypes.cast(data, ctypes.POINTER(ctypes.c_ubyte * nbytes))
        return bytes(raw.contents), int(timestamp.value)

    def get_rgb(self) -> Optional[Tuple[bytes, int]]:
        """Return ``(640*480*3 RGB bytes, timestamp_ms)`` or None if no frame."""
        return self._get_frame('freenect_sync_get_video', FREENECT_VIDEO_RGB,
                               self.width * self.height * 3)

    def get_depth(self) -> Optional[Tuple[bytes, int]]:
        """Return ``(640*480 uint16 little-endian, timestamp_ms)`` or None."""
        nbytes = self.width * self.height * 2
        return self._get_frame('freenect_sync_get_depth', self.depth_format,
                               nbytes)

    # ------------------------------------------------------------------ motor
    def set_tilt(self, angle_degrees: Any) -> int:
        """Command the tilt motor; returns the clamped angle actually sent."""
        angle = clamp_tilt_degrees(angle_degrees)
        func = getattr(self.lib, 'freenect_sync_set_tilt_degs', None)
        if func is None:
            raise FreenectDriverError('libfreenect_sync is missing set_tilt_degs')
        func(angle, self.device_index)
        return angle

    def set_led(self, mode: Any) -> int:
        """Command the LED ring; ``mode`` is a name or a raw enum value."""
        if isinstance(mode, bool):
            raise ValueError('invalid Kinect LED mode %r' % (mode,))
        if isinstance(mode, int):
            if mode not in LED_MODES.values():
                raise ValueError('invalid Kinect LED mode %r' % (mode,))
            code = int(mode)
        else:
            code = parse_led_mode(mode)
        func = getattr(self.lib, 'freenect_sync_set_led', None)
        if func is None:
            raise FreenectDriverError('libfreenect_sync is missing set_led')
        func(code, self.device_index)
        return code

    # ------------------------------------------------------------------ tilt
    def get_tilt_state(self) -> Optional[TiltState]:
        """Read the raw tilt/accelerometer state, or None if unavailable."""
        func = getattr(self.lib, 'freenect_sync_get_tilt_state', None)
        if func is None:
            raise FreenectDriverError('libfreenect_sync is missing get_tilt_state')
        # argtypes is POINTER(POINTER(FreenectRawTiltState)): pass a typed pointer
        state = ctypes.POINTER(FreenectRawTiltState)()
        rc = func(ctypes.byref(state), self.device_index)
        if rc != 0 or not state:
            return None
        raw = state.contents
        return TiltState(
            accelerometer_x=int(raw.accelerometer_x),
            accelerometer_y=int(raw.accelerometer_y),
            accelerometer_z=int(raw.accelerometer_z),
            tilt_angle_degrees=tilt_degrees_from_raw(raw.tilt_angle),
            tilt_status=int(raw.tilt_status),
        )

    # ----------------------------------------------------------------- teardown
    def stop(self) -> None:
        """Stop the libfreenect_sync worker thread (idempotent)."""
        func = getattr(self.lib, 'freenect_sync_stop', None)
        if func is None:
            return
        func()
