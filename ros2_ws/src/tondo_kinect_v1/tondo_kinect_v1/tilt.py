"""Pure Kinect v1 tilt conversion and feedback filtering.

The Kinect accelerometer is in the camera optical frame (x right, y down,
z forward). At rest it measures specific force, so level is approximately
``(0, -g, 0)``. A positive Kinect motor angle raises the camera nose; in
that case the upward specific-force vector has a positive optical z component.
Consequently the optical-frame pitch is ``atan2(az, -ay)``.

ROS' positive rotation about the URDF joint's +y axis lowers the nose. The
``joint_angle_radians`` helper therefore applies the configurable sign (default
``-1``) after converting degrees to radians.
"""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

FREENECT_COUNTS_PER_G = 819.0
STANDARD_GRAVITY = 9.80665
TILT_STATUS_MOVING = 0x04
DEFAULT_JOINT_LIMIT = 0.55


def tilt_degrees_from_raw(raw_angle: int) -> Optional[float]:
    """Convert libfreenect's signed half-degree value to degrees.

    ``0x80`` is the signed 8-bit representation of the invalid-angle sentinel
    (-128). Accept 128 too for callers that decode the unsigned byte.
    """
    try:
        value = int(raw_angle)
    except (TypeError, ValueError, OverflowError):
        return None
    if value in (-128, 128):
        return None
    return float(value) / 2.0


def accelerometer_mks(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Convert libfreenect accelerometer counts to m/s^2."""
    scale = STANDARD_GRAVITY / FREENECT_COUNTS_PER_G
    return float(x) * scale, float(y) * scale, float(z) * scale


def accelerometer_pitch_degrees(
        accel_mks: Sequence[float], gravity_tolerance: float = 0.25
) -> Optional[float]:
    """Return optical-frame pitch in degrees, or None if unreliable.

    A Kinect accelerometer at rest has a magnitude of one g. Linear robot
    acceleration changes that magnitude, so samples outside the tolerance are
    rejected instead of being allowed to rotate the TF incorrectly.
    """
    try:
        ax, ay, az = (float(value) for value in accel_mks)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in (ax, ay, az)):
        return None
    magnitude = math.sqrt(ax * ax + ay * ay + az * az)
    if not math.isfinite(magnitude) or magnitude <= 1.0e-9:
        return None
    tolerance = abs(float(gravity_tolerance))
    if not math.isfinite(tolerance):
        return None
    if abs(magnitude / STANDARD_GRAVITY - 1.0) > tolerance:
        return None
    pitch = math.atan2(az, -ay)
    if not math.isfinite(pitch):
        return None
    return math.degrees(pitch)


def joint_angle_radians(
        tilt_degrees: float, sign: float = -1.0,
        limit: float = DEFAULT_JOINT_LIMIT) -> float:
    """Convert Kinect tilt to a bounded ROS revolute-joint position."""
    try:
        value = float(tilt_degrees)
        sign_value = float(sign)
        limit_value = abs(float(limit))
    except (TypeError, ValueError, OverflowError):
        return 0.0
    if not math.isfinite(value) or not math.isfinite(sign_value):
        return 0.0
    if not math.isfinite(limit_value) or limit_value <= 0.0:
        limit_value = DEFAULT_JOINT_LIMIT
    angle = math.radians(value) * sign_value
    return max(-limit_value, min(limit_value, angle))


class TiltFeedbackFilter:
    """Select and smooth a real tilt angle without ROS or hardware.

    ``fused`` (the default) trusts a one-g accelerometer sample and applies a
    first-order low-pass filter. If that sample is unreliable, it uses the
    motor encoder angle directly. ``accel`` and ``motor`` restrict the source.
    If neither source is valid, the last angle is held (or zero at startup).
    Motor angles are not low-pass filtered: they are already encoder feedback.
    """

    def __init__(self, source: str = 'fused', cutoff_hz: float = 2.0,
                 accel_g_tolerance: float = 0.25) -> None:
        source = str(source).strip().lower()
        if source not in ('accel', 'motor', 'fused'):
            raise ValueError('tilt_source must be accel, motor, or fused')
        cutoff_hz = float(cutoff_hz)
        accel_g_tolerance = float(accel_g_tolerance)
        if not math.isfinite(cutoff_hz) or cutoff_hz < 0.0:
            raise ValueError('tilt_filter_cutoff_hz must be finite and >= 0')
        if (not math.isfinite(accel_g_tolerance)
                or accel_g_tolerance < 0.0):
            raise ValueError('tilt_accel_g_tolerance must be finite and >= 0')
        self.source = source
        self.cutoff_hz = cutoff_hz
        self.accel_g_tolerance = accel_g_tolerance
        self._angle_degrees: Optional[float] = None

    def reset(self) -> None:
        """Forget the held angle, for example when the device disappears."""
        self._angle_degrees = None

    def update(self, motor_angle_degrees: Optional[float],
               accel_mks: Sequence[float], dt: float = 0.1) -> float:
        """Return the current Kinect tilt in degrees."""
        try:
            motor = (float(motor_angle_degrees)
                     if motor_angle_degrees is not None else None)
        except (TypeError, ValueError, OverflowError):
            motor = None
        if motor is not None and not math.isfinite(motor):
            motor = None
        accel = accelerometer_pitch_degrees(
            accel_mks, gravity_tolerance=self.accel_g_tolerance)

        use_accel = self.source in ('accel', 'fused') and accel is not None
        use_motor = self.source in ('motor', 'fused') and motor is not None
        if self.source == 'accel':
            use_motor = False
        elif self.source == 'motor':
            use_accel = False

        if use_accel:
            measurement = accel
            if self._angle_degrees is None or self.cutoff_hz == 0.0:
                self._angle_degrees = measurement
            else:
                try:
                    dt = float(dt)
                except (TypeError, ValueError, OverflowError):
                    dt = 0.0
                if not math.isfinite(dt) or dt <= 0.0:
                    dt = 0.0
                alpha = 1.0 - math.exp(-2.0 * math.pi * self.cutoff_hz * dt)
                self._angle_degrees += alpha * (measurement - self._angle_degrees)
        elif use_motor:
            self._angle_degrees = motor
        elif self._angle_degrees is not None:
            return self._angle_degrees
        else:
            return 0.0
        return self._angle_degrees
