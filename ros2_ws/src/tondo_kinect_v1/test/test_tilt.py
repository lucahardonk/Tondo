"""Hardware-free tests for Kinect tilt conversion and feedback selection."""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from tondo_kinect_v1.tilt import (  # noqa: E402
    FREENECT_COUNTS_PER_G,
    STANDARD_GRAVITY,
    TiltFeedbackFilter,
    accelerometer_mks,
    accelerometer_pitch_degrees,
    joint_angle_radians,
    tilt_degrees_from_raw,
)


def test_raw_tilt_is_half_degrees_and_sentinel_is_rejected():
    assert tilt_degrees_from_raw(30) == 15.0
    assert tilt_degrees_from_raw(-30) == -15.0
    assert tilt_degrees_from_raw(0) == 0.0
    assert tilt_degrees_from_raw(-128) is None
    assert tilt_degrees_from_raw(128) is None


def test_accelerometer_counts_convert_to_mks():
    x, y, z = accelerometer_mks(FREENECT_COUNTS_PER_G, 0, 0)
    assert x == pytest.approx(STANDARD_GRAVITY)
    assert y == 0.0
    assert z == 0.0


def test_optical_accelerometer_pitch_and_gravity_rejection():
    g = STANDARD_GRAVITY
    angle = math.radians(15.0)
    pitch = accelerometer_pitch_degrees((0.0, -g * math.cos(angle),
                                         g * math.sin(angle)))
    assert pitch == pytest.approx(15.0)
    assert accelerometer_pitch_degrees((0.0, -g, 0.0)) == pytest.approx(0.0)
    assert accelerometer_pitch_degrees((0.0, -2.0 * g, 0.0)) is None
    assert accelerometer_pitch_degrees((0.0, 0.0, 0.0)) is None
    assert accelerometer_pitch_degrees((0.0, math.nan, 0.0)) is None


def test_joint_sign_and_urdf_limit():
    expected = -math.radians(15.0)
    assert joint_angle_radians(15.0) == pytest.approx(expected)
    assert joint_angle_radians(15.0, sign=1.0) == pytest.approx(-expected)
    assert joint_angle_radians(80.0, limit=0.55) == pytest.approx(-0.55)
    assert joint_angle_radians(-80.0, limit=0.55) == pytest.approx(0.55)


def test_fused_filter_uses_accel_then_motor_fallback():
    g = STANDARD_GRAVITY
    angle = math.radians(10.0)
    accel = (0.0, -g * math.cos(angle), g * math.sin(angle))
    filt = TiltFeedbackFilter(cutoff_hz=0.0)
    assert filt.update(4.0, accel, dt=0.1) == pytest.approx(10.0)
    # A 2 g sample is not a valid gravity reference; use the encoder.
    assert filt.update(7.0, (0.0, -2.0 * g, 0.0), dt=0.1) == pytest.approx(7.0)


def test_filter_low_pass_and_source_selection():
    g = STANDARD_GRAVITY
    filt = TiltFeedbackFilter(source='accel', cutoff_hz=2.0)
    assert filt.update(20.0, (0.0, -g, 0.0), dt=0.1) == pytest.approx(0.0)
    result = filt.update(20.0, (0.0, -g * math.cos(math.radians(10.0)),
                                g * math.sin(math.radians(10.0))), dt=0.1)
    alpha = 1.0 - math.exp(-2.0 * math.pi * 2.0 * 0.1)
    assert result == pytest.approx(10.0 * alpha)

    motor_only = TiltFeedbackFilter(source='motor')
    assert motor_only.update(12.0, (0.0, -g, 0.0)) == pytest.approx(12.0)
    no_data = TiltFeedbackFilter()
    assert no_data.update(None, (0.0, 0.0, 0.0)) == 0.0
    no_data.reset()
    assert no_data.update(None, (0.0, -g, 0.0)) == pytest.approx(0.0)


def test_invalid_filter_parameters_are_rejected():
    with pytest.raises(ValueError):
        TiltFeedbackFilter(source='command')
    with pytest.raises(ValueError):
        TiltFeedbackFilter(cutoff_hz=-1.0)
    with pytest.raises(ValueError):
        TiltFeedbackFilter(accel_g_tolerance=float('nan'))
