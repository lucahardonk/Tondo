import math

from odrive_pkg.kinematics import encoder_multiplier, linear_to_counts
import pytest


def test_linear_to_counts_uses_documented_cpr():
    radius = 0.125
    expected = 90.0 / (2.0 * math.pi * radius)
    assert linear_to_counts(1.0, radius, max_velocity=1000.0) == pytest.approx(expected)


def test_direction_and_velocity_limit():
    assert linear_to_counts(-1.0, 0.125, direction=-1.0, max_velocity=1000.0) > 0
    assert linear_to_counts(100.0, 0.125, max_velocity=20.0) == 20.0
    assert linear_to_counts(-100.0, 0.125, max_velocity=20.0) == -20.0


def test_encoder_multiplier_is_metres_per_count():
    assert encoder_multiplier(0.125) == pytest.approx(
        2.0 * math.pi * 0.125 / 90.0
    )


def test_invalid_geometry_is_rejected():
    with pytest.raises(ValueError):
        linear_to_counts(1.0, 0.0)
    with pytest.raises(ValueError):
        encoder_multiplier(0.125, 0.0)
