import math

from odrive_pkg.kinematics import DEFAULT_COUNTS_PER_REV, encoder_multiplier, linear_to_counts
import pytest


def test_linear_to_counts_uses_documented_cpr():
    radius = 0.11
    expected = DEFAULT_COUNTS_PER_REV / (2.0 * math.pi * radius)
    assert linear_to_counts(1.0, radius, max_velocity=1000.0) == pytest.approx(expected)


def test_default_cpr_is_one_turn_per_revolution():
    # ODrive firmware 0.5.x reporta giri (turns), non conteggi di encoder.
    assert DEFAULT_COUNTS_PER_REV == 1.0
    # 1 m/s su ruota da 0.11 m -> 1/(2*pi*r) giri/s.
    assert linear_to_counts(1.0, 0.11, max_velocity=1000.0) == pytest.approx(
        1.0 / (2.0 * math.pi * 0.11)
    )


def test_direction_and_velocity_limit():
    assert linear_to_counts(-1.0, 0.11, direction=-1.0, max_velocity=1000.0) > 0
    assert linear_to_counts(100.0, 0.11, max_velocity=20.0) == 20.0
    assert linear_to_counts(-100.0, 0.11, max_velocity=20.0) == -20.0


def test_encoder_multiplier_is_metres_per_count():
    assert encoder_multiplier(0.11) == pytest.approx(
        2.0 * math.pi * 0.11 / DEFAULT_COUNTS_PER_REV
    )


def test_invalid_geometry_is_rejected():
    with pytest.raises(ValueError):
        linear_to_counts(1.0, 0.0)
    with pytest.raises(ValueError):
        encoder_multiplier(0.11, 0.0)
