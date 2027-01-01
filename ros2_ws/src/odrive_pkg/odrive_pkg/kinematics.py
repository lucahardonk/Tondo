"""Unit conversions for the ODrive differential-drive controller."""

import math


# ODrive firmware 0.5.x reports turns, not encoder counts: 1 turn per revolution.
DEFAULT_COUNTS_PER_REV = 1.0


def linear_to_counts(
    linear, wheel_radius, direction=1.0, max_velocity=20.0,
    counts_per_rev=DEFAULT_COUNTS_PER_REV,
):
    """
    Convert wheel surface speed in m/s to ODrive encoder counts/s.

    ``max_velocity`` is expressed in counts/s, matching ODrive input_vel.
    """
    if wheel_radius <= 0 or counts_per_rev <= 0:
        raise ValueError('wheel radius and counts per revolution must be positive')
    counts = linear * direction * counts_per_rev / (2.0 * math.pi * wheel_radius)
    return max(-max_velocity, min(max_velocity, counts))


def encoder_multiplier(wheel_radius, counts_per_rev=DEFAULT_COUNTS_PER_REV):
    """Return metres travelled per ODrive encoder count."""
    if wheel_radius <= 0 or counts_per_rev <= 0:
        raise ValueError('wheel radius and counts per revolution must be positive')
    return 2.0 * math.pi * wheel_radius / counts_per_rev
