"""Pure kinematic functions for Tondo reverse docking on base_footprint."""

import math

BASE_REAR_X = -0.400
FINAL_POSITION_TOLERANCE = 0.02
FINAL_ANGLE_TOLERANCE = math.radians(3.0)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rear_to_base(rear_x, rear_y, yaw):
    """Convert rear error relative to base_rear_docked into base_footprint error."""
    return (
        rear_x + math.cos(yaw) * -BASE_REAR_X + BASE_REAR_X,
        rear_y + math.sin(yaw) * -BASE_REAR_X,
    )


def is_feasible(x, y, yaw=0.0):
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return False
    return x >= 0.25 and abs(y) <= 0.3 * x + 1e-9 and abs(normalize_angle(yaw)) <= math.pi / 2


def control_command(x, y, theta, speed=0.12, min_speed=0.04,
                    max_angular_velocity=0.6, k_y=12.0, k_theta=7.0):
    """w = v * (k_y * e_y + k_theta * sin(e_theta)), v < 0.

    x, y and theta are the base_footprint error in the docked frame.
    e_y = -y / r**2 and the heading term is scaled by 1/r, where r is the
    remaining distance. These gains drive both lateral and heading error to
    zero at the dock. Angular saturation never reduces the linear speed.
    """
    r = max(x, 0.05)
    e_y = -y / (r * r)
    e_theta = normalize_angle(theta)
    speed_magnitude = max(min_speed, min(speed, 0.6 * max(0.0, x)))
    curvature = k_y * e_y + (k_theta / r) * math.sin(e_theta)
    # Preserve curvature when angular speed saturates, while keeping minimum speed.
    if abs(curvature) * speed_magnitude > max_angular_velocity:
        speed_magnitude = max(min_speed, max_angular_velocity / abs(curvature))
    speed_magnitude = min(speed_magnitude, max(speed, min_speed))
    v = -speed_magnitude
    w = v * curvature
    w = max(-max_angular_velocity, min(max_angular_velocity, w))
    return v, w


def final_tag_error(base_rear, base_rear_docked=(0.0, 0.0, 0.0)):
    position_error = math.hypot(
        base_rear[0] - base_rear_docked[0],
        base_rear[1] - base_rear_docked[1],
    )
    angle_error = abs(normalize_angle(base_rear[2] - base_rear_docked[2]))
    return position_error, angle_error


def final_tag_passes(base_rear, base_rear_docked=(0.0, 0.0, 0.0)):
    position_error, angle_error = final_tag_error(base_rear, base_rear_docked)
    return (position_error <= FINAL_POSITION_TOLERANCE
            and angle_error <= FINAL_ANGLE_TOLERANCE)
