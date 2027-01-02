import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dock_control import (closest_point, final_tag_error, final_tag_passes,
                          hermite_spline, is_feasible, path_lengths,
                          rear_to_base, rear_to_base_command,
                          rear_velocity_command, reference_speed,
                          tracking_errors)


def test_spline_endpoints_and_spacing():
    start = (0.45, 0.06, math.radians(4.0))
    path = hermite_spline(start, step=0.01)
    assert path[0][:2] == pytest.approx(start[:2])
    assert path[-1][:2] == pytest.approx((0.0, 0.0))
    gaps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])]
    assert all(g == pytest.approx(0.01, abs=1e-3) for g in gaps[:-1])
    assert gaps[-1] <= 0.01 + 1e-6


def test_aligned_start_gives_straight_line():
    path = hermite_spline((0.50, 0.0, 0.0))
    assert max(abs(p[1]) for p in path) < 1e-9
    # Travel direction is toward -x, i.e. opposite the robot heading.
    assert all(abs(abs(p[2]) - math.pi) < 1e-6 for p in path)
    xs = [p[0] for p in path]
    assert all(b < a for a, b in zip(xs, xs[1:]))


def test_spline_end_tangent_follows_dock_axis():
    path = hermite_spline((0.40, 0.08, math.radians(-5.0)))
    assert abs(abs(path[-1][2]) - math.pi) < math.radians(2.0)
    # Start tangent follows the reverse of the start heading.
    start_travel = math.radians(-5.0) + math.pi
    assert abs(math.atan2(math.sin(path[0][2] - start_travel),
                          math.cos(path[0][2] - start_travel))) < math.radians(2.0)


def test_closest_point_cross_track_sign_and_monotonic_index():
    path = hermite_spline((0.50, 0.0, 0.0))
    cum = path_lengths(path)
    # Travel is toward -x; the left side of that direction is -y.
    left = tracking_errors(path, (0.30, -0.02, 0.0), 0, cum)
    right = tracking_errors(path, (0.30, 0.02, 0.0), 0, cum)
    assert left['e_ct'] == pytest.approx(0.02, abs=1e-3)
    assert right['e_ct'] == pytest.approx(-0.02, abs=1e-3)
    assert left['dist_to_end'] == pytest.approx(0.30, abs=0.01)
    ahead = closest_point(path, 0.20, 0.0, 0, cum)
    behind = closest_point(path, 0.40, 0.0, ahead['index'], cum)
    assert behind['index'] >= ahead['index']
    assert behind['x'] == pytest.approx(0.20, abs=0.011)


def test_heading_error_against_tangent():
    path = hermite_spline((0.50, 0.0, 0.0))
    err = tracking_errors(path, (0.30, 0.0, math.radians(5.0)))
    assert err['e_theta'] == pytest.approx(math.radians(5.0), abs=1e-3)


def test_rear_velocity_points_back_to_path():
    # On a straight path toward -x, a rear point left of the path (negative y)
    # must be commanded toward +y.
    ux, uy = rear_velocity_command(math.pi, 0.02, k_ct=1.0, v_ref=0.12)
    assert ux == pytest.approx(-0.12)
    assert uy == pytest.approx(0.02)
    ux, uy = rear_velocity_command(math.pi, -0.02, k_ct=1.0, v_ref=0.12)
    assert uy == pytest.approx(-0.02)


def test_rear_to_base_command_kinematics():
    assert rear_to_base_command(-0.12, 0.0, 0.0) == pytest.approx((-0.12, 0.0))
    v, w = rear_to_base_command(-0.12, 0.02, 0.0, cp_x=-0.40)
    assert v == pytest.approx(-0.12)
    assert w == pytest.approx(0.02 / -0.40)
    # Rotated robot: a world velocity along -x, robot yaw 90 deg.
    v, w = rear_to_base_command(-0.10, 0.0, math.pi / 2)
    assert v == pytest.approx(0.0, abs=1e-9)
    assert w == pytest.approx(0.10 / -0.40)


def test_reference_speed_slows_near_end():
    assert reference_speed(0.50) == pytest.approx(0.12)
    assert reference_speed(0.10) == pytest.approx(0.12)
    assert reference_speed(0.05) == pytest.approx(0.08)
    assert reference_speed(0.0) == pytest.approx(0.04)


def test_feasibility_cone_and_minimum_distance():
    assert is_feasible(0.25, 0.075)
    assert is_feasible(0.5, -0.15)
    assert not is_feasible(0.24, 0.0)
    assert not is_feasible(0.5, 0.151)
    assert not is_feasible(-0.5, 0.0)
    assert not is_feasible(0.5, 0.0, math.pi)
    assert not is_feasible(float("nan"), 0.0)


def test_rear_and_base_coordinates():
    assert rear_to_base(0.7, 0.1, 0.0) == pytest.approx((0.7, 0.1))
    x, y, yaw = 0.6, -0.1, 0.2
    rear = (x - 0.4 * math.cos(yaw) + 0.4, y - 0.4 * math.sin(yaw))
    assert rear_to_base(*rear, yaw) == pytest.approx((x, y))


def test_final_verification_is_strict_and_wraps_angles():
    target = (-0.4, 0.0, 0.0)
    assert final_tag_passes((-0.4, 0.0, 0.0), target)
    assert final_tag_passes((-0.418, 0.0, math.radians(2.9)), target)
    assert not final_tag_passes((-0.421, 0.0, 0.0), target)
    assert not final_tag_passes((-0.4, 0.0, math.radians(3.1)), target)
    assert final_tag_error((2.0, 0.0, 2.0 * math.pi), (2.0, 0.0, 0.0)) == pytest.approx(
        (0.0, 0.0)
    )
