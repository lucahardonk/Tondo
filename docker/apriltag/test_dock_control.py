import itertools
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dock_control import (control_command, final_tag_error, final_tag_passes,
                          is_feasible, rear_to_base)


@pytest.mark.parametrize(
    "initial",
    [
        (x, ys * x, yaw)
        for x, ys, yaw in itertools.product(
            (0.3, 0.5, 0.7, 1.0), (-0.3, 0.0, 0.3), (-0.1, 0.0, 0.1)
        )
    ],
)
def test_reverse_controller_converges(initial):
    x, y, yaw = initial
    assert is_feasible(x, y, yaw)
    for _ in range(1000):
        rear_x = x - 0.4 * math.cos(yaw) + 0.4
        rear_y = y - 0.4 * math.sin(yaw)
        if rear_x <= 0.005:
            break
        v, w = control_command(*rear_to_base(rear_x, rear_y, yaw), yaw)
        assert -0.12 <= v <= -0.04
        assert abs(w) <= 0.6
        x += v * math.cos(yaw) * 0.05
        y += v * math.sin(yaw) * 0.05
        yaw = math.atan2(
            math.sin(yaw + w * 0.05), math.cos(yaw + w * 0.05)
        )
    assert final_tag_passes((rear_x, rear_y, yaw)), final_tag_error(
        (rear_x, rear_y, yaw)
    )


def test_lateral_correction_signs():
    assert control_command(0.7, 0.1, 0.0)[1] > 0.0
    assert control_command(0.7, -0.1, 0.0)[1] < 0.0
    assert control_command(0.7, 0.0, 0.0) == pytest.approx((-0.12, 0.0))
    assert control_command(0.7, 0.0, 0.2)[1] < 0.0


def test_saturation_preserves_minimum_reverse_speed():
    v, w = control_command(0.25, 0.075, -0.8)
    assert v == pytest.approx(-0.04)
    assert w == pytest.approx(0.6)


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
