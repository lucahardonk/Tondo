"""Coverage tests for the conservative Nav2 footprint, in base_footprint."""

import json
import math
from pathlib import Path

import yaml


CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'nav2_params.yaml'
PLATE_RADIUS = 0.25
PLATE_CENTRE = (-0.15, 0.0)
WHEEL_CENTRES = [(0.0, 0.205), (0.0, -0.205)]
WHEEL_HALF_WIDTH = 0.055 / 2
WHEEL_RADIUS = 0.11
MARGIN = 0.02


def _read_footprints():
    data = yaml.safe_load(CONFIG.read_text())
    sections = [
        data['local_costmap']['local_costmap']['ros__parameters'],
        data['global_costmap']['global_costmap']['ros__parameters'],
        data['behavior_server_global_costmap']['global_costmap']['ros__parameters'],
        data['behavior_server_local_costmap']['local_costmap']['ros__parameters'],
    ]
    return sections


def _distance(point, segment):
    px, py = point
    ax, ay = segment[0]
    bx, by = segment[1]
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _point_inside(point, polygon):
    x, y = point
    inside = False
    for first, second in zip(polygon, polygon[1:] + polygon[:1]):
        x1, y1 = first
        x2, y2 = second
        if (y1 > y) != (y2 > y):
            crossing_x = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < crossing_x:
                inside = not inside
    return inside


def _assert_shape(point, centre, polygon):
    # Sample all four edges and the interior of the expanded wheel rectangle.
    hx, hy = point
    for step in range(101):
        t = -1.0 + 2.0 * step / 100
        for x, y in ((t * hx, -hy), (t * hx, hy), (-hx, t * hy), (hx, t * hy)):
            sample = (centre[0] + x, centre[1] + y)
            assert _point_inside(sample, polygon), f'uncovered point: {sample}'
    for x_step in range(-10, 11):
        for y_step in range(-10, 11):
            sample = (centre[0] + x_step * hx / 10, centre[1] + y_step * hy / 10)
            assert _point_inside(sample, polygon), f'uncovered point: {sample}'


def test_all_four_costmaps_have_the_same_conservative_footprint():
    sections = _read_footprints()
    footprints = [json.loads(section['footprint']) for section in sections]
    assert all(len(footprint) >= 8 for footprint in footprints)
    assert all(footprint == footprints[0] for footprint in footprints)

    # The convex hull of a circumscribed 16-gon and the expanded wheels is
    # conservative; verify both shapes explicitly.
    polygon = footprints[0]
    for step in range(720):
        angle = 2 * math.pi * step / 720
        plate_point = (PLATE_CENTRE[0] + (PLATE_RADIUS + MARGIN) * math.cos(angle),
                       PLATE_CENTRE[1] + (PLATE_RADIUS + MARGIN) * math.sin(angle))
        assert _point_inside(plate_point, polygon), f'uncovered plate point: {plate_point}'
    _assert_shape((WHEEL_RADIUS + MARGIN, WHEEL_HALF_WIDTH + MARGIN), WHEEL_CENTRES[0], polygon)
    _assert_shape((WHEEL_RADIUS + MARGIN, WHEEL_HALF_WIDTH + MARGIN), WHEEL_CENTRES[1], polygon)


def test_no_extra_footprint_padding_is_configured():
    for section in _read_footprints():
        assert section['footprint_padding'] == 0.0
        assert section['robot_base_frame'] == 'base_footprint'
        assert 'robot_radius' not in section
