"""Pure functions for Tondo reverse docking: spline line follower on the rear point.

All poses are planar (x, y, yaw). Path poses are expressed in the
base_rear_footprint_docked frame: the docked rear point is (0, 0) and the
docked robot heading is yaw = 0 (robot +x points away from the dock, so the
rear point travels toward -x while reversing).
"""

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


def hermite_spline(start, goal=(0.0, 0.0, 0.0), step=0.01, tangent_scale=0.5,
                   samples_per_step=20):
    """Cubic Hermite path of the rear point from start to goal, one point every step.

    start/goal: (x, y, yaw) with yaw = robot heading.
    The rear point moves backwards, so the path tangents point opposite to the
    robot heading: at the start along -(cos yaw, sin yaw), at the goal along
    -(cos goal_yaw, sin goal_yaw) (the dock axis). Tangent length is
    tangent_scale * straight distance between the endpoints.
    Returns a list of (x, y, travel_heading): travel_heading is the direction of
    motion of the rear point (robot heading + pi on a straight aligned path).
    An aligned start (y = 0, yaw = goal yaw) gives a straight line.
    """
    x0, y0, yaw0 = start
    x1, y1, yaw1 = goal
    dist = math.hypot(x1 - x0, y1 - y0)
    if dist < 1e-6:
        return [(x1, y1, normalize_angle(yaw1 + math.pi))]
    m = tangent_scale * dist
    m0 = (-m * math.cos(yaw0), -m * math.sin(yaw0))
    m1 = (-m * math.cos(yaw1), -m * math.sin(yaw1))

    def curve(t):
        t2, t3 = t * t, t * t * t
        h00 = 2 * t3 - 3 * t2 + 1
        h10 = t3 - 2 * t2 + t
        h01 = -2 * t3 + 3 * t2
        h11 = t3 - t2
        x = h00 * x0 + h10 * m0[0] + h01 * x1 + h11 * m1[0]
        y = h00 * y0 + h10 * m0[1] + h01 * y1 + h11 * m1[1]
        d00 = 6 * t2 - 6 * t
        d10 = 3 * t2 - 4 * t + 1
        d01 = -6 * t2 + 6 * t
        d11 = 3 * t2 - 2 * t
        dx = d00 * x0 + d10 * m0[0] + d01 * x1 + d11 * m1[0]
        dy = d00 * y0 + d10 * m0[1] + d01 * y1 + d11 * m1[1]
        return x, y, math.atan2(dy, dx)

    n = max(200, int(dist / step) * samples_per_step)
    dense = []
    s = 0.0
    prev = curve(0.0)
    dense.append((0.0, prev))
    for i in range(1, n + 1):
        cur = curve(i / n)
        s += math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        dense.append((s, cur))
        prev = cur
    total = dense[-1][0]
    count = max(1, int(math.floor(total / step + 1e-9)))
    targets = [k * step for k in range(count + 1)]
    if total - targets[-1] > 0.25 * step:
        targets.append(total)
    else:
        targets[-1] = total
    pts = []
    j = 0
    for st in targets:
        while j < len(dense) - 2 and dense[j + 1][0] < st:
            j += 1
        s_a, a = dense[j]
        s_b, b = dense[j + 1]
        f = 0.0 if s_b <= s_a else (st - s_a) / (s_b - s_a)
        f = max(0.0, min(1.0, f))
        dh = normalize_angle(b[2] - a[2])
        pts.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                    normalize_angle(a[2] + f * dh)))
    # Exact endpoints.
    pts[0] = (x0, y0, pts[0][2])
    pts[-1] = (x1, y1, pts[-1][2])
    return pts


def path_lengths(path):
    cum = [0.0]
    for a, b in zip(path, path[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return cum


def closest_point(path, x, y, start_index=0, cum=None):
    """Closest point on the polyline, searching only segments at/after start_index.

    Returns dict: index (segment start, >= start_index), x, y, travel (tangent
    heading), e_ct (signed cross-track, + when the point is left of the travel
    direction), dist_to_end (remaining arc length), s (arc length at projection).
    """
    if cum is None:
        cum = path_lengths(path)
    n_seg = len(path) - 1
    if n_seg < 1:
        px, py, th = path[0]
        return {'index': 0, 'x': px, 'y': py, 'travel': th,
                'e_ct': math.hypot(x - px, y - py), 'dist_to_end': 0.0, 's': 0.0}
    start_index = max(0, min(int(start_index), n_seg - 1))
    best = None
    for i in range(start_index, n_seg):
        ax, ay, _ = path[i]
        bx, by, _ = path[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 < 1e-12 else ((x - ax) * dx + (y - ay) * dy) / seg2
        t = max(0.0, min(1.0, t))
        px, py = ax + t * dx, ay + t * dy
        d2 = (x - px) ** 2 + (y - py) ** 2
        if best is None or d2 < best[0] - 1e-12:
            best = (d2, i, t, px, py)
    _, i, t, px, py = best
    ax, ay, ah = path[i]
    bx, by, bh = path[i + 1]
    travel = math.atan2(by - ay, bx - ax) if (bx != ax or by != ay) else ah
    e_ct = -math.sin(travel) * (x - px) + math.cos(travel) * (y - py)
    seg_len = cum[i + 1] - cum[i]
    s = cum[i] + t * seg_len
    return {'index': i, 'x': px, 'y': py, 'travel': travel, 'e_ct': e_ct,
            'dist_to_end': cum[-1] - s, 's': s}


def tracking_errors(path, rear, start_index=0, cum=None):
    """Cross-track and heading error of rear pose (x, y, yaw) against the path.

    e_theta = robot heading - desired robot heading, where the desired heading
    is the path travel direction + pi (rear point leads while reversing).
    """
    cp = closest_point(path, rear[0], rear[1], start_index, cum)
    cp['e_theta'] = normalize_angle(rear[2] - (cp['travel'] + math.pi))
    return cp


def reference_speed(dist_to_end, v_max=0.12, v_min=0.04, slow_dist=0.10):
    """Reverse speed magnitude: v_max, ramping linearly down to v_min in the last slow_dist."""
    if slow_dist <= 0.0:
        return v_max
    frac = max(0.0, min(1.0, dist_to_end / slow_dist))
    return v_min + (v_max - v_min) * frac


def rear_velocity_command(travel, e_ct, k_ct=1.5, v_ref=0.12, max_lat_ratio=1.0):
    """Desired rear-point velocity in the path frame: v_ref along the tangent plus
    -k_ct * e_ct along the left normal (toward the path). Returns (u_x, u_y)."""
    lat = -k_ct * e_ct
    lim = max_lat_ratio * v_ref
    lat = max(-lim, min(lim, lat))
    c, s = math.cos(travel), math.sin(travel)
    return v_ref * c - lat * s, v_ref * s + lat * c


def rear_to_base_command(u_x, u_y, yaw, cp_x=BASE_REAR_X):
    """Rotate a rear-point velocity (path frame) into base_link and convert to (v, w).

    Rear point at (cp_x, 0) in base_link: rear velocity = (v, w * cp_x),
    so v = u_x_base and w = u_y_base / cp_x.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    ub_x = c * u_x + s * u_y
    ub_y = -s * u_x + c * u_y
    return ub_x, ub_y / cp_x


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
