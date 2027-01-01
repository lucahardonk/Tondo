"""Shared AprilTag pose math for tondo_dock and tag_relocalizer.

Tag-based robot pose in the map, independent of AMCL:

    T_map_base = T_map_dock_tag_ref * inverse(T_base_footprint_dock_tag)

using the full 3D tag orientation (camera -> dock_tag TF chain).
"""
import math


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_mat(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def tf_to_mat(tf):
    t = tf.transform.translation
    q = tf.transform.rotation
    return quat_to_mat((q.x, q.y, q.z, q.w)), [t.x, t.y, t.z]


def mat_mul(A, B):
    RA, tA = A
    RB, tB = B
    R = [[sum(RA[i][k] * RB[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    t = [tA[i] + sum(RA[i][k] * tB[k] for k in range(3)) for i in range(3)]
    return R, t


def mat_inv(A):
    R, t = A
    RT = [[R[j][i] for j in range(3)] for i in range(3)]
    return RT, [-sum(RT[i][k] * t[k] for k in range(3)) for i in range(3)]


def yaw_of(R):
    return math.atan2(R[1][0], R[0][0])


def median(vals):
    s = sorted(vals)
    n = len(s)
    if n == 0:
        return 0.0
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def make_tag_ref(translation, rotation_xyzw):
    return quat_to_mat([float(v) for v in rotation_xyzw]), [float(v) for v in translation]


def tag_based_pose(buf, tag_ref, bf_frame='base_footprint', tag_frame='dock_tag', stamp=None):
    """Return (x, y, yaw, tag_distance) of base_footprint in map from the live tag, or None.

    stamp: rclpy Time of the detection (falls back to latest TF).
    """
    from rclpy.time import Time
    tf = None
    if stamp is not None:
        try:
            from rclpy.duration import Duration
            tf = buf.lookup_transform(bf_frame, tag_frame, stamp, Duration(seconds=0.1))
        except Exception:
            tf = None
    if tf is None:
        try:
            tf = buf.lookup_transform(bf_frame, tag_frame, Time())
        except Exception:
            return None
    bt = tf_to_mat(tf)
    est = mat_mul(tag_ref, mat_inv(bt))
    dist = math.hypot(bt[1][0], bt[1][1])
    return est[1][0], est[1][1], yaw_of(est[0]), dist


def pose_in_dock_frame(x, y, yaw, dock_x, dock_y, dock_yaw):
    """Robot pose relative to base_footprint_docked: (x_err, y_err, yaw_err)."""
    dx = x - dock_x
    dy = y - dock_y
    cd, sd = math.cos(dock_yaw), math.sin(dock_yaw)
    return dx * cd + dy * sd, -dx * sd + dy * cd, norm_angle(yaw - dock_yaw)


def propagate_with_odom(pose, odom_then, odom_now):
    """Move a map pose (x, y, yaw) from 'then' to 'now' using the odom motion in between.

    odom_* are (x, y, yaw) of base_footprint in odom.
    """
    x, y, yaw = pose
    x0, y0, yaw0 = odom_then
    x1, y1, yaw1 = odom_now
    dxw, dyw = x1 - x0, y1 - y0
    c0, s0 = math.cos(yaw0), math.sin(yaw0)
    dxb = c0 * dxw + s0 * dyw
    dyb = -s0 * dxw + c0 * dyw
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * dxb - s * dyb, y + s * dxb + c * dyb, norm_angle(yaw + norm_angle(yaw1 - yaw0))


class TagPoseFilter:
    """Robust tag-based map pose, propagated with odometry.

    The 5 cm tag gives a stable center position but a noisy orientation at
    1-1.5 m. A few degrees of orientation error move the reconstructed robot
    pose by many centimeters. Samples are kept with their odom pose and all
    are propagated to 'now'. The median yaw over a longer window is combined
    with the median tag-center observation to get the robot position.
    """

    def __init__(self, window=15, gate_xy=0.60, gate_yaw_deg=40.0, max_consecutive_rejects=10,
                 tag_xy=None):
        self.window = window
        self.gate_xy = gate_xy
        self.gate_yaw = math.radians(gate_yaw_deg)
        self.max_rejects = max_consecutive_rejects
        self.tag_xy = tuple(tag_xy) if tag_xy is not None else None
        self.samples = []  # list of (pose, odom)
        self.rejects = 0
        self.rejected_total = 0
        self.last_time = None

    def reset(self):
        self.samples = []
        self.rejects = 0
        self.last_time = None

    def estimate(self, odom_now):
        if not self.samples:
            return None
        pts = []
        for pose, odom in self.samples:
            pts.append(propagate_with_odom(pose, odom, odom_now) if (odom and odom_now) else pose)
        center = math.atan2(sum(math.sin(p[2]) for p in pts), sum(math.cos(p[2]) for p in pts))
        dev = sorted(norm_angle(p[2] - center) for p in pts)
        yaw = norm_angle(center + median(dev))
        if self.tag_xy is None:
            return median([p[0] for p in pts]), median([p[1] for p in pts]), yaw
        tx, ty = self.tag_xy
        bx, by = [], []
        for x, y, a in pts:
            dx, dy = tx - x, ty - y
            c, s = math.cos(a), math.sin(a)
            bx.append(c * dx + s * dy)
            by.append(-s * dx + c * dy)
        mx, my = median(bx), median(by)
        c, s = math.cos(yaw), math.sin(yaw)
        return tx - (c * mx - s * my), ty - (s * mx + c * my), yaw

    def add(self, pose, odom, now=None):
        """Add a sample. Returns True if accepted."""
        if now is not None:
            if self.last_time is not None and now - self.last_time > 2.5:
                self.reset()
            self.last_time = now
        est = self.estimate(odom)
        if est is not None:
            d = math.hypot(pose[0] - est[0], pose[1] - est[1])
            dy = abs(norm_angle(pose[2] - est[2]))
            if d > self.gate_xy or dy > self.gate_yaw:
                self.rejects += 1
                self.rejected_total += 1
                if self.rejects < self.max_rejects:
                    return False
                self.samples = []
        self.rejects = 0
        self.samples.append((tuple(pose), tuple(odom) if odom else None))
        if len(self.samples) > self.window:
            self.samples.pop(0)
        return True
