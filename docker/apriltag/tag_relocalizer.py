#!/usr/bin/env python3
"""AprilTag-based AMCL relocalizer for Tondo ("TF loop closure").

Idea: the wall AprilTag at the dock has a fixed, known pose in the map
(map -> dock_tag_ref, published by tondo_dock). When the camera sees the tag,
the robot pose in the map follows without AMCL:

    T_map_base = T_map_dock_tag_ref * inverse(T_base_footprint_dock_tag)

If that pose disagrees with AMCL (map -> base_footprint), or AMCL is uncertain,
and the robot is standing still, the node averages ~10 tag samples and publishes
/initialpose so AMCL recentres its particles on the tag-based pose.

Interfaces:
  /tondo_reloc/relocalize               std_srvs/Trigger  fix now, never drives
  /tondo_reloc/approach_and_relocalize  std_srvs/Trigger  may drive (see below)
  /tondo_reloc/status                   std_msgs/String   JSON at 1 Hz
  /tondo_reloc/estimated_pose           PoseWithCovarianceStamped, latest tag-based pose
Parameters (dock_tag.yaml section tag_relocalizer, overridable with ros2 param set):
  auto (true)           automatic fix without driving when the conditions hold
  auto_approach (false) automatic approach when the tag is too far (drives!)

Approach (only via approach_and_relocalize, or auto_approach=true):
  If the tag is visible but farther than max_fix_distance (up to approach_max_distance),
  first publish a coarse /initialpose from the far tag estimate (larger covariance),
  wait for AMCL to settle, then send a Nav2 NavigateToPose goal to a point
  approach_distance in front of the tag, facing it (goal computed from the fixed
  dock_tag_ref, so it is a correct map-frame goal once AMCL is roughly right).
  After Nav2 arrives, run the precise fix. Nav2 keeps its obstacle avoidance;
  L2 (/teleop/enable) or /tondo_reloc/cancel_approach stops it.
Safety:
  Never publishes cmd_vel. Skips automatic fixes while tondo_dock is not IDLE.
"""
import json
import math
import time

import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult

from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


from tag_pose import (  # shared with tondo_dock
    norm_angle, quat_to_mat, tf_to_mat, mat_mul, mat_inv, yaw_of, median, make_tag_ref,
)


DEFAULTS = {
    'auto': True,
    'auto_approach': False,
    'max_fix_distance': 1.8,        # m, base_footprint -> tag (docked ~1.51 m)
    'approach_max_distance': 2.5,   # m
    'approach_distance': 0.8,       # m in front of the tag
    'max_detection_age': 0.7,       # s
    'min_decision_margin': 30.0,
    'max_hamming': 1,
    'stationary_lin': 0.01,         # m/s
    'stationary_ang': 0.02,         # rad/s
    'stationary_time': 0.5,         # s
    'mismatch_dist': 0.10,          # m
    'mismatch_yaw_deg': 8.0,
    'sigma_xy_max': 0.30,           # m
    'sigma_yaw_max_deg': 15.0,
    'samples_target': 10,
    'collect_timeout': 8.0,         # s
    'fix_sigma_xy': 0.03,           # m
    'fix_sigma_yaw_deg': 3.0,
    'coarse_sigma_xy': 0.15,        # m
    'coarse_sigma_yaw_deg': 10.0,
    'cooldown': 15.0,               # s
    'fuse': True,                   # inverse-variance fusion of tag pose with AMCL instead of overwrite
    'fuse_min_sigma_xy': 0.02,      # m, floor of fused sigma so the tag keeps weight
    'fuse_min_sigma_yaw_deg': 2.0,
    'base_link_x_offset': 0.0,      # base_footprint -> base_link (Nav2 goal frame)
    'approach_timeout': 90.0,       # s
}


class TagRelocalizer(Node):
    def __init__(self):
        super().__init__('tag_relocalizer')
        self.declare_parameter('config_file', '/apriltag_cfg/dock_tag.yaml')
        cfg_path = self.get_parameter('config_file').value
        with open(cfg_path) as f:
            full = yaml.safe_load(f)
        ref = full['dock_tag_reference']
        rc = full.get('tag_relocalizer', {}) or {}

        self.tag_ref = make_tag_ref(ref['map_to_dock_tag']['translation'], ref['map_to_dock_tag']['rotation_xyzw'])
        bfd = ref['base_footprint_docked']
        self.dock_yaw = float(bfd['yaw'])
        self.tag_id = int(ref.get('tag_id', 0))

        for k, v in DEFAULTS.items():
            self.declare_parameter(k, rc.get(k, v))
        self.add_on_set_parameters_callback(self._on_params)

        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.status_pub = self.create_publisher(String, '/tondo_reloc/status', 10)
        self.est_pub = self.create_publisher(PoseWithCovarianceStamped, '/tondo_reloc/estimated_pose', 10)

        self.create_subscription(AprilTagDetectionArray, '/detections', self._det_cb, 10)
        amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, amcl_qos)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(String, '/tondo_dock/status', self._dock_cb, 10)
        self.create_subscription(Bool, '/teleop/enable', self._teleop_cb, 10)

        self.create_service(Trigger, '/tondo_reloc/relocalize', self._srv_reloc)
        self.create_service(Trigger, '/tondo_reloc/approach_and_relocalize', self._srv_approach)
        self.create_service(Trigger, '/tondo_reloc/cancel_approach', self._srv_cancel_approach)

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.nav_goal_handle = None

        # state
        self.state = 'IDLE'          # IDLE, COLLECTING, COOLDOWN, APPROACH_COARSE, APPROACH_NAV, APPROACH_SETTLE
        self.mode = None             # 'auto', 'manual', 'approach'
        self.samples = []
        self.collect_start = 0.0
        self.last_det = None         # dict of last accepted/seen detection info
        self.last_det_mono = 0.0
        self.last_det_stamp = None
        self.amcl_cov = None
        self.still_since = None
        self.moving = True
        self.dock_state = 'UNKNOWN'
        self.dock_status_mono = 0.0
        self.manual_enabled = False
        self.last_fix_mono = None
        self.last_fix_wall = None
        self.last_fix_result = 'none'
        self.cooldown_until = 0.0
        self.last_decision = ''
        self.approach_deadline = 0.0
        self.approach_phase_t = 0.0
        self.nav_result = None
        self._last_wait_log = 0.0

        self.create_timer(0.2, self._tick)
        self.create_timer(1.0, self._status_tick)
        p = self._p
        self.get_logger().info(
            f"tag_relocalizer ready: auto={p('auto')} auto_approach={p('auto_approach')} "
            f"max_fix_distance={p('max_fix_distance')} m, samples={p('samples_target')}, cooldown={p('cooldown')} s"
        )

    # ---------- helpers ----------
    def _p(self, name):
        return self.get_parameter(name).value

    def _on_params(self, params):
        for prm in params:
            if prm.name in ('auto', 'auto_approach'):
                self.get_logger().info(f'param {prm.name} -> {prm.value}')
        return SetParametersResult(successful=True)

    def _log_decision(self, text, level='info', throttle=0.0):
        if text == self.last_decision and throttle > 0.0:
            if time.monotonic() - self._last_wait_log < throttle:
                return
        self.last_decision = text
        self._last_wait_log = time.monotonic()
        getattr(self.get_logger(), level)(text)

    def _lookup(self, target, source):
        try:
            return tf_to_mat(self.buf.lookup_transform(target, source, Time()))
        except Exception:
            return None

    def _amcl_pose(self):
        tf = self._lookup('map', 'base_footprint')
        if tf is None:
            return None
        return tf[1][0], tf[1][1], yaw_of(tf[0])

    def _sigmas(self):
        if self.amcl_cov is None:
            return None, None
        c = self.amcl_cov
        return math.sqrt(max(0.0, c[0] + c[7])), math.degrees(math.sqrt(max(0.0, c[35])))

    def _tag_estimate(self):
        """Latest tag-based robot pose (x, y, yaw) in map, plus tag distance."""
        bt = self._lookup('base_footprint', 'dock_tag')
        if bt is None:
            return None
        est = mat_mul(self.tag_ref, mat_inv(bt))
        dist = math.hypot(bt[1][0], bt[1][1])
        return est[1][0], est[1][1], yaw_of(est[0]), dist

    def _tag_fresh(self):
        return self.last_det is not None and (time.monotonic() - self.last_det_mono) <= self._p('max_detection_age')

    def _stationary(self):
        return (not self.moving) and self.still_since is not None and \
            (time.monotonic() - self.still_since) >= self._p('stationary_time')

    def _dock_idle(self):
        # If dock status is stale (>5 s) assume idle: tondo_dock publishes at 1 Hz.
        if time.monotonic() - self.dock_status_mono > 5.0:
            return True
        return self.dock_state == 'IDLE'

    def _mismatch(self, est, amcl):
        if est is None or amcl is None:
            return None, None
        d = math.hypot(est[0] - amcl[0], est[1] - amcl[1])
        dy = abs(math.degrees(norm_angle(est[2] - amcl[2])))
        return d, dy

    def _needs_fix(self, d, dy, sxy, syaw):
        reasons = []
        if d is not None and d > self._p('mismatch_dist'):
            reasons.append(f'mismatch {d:.3f} m > {self._p("mismatch_dist")}')
        if dy is not None and dy > self._p('mismatch_yaw_deg'):
            reasons.append(f'mismatch yaw {dy:.1f} deg > {self._p("mismatch_yaw_deg")}')
        if sxy is not None and sxy > self._p('sigma_xy_max'):
            reasons.append(f'AMCL sigma_xy {sxy:.2f} m > {self._p("sigma_xy_max")}')
        if syaw is not None and syaw > self._p('sigma_yaw_max_deg'):
            reasons.append(f'AMCL sigma_yaw {syaw:.1f} deg > {self._p("sigma_yaw_max_deg")}')
        return reasons

    # ---------- callbacks ----------
    def _det_cb(self, msg):
        det = next((d for d in msg.detections if d.id == self.tag_id), None)
        if det is None:
            return
        now = time.monotonic()
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        info = {'hamming': int(det.hamming), 'margin': float(det.decision_margin), 'stamp': stamp}
        self.last_det = info
        self.last_det_mono = now
        if self.state != 'COLLECTING':
            return
        if stamp == self.last_det_stamp:
            return
        self.last_det_stamp = stamp
        if det.hamming > self._p('max_hamming') or det.decision_margin < self._p('min_decision_margin'):
            self.get_logger().info(f'sample rejected: hamming={det.hamming} margin={det.decision_margin:.1f}')
            return
        if not self._stationary():
            self.get_logger().info('sample skipped: robot moving')
            return
        est = self._tag_estimate()
        if est is None:
            return
        if est[3] > self._sample_max_dist:
            self.get_logger().info(f'sample rejected: tag distance {est[3]:.2f} m > {self._sample_max_dist}')
            return
        self.samples.append(est[:3])
        self.get_logger().info(
            f'sample {len(self.samples)}/{self._p("samples_target")}: tag pose '
            f'x={est[0]:.3f} y={est[1]:.3f} yaw={math.degrees(est[2]):.2f} deg dist={est[3]:.2f} m '
            f'margin={det.decision_margin:.0f}'
        )

    def _amcl_cb(self, msg):
        self.amcl_cov = list(msg.pose.covariance)

    def _odom_cb(self, msg):
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        lin = math.hypot(v.x, v.y)
        moving = lin > self._p('stationary_lin') or abs(w.z) > self._p('stationary_ang')
        now = time.monotonic()
        if moving:
            self.still_since = None
        elif self.moving or self.still_since is None:
            self.still_since = now
        self.moving = moving

    def _dock_cb(self, msg):
        try:
            self.dock_state = json.loads(msg.data).get('state', 'UNKNOWN')
            self.dock_status_mono = time.monotonic()
        except Exception:
            pass

    def _teleop_cb(self, msg):
        was = self.manual_enabled
        self.manual_enabled = bool(msg.data)
        if self.manual_enabled and not was and self.state.startswith('APPROACH'):
            self.get_logger().warn('L2 pressed: cancelling approach')
            self._cancel_approach('manual_override')

    # ---------- fixing ----------
    def _start_collect(self, mode, max_dist):
        self.state = 'COLLECTING'
        self.mode = mode
        self.samples = []
        self.collect_start = time.monotonic()
        self._sample_max_dist = max_dist
        self.last_det_stamp = None
        self.get_logger().info(f'[{mode}] collecting up to {self._p("samples_target")} tag samples (tag distance <= {max_dist} m)')

    def _robust_average(self, samples):
        xs = [s[0] for s in samples]
        ys = [s[1] for s in samples]
        mx, my = median(xs), median(ys)
        myaw = math.atan2(median([math.sin(s[2]) for s in samples]), median([math.cos(s[2]) for s in samples]))
        dev = [math.hypot(s[0] - mx, s[1] - my) for s in samples]
        mad = median(dev)
        thr = max(3.0 * 1.4826 * mad, 0.03)
        yaw_thr = math.radians(max(3.0 * 1.4826 * median([abs(math.degrees(norm_angle(s[2] - myaw))) for s in samples]), 4.0))
        keep = [s for s, dv in zip(samples, dev)
                if dv <= thr and abs(norm_angle(s[2] - myaw)) <= yaw_thr]
        if len(keep) < max(3, len(samples) // 2):
            keep = samples
        x = sum(s[0] for s in keep) / len(keep)
        y = sum(s[1] for s in keep) / len(keep)
        yaw = math.atan2(sum(math.sin(s[2]) for s in keep), sum(math.cos(s[2]) for s in keep))
        return x, y, yaw, len(keep), len(samples)

    def _publish_initialpose(self, x, y, yaw, sxy, syaw_deg):
        m = PoseWithCovarianceStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.pose.position.x = float(x)
        m.pose.pose.position.y = float(y)
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = sxy ** 2
        cov[7] = sxy ** 2
        cov[35] = math.radians(syaw_deg) ** 2
        m.pose.covariance = cov
        self.initpose_pub.publish(m)

    def _finish_collect(self):
        mode = self.mode
        if len(self.samples) < 3:
            self.last_fix_result = f'{mode}: failed, only {len(self.samples)} valid samples'
            self.get_logger().warn(self.last_fix_result)
            self._to_cooldown()
            return None
        x, y, yaw, kept, total = self._robust_average(self.samples)
        amcl = self._amcl_pose()
        before = ''
        if amcl:
            before = (f' (AMCL before: x={amcl[0]:.3f} y={amcl[1]:.3f} yaw={math.degrees(amcl[2]):.1f} deg, '
                      f'mismatch {math.hypot(x - amcl[0], y - amcl[1]):.3f} m / '
                      f'{abs(math.degrees(norm_angle(yaw - amcl[2]))):.1f} deg)')
        coarse = (mode == 'approach_coarse')
        sxy = self._p('coarse_sigma_xy') if coarse else self._p('fix_sigma_xy')
        syaw = self._p('coarse_sigma_yaw_deg') if coarse else self._p('fix_sigma_yaw_deg')
        sa_xy, sa_yaw = self._sigmas()
        if self._p('fuse') and not coarse and amcl and sa_xy is not None:
            sa_xy = max(sa_xy / math.sqrt(2.0), 1e-3)  # per-axis
            sa_yaw = max(sa_yaw, 0.1)
            wt, wa = 1.0 / sxy ** 2, 1.0 / sa_xy ** 2
            k = wt / (wt + wa)
            wty, way = 1.0 / syaw ** 2, 1.0 / sa_yaw ** 2
            ky = wty / (wty + way)
            x = amcl[0] + k * (x - amcl[0])
            y = amcl[1] + k * (y - amcl[1])
            yaw = norm_angle(amcl[2] + ky * norm_angle(yaw - amcl[2]))
            sxy = max(math.sqrt(1.0 / (wt + wa)), self._p('fuse_min_sigma_xy'))
            syaw = max(math.sqrt(1.0 / (wty + way)), self._p('fuse_min_sigma_yaw_deg'))
            before += f' [fused: tag weight {k:.2f} xy / {ky:.2f} yaw]'
        self._publish_initialpose(x, y, yaw, sxy, syaw)
        self.last_fix_mono = time.monotonic()
        self.last_fix_wall = time.strftime('%H:%M:%S')
        self.last_fix_result = (f'{mode}: /initialpose x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f} deg '
                                f'from {kept}/{total} samples{before}')
        self.get_logger().info('FIX ' + self.last_fix_result)
        return x, y, yaw

    def _to_cooldown(self):
        self.state = 'COOLDOWN'
        self.cooldown_until = time.monotonic() + self._p('cooldown')
        self.mode = None

    # ---------- approach ----------
    def _approach_goal(self):
        # Point approach_distance in front of the tag along the dock axis, facing the tag.
        tx, ty = self.tag_ref[1][0], self.tag_ref[1][1]
        d = self._p('approach_distance') + self._p('base_link_x_offset')  # Nav2 goal is base_link
        gx = tx - d * math.cos(self.dock_yaw)
        gy = ty - d * math.sin(self.dock_yaw)
        return gx, gy, self.dock_yaw

    def _send_nav_goal(self):
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('approach: Nav2 navigate_to_pose not available')
            self._cancel_approach('nav2_unavailable')
            return
        gx, gy, gyaw = self._approach_goal()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)
        self.get_logger().info(f'approach: sending Nav2 goal x={gx:.3f} y={gy:.3f} yaw={math.degrees(gyaw):.1f} deg')
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(self._nav_goal_response)
        self.state = 'APPROACH_NAV'
        self.nav_result = None
        self.approach_phase_t = time.monotonic()

    def _nav_goal_response(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().error('approach: Nav2 goal rejected')
            self._cancel_approach('goal_rejected')
            return
        self.nav_goal_handle = gh
        gh.get_result_async().add_done_callback(self._nav_done)

    def _nav_done(self, fut):
        status = fut.result().status  # 4 = SUCCEEDED
        self.nav_goal_handle = None
        if self.state != 'APPROACH_NAV':
            return
        if status == 4:
            self.get_logger().info('approach: Nav2 reached the point in front of the tag; settling')
            self.state = 'APPROACH_SETTLE'
            self.approach_phase_t = time.monotonic()
        else:
            self.get_logger().warn(f'approach: Nav2 finished with status {status}')
            self._cancel_approach(f'nav_status_{status}')

    def _cancel_approach(self, reason):
        if self.nav_goal_handle is not None:
            try:
                self.nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.nav_goal_handle = None
        self.last_fix_result = f'approach: aborted ({reason})'
        self._to_cooldown()

    def _start_approach(self, why):
        self.get_logger().info(f'[approach] start: {why}; coarse /initialpose from far tag first')
        self._start_collect('approach_coarse', self._p('approach_max_distance'))
        self.approach_deadline = time.monotonic() + self._p('approach_timeout')

    # ---------- services ----------
    def _check_ready_for_fix(self, max_dist):
        if self.state not in ('IDLE', 'COOLDOWN'):
            return f'busy: state {self.state}'
        if not self._dock_idle():
            return f'tondo_dock is {self.dock_state}, not IDLE'
        if not self._tag_fresh():
            return 'tag not visible'
        if not self._stationary():
            return 'robot not stationary'
        est = self._tag_estimate()
        if est is None:
            return 'no TF base_footprint -> dock_tag'
        if est[3] > max_dist:
            return f'tag too far: {est[3]:.2f} m > {max_dist} m'
        return None

    def _srv_reloc(self, req, resp):
        err = self._check_ready_for_fix(self._p('max_fix_distance'))
        if err:
            resp.success = False
            resp.message = f'relocalize refused: {err}'
            self.get_logger().warn(resp.message)
            return resp
        self._start_collect('manual', self._p('max_fix_distance'))
        resp.success = True
        resp.message = 'collecting tag samples; result on /tondo_reloc/status and in the node log'
        return resp

    def _srv_approach(self, req, resp):
        if self.state not in ('IDLE', 'COOLDOWN'):
            resp.success = False
            resp.message = f'busy: state {self.state}'
            return resp
        if not self._dock_idle():
            resp.success = False
            resp.message = f'tondo_dock is {self.dock_state}, not IDLE'
            return resp
        if not self._tag_fresh():
            resp.success = False
            resp.message = 'tag not visible'
            return resp
        est = self._tag_estimate()
        if est is None:
            resp.success = False
            resp.message = 'no TF base_footprint -> dock_tag'
            return resp
        if est[3] <= self._p('max_fix_distance'):
            err = self._check_ready_for_fix(self._p('max_fix_distance'))
            if err:
                resp.success = False
                resp.message = f'relocalize refused: {err}'
                return resp
            self._start_collect('manual', self._p('max_fix_distance'))
            resp.success = True
            resp.message = f'tag within {self._p("max_fix_distance")} m ({est[3]:.2f} m): fixing in place, no driving'
            return resp
        if est[3] > self._p('approach_max_distance'):
            resp.success = False
            resp.message = f'tag too far for approach: {est[3]:.2f} m > {self._p("approach_max_distance")} m'
            return resp
        self._start_approach(f'service, tag at {est[3]:.2f} m')
        resp.success = True
        resp.message = 'approach started: coarse fix, Nav2 to front of tag, precise fix (robot WILL move)'
        return resp

    def _srv_cancel_approach(self, req, resp):
        if self.state.startswith('APPROACH') or (self.state == 'COLLECTING' and self.mode == 'approach_coarse'):
            self._cancel_approach('cancel_service')
            resp.success = True
            resp.message = 'approach cancelled'
        else:
            resp.success = False
            resp.message = f'no approach active (state {self.state})'
        return resp

    # ---------- main loop ----------
    def _tick(self):
        now = time.monotonic()
        if self.state == 'COOLDOWN':
            if now >= self.cooldown_until:
                self.state = 'IDLE'
            return

        if self.state == 'COLLECTING':
            done = len(self.samples) >= self._p('samples_target')
            timeout = now - self.collect_start > self._p('collect_timeout')
            if not (done or timeout):
                return
            if timeout and not done:
                self.get_logger().warn(f'collection timeout with {len(self.samples)} samples')
            mode = self.mode
            res = self._finish_collect()
            if mode == 'approach_coarse':
                if res is None:
                    self._cancel_approach('coarse_fix_failed')
                    return
                self.state = 'APPROACH_COARSE'
                self.approach_phase_t = now
                return
            self._to_cooldown()
            return

        if self.state == 'APPROACH_COARSE':
            if now - self.approach_phase_t >= 3.0:   # let AMCL settle on the coarse pose
                self._send_nav_goal()
            return

        if self.state == 'APPROACH_NAV':
            if now > self.approach_deadline:
                self._cancel_approach('timeout')
            return

        if self.state == 'APPROACH_SETTLE':
            if now - self.approach_phase_t >= 1.5 and self._stationary():
                if self._tag_fresh():
                    self._start_collect('approach_final', self._p('max_fix_distance') + 0.3)
                else:
                    self.last_fix_result = 'approach: arrived but tag not visible'
                    self.get_logger().warn(self.last_fix_result)
                    self._to_cooldown()
            elif now - self.approach_phase_t > 10.0:
                self.last_fix_result = 'approach: arrived but robot not stationary'
                self._to_cooldown()
            return

        # IDLE: evaluate automatic behaviour
        if not self._p('auto'):
            return
        if not self._tag_fresh() or not self._dock_idle():
            return
        est = self._tag_estimate()
        amcl = self._amcl_pose()
        if est is None or amcl is None:
            return
        d, dy = self._mismatch(est, amcl)
        sxy, syaw = self._sigmas()
        reasons = self._needs_fix(d, dy, sxy, syaw)
        if not reasons:
            return
        why = '; '.join(reasons)
        if est[3] <= self._p('max_fix_distance'):
            if not self._stationary():
                self._log_decision(f'auto: fix needed ({why}) but robot moving; waiting', throttle=5.0)
                return
            self._log_decision(f'auto: fix needed ({why}); tag at {est[3]:.2f} m')
            self._start_collect('auto', self._p('max_fix_distance'))
        elif est[3] <= self._p('approach_max_distance') and self._p('auto_approach'):
            if self.manual_enabled:
                return
            self._log_decision(f'auto_approach: fix needed ({why}); tag at {est[3]:.2f} m')
            self._start_approach(f'auto, tag at {est[3]:.2f} m')
        else:
            self._log_decision(
                f'auto: fix needed ({why}) but tag at {est[3]:.2f} m > max_fix_distance '
                f'{self._p("max_fix_distance")} m (approach disabled)', throttle=10.0)

    def _status_tick(self):
        est = self._tag_estimate() if self._tag_fresh() else None
        amcl = self._amcl_pose()
        sxy, syaw = self._sigmas()
        d, dy = self._mismatch(est, amcl) if est else (None, None)
        payload = {
            'state': self.state,
            'auto': bool(self._p('auto')),
            'auto_approach': bool(self._p('auto_approach')),
            'dock_state': self.dock_state,
            'tag_visible': self._tag_fresh(),
            'tag_distance_m': round(est[3], 3) if est else None,
            'stationary': self._stationary(),
            'tag_pose_map': ({'x': round(est[0], 3), 'y': round(est[1], 3),
                              'yaw_deg': round(math.degrees(est[2]), 2)} if est else None),
            'amcl_pose_map': ({'x': round(amcl[0], 3), 'y': round(amcl[1], 3),
                               'yaw_deg': round(math.degrees(amcl[2]), 2)} if amcl else None),
            'mismatch_m': round(d, 3) if d is not None else None,
            'mismatch_yaw_deg': round(dy, 2) if dy is not None else None,
            'amcl_sigma_xy_m': round(sxy, 3) if sxy is not None else None,
            'amcl_sigma_yaw_deg': round(syaw, 2) if syaw is not None else None,
            'fix_needed': bool(self._needs_fix(d, dy, sxy, syaw)) if est else False,
            'samples': len(self.samples) if self.state == 'COLLECTING' else 0,
            'last_fix_time': self.last_fix_wall,
            'last_fix_age_s': round(time.monotonic() - self.last_fix_mono, 1) if self.last_fix_mono else None,
            'last_fix_result': self.last_fix_result,
        }
        m = String()
        m.data = json.dumps(payload)
        self.status_pub.publish(m)
        if est:
            e = PoseWithCovarianceStamped()
            e.header.stamp = self.get_clock().now().to_msg()
            e.header.frame_id = 'map'
            e.pose.pose.position.x = est[0]
            e.pose.pose.position.y = est[1]
            e.pose.pose.orientation.z = math.sin(est[2] / 2.0)
            e.pose.pose.orientation.w = math.cos(est[2] / 2.0)
            self.est_pub.publish(e)


def main():
    rclpy.init()
    node = TagRelocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
