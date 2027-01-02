#!/usr/bin/env python3
"""Custom AprilTag-guided docking and undocking node for Tondo.

Responsibilities:
1. Publish static TFs:
   - map -> base_footprint_docked (fixed docked pose on the floor plane z=0)
   - map -> dock_tag_ref (fixed reference pose of the wall AprilTag)
2. Services:
   - /tondo_dock/dock   (std_srvs/Trigger): Phase A staging via Nav2 (skipped if
     already aligned in front of dock with tag visible) -> Phase B slow visual-servo
     reverse to base_footprint_docked.
   - /tondo_dock/undock (std_srvs/Trigger): Straight forward undock (~0.60 m) with a
     firm initial push to break both magnetic charge latches cleanly.
   - /tondo_dock/cancel (std_srvs/Trigger): Abort active dock/undock and stop.
3. Status topic:
   - /tondo_dock/status (std_msgs/String, JSON at 1 Hz): current state, tag visibility,
     robot offset vs base_footprint_docked, and computed staging goal.
4. Pose source (dockv3, 2027-01-01):
   - The robot pose comes from the full tag-based pose
     T_map_base = T_map_dock_tag_ref * inverse(T_base_footprint_dock_tag)
     (shared module tag_pose.py, same computation as tag_relocalizer), including
     yaw. AMCL yaw is no longer used to rotate the tag offset.
   - Tag samples are filtered (median of the last 15; yaw + tag center, propagated with odom,
     outliers vs the odom prediction rejected). Between detections the pose is
     propagated with odom deltas ("odom-propagated"). AMCL is used only when no
     usable tag pose exists (tag lost > 2.5 s or farther than 1.8 m).
   - Before Phase A, if the tag is visible and /tondo_reloc/status reports a large
     mismatch, /tondo_reloc/relocalize is called and Phase A starts after the fix.
5. Safety:
   - Publishes cmd_vel ONLY to /cmd_vel/nav (twist_mux nav input) and NEVER while IDLE.
   - Subscribes to /teleop/enable: any L2 deadman press immediately aborts & stops.
"""
import json
import math
import os
import sys
import time
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dock_control import (final_tag_error, final_tag_passes, hermite_spline,
                          is_feasible, path_lengths, rear_to_base,
                          rear_to_base_command, rear_velocity_command,
                          reference_speed, tracking_errors)
from tag_pose import TagPoseFilter, make_tag_ref, pose_in_dock_frame, tag_based_pose, propagate_with_odom  # noqa: E402

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from std_msgs.msg import Bool, Float32MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TondoDockNode(Node):
    def __init__(self):
        super().__init__('tondo_dock')

        self.declare_parameter('config_file', '/apriltag_cfg/dock_tag.yaml')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_footprint_frame', 'base_footprint')
        self.declare_parameter('docked_frame', 'base_footprint_docked')
        self.declare_parameter('tag_frame', 'dock_tag')
        self.declare_parameter('tag_ref_frame', 'dock_tag_ref')
        self.declare_parameter('tag_id', 0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel/nav')
        self.declare_parameter('base_link_x_offset', 0.0)  # base_footprint -> base_link x

        # Docking parameters
        self.declare_parameter('staging_distance', 0.70)
        self.declare_parameter('approach_v_max', 0.12)
        self.declare_parameter('approach_v_min', 0.02)
        self.declare_parameter('approach_w_max', 0.60)
        self.declare_parameter('approach_w_min', 0.10)  # below this the wheels barely move
        self.declare_parameter('final_align_x', 0.06)
        self.declare_parameter('control_point_x', -0.40)  # rear edge centre, from base_footprint
        self.declare_parameter('stall_time_s', 1.5)
        self.declare_parameter('stall_grace_s', 2.5)  # no stall check right after start
        self.declare_parameter('stall_min_move', 0.004)  # m in stall_time_s
        self.declare_parameter('stall_min_rot', 0.01)  # rad in stall_time_s
        self.declare_parameter('contact_x', 0.08)  # stall closer than this = docked by contact
        # Spline line follower on base_rear_footprint
        self.declare_parameter('approach_k_ct', 1.0)  # 1/s, rear lateral correction per metre of cross-track error
        self.declare_parameter('path_step', 0.01)  # m between spline points
        self.declare_parameter('path_tangent_scale', 0.5)  # Hermite tangent length / start-goal distance
        self.declare_parameter('max_cross_track', 0.10)  # m, abort if the rear point is farther than this from the plan
        self.declare_parameter('slow_dist', 0.20)  # m, slow down from v_max to v_min over the last part of the plan
        self.declare_parameter('path_end_tol', 0.01)  # m, stop when this close to the end of the plan
        self.declare_parameter('approach_w_accel', 1.0)  # rad/s^2, slew limit on the commanded angular speed
        self.declare_parameter('stop_x_tol', 0.02)
        self.declare_parameter('stop_x_hard', 0.01)
        self.declare_parameter('stop_y_tol', 0.02)
        self.declare_parameter('stop_yaw_tol', 0.052)  # ~3 deg
        self.declare_parameter('tag_lost_abort_s', 2.5)  # after this the tag pose is dropped -> AMCL
        self.declare_parameter('odom_hold_s', 60.0)  # keep last tag pose propagated with wheel odom this long
        self.declare_parameter('amcl_max_sigma_xy', 0.10)  # m, AMCL good enough to dock without tag
        self.declare_parameter('amcl_max_sigma_yaw_deg', 6.0)
        self.declare_parameter('tag_wait_at_staging_s', 3.5)
        self.declare_parameter('wait_tag_timeout_s', 1.5)  # s after Nav2 staging to wait for a fresh tag detection
        self.declare_parameter('staging_timeout_s', 60.0)
        self.declare_parameter('approach_timeout_s', 45.0)

        # Undocking parameters
        self.declare_parameter('undock_distance', 0.60)
        self.declare_parameter('undock_push_dist', 0.15)
        self.declare_parameter('undock_push_vel', 0.18)
        self.declare_parameter('undock_cruise_vel', 0.14)
        self.declare_parameter('undock_timeout_s', 15.0)

        cfg_path = self.get_parameter('config_file').value
        with open(cfg_path, 'r') as f:
            cfg = yaml.safe_load(f)['dock_tag_reference']

        bfd = cfg['base_footprint_docked']
        self.dock_x, self.dock_y, self.dock_z = [float(v) for v in bfd['translation']]
        self.dock_yaw = float(bfd['yaw'])
        self.dock_q = [float(v) for v in bfd['rotation_xyzw']]

        tag_ref = cfg['map_to_dock_tag']
        self.tag_ref_t = [float(v) for v in tag_ref['translation']]
        self.tag_ref_q = [float(v) for v in tag_ref['rotation_xyzw']]
        self.tag_ref = make_tag_ref(self.tag_ref_t, self.tag_ref_q)

        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.bf_frame = self.get_parameter('base_footprint_frame').value
        self.docked_frame = self.get_parameter('docked_frame').value
        self.tag_frame = self.get_parameter('tag_frame').value
        self.tag_ref_frame = self.get_parameter('tag_ref_frame').value
        self.tag_id = int(self.get_parameter('tag_id').value)
        self.base_link_x_offset = float(self.get_parameter('base_link_x_offset').value)

        self.staging_dist = float(self.get_parameter('staging_distance').value)
        self.v_max = float(self.get_parameter('approach_v_max').value)
        self.v_min = float(self.get_parameter('approach_v_min').value)
        self.w_max = float(self.get_parameter('approach_w_max').value)
        self.k_ct = float(self.get_parameter('approach_k_ct').value)
        self.path_step = float(self.get_parameter('path_step').value)
        self.path_tangent_scale = float(self.get_parameter('path_tangent_scale').value)
        self.max_cross_track = float(self.get_parameter('max_cross_track').value)
        self.slow_dist = float(self.get_parameter('slow_dist').value)
        self.path_end_tol = float(self.get_parameter('path_end_tol').value)
        self._plan = []  # planned rear path (x, y, robot heading) in base_rear_footprint_docked
        self._plan_cum = []
        self._plan_index = 0
        self._plan_count = 0
        self.w_accel = float(self.get_parameter('approach_w_accel').value)
        self._prev_w = 0.0
        self.w_min = float(self.get_parameter('approach_w_min').value)
        self.final_align_x = float(self.get_parameter('final_align_x').value)
        self.cp_x = float(self.get_parameter('control_point_x').value)
        self.stall_time = float(self.get_parameter('stall_time_s').value)
        self.stall_grace = float(self.get_parameter('stall_grace_s').value)
        self.stall_min_move = float(self.get_parameter('stall_min_move').value)
        self.stall_min_rot = float(self.get_parameter('stall_min_rot').value)
        self.contact_x = float(self.get_parameter('contact_x').value)
        self._stall_ref = None
        self.stop_x_tol = float(self.get_parameter('stop_x_tol').value)
        self.stop_x_hard = float(self.get_parameter('stop_x_hard').value)
        self.stop_y_tol = float(self.get_parameter('stop_y_tol').value)
        self.stop_yaw_tol = float(self.get_parameter('stop_yaw_tol').value)
        self.tag_lost_abort_s = float(self.get_parameter('tag_lost_abort_s').value)
        self.odom_hold_s = float(self.get_parameter('odom_hold_s').value)
        self.amcl_max_sxy = float(self.get_parameter('amcl_max_sigma_xy').value)
        self.amcl_max_syaw = math.radians(float(self.get_parameter('amcl_max_sigma_yaw_deg').value))
        self.amcl_sigma = None  # (sigma_xy, sigma_yaw)
        from geometry_msgs.msg import PoseWithCovarianceStamped as _PWCS
        self.create_subscription(_PWCS, '/amcl_pose', self._amcl_cb, 10)
        self.tag_wait_staging_s = float(self.get_parameter('tag_wait_at_staging_s').value)
        self.wait_tag_timeout_s = float(self.get_parameter('wait_tag_timeout_s').value)
        self.staging_timeout_s = float(self.get_parameter('staging_timeout_s').value)
        self.approach_timeout_s = float(self.get_parameter('approach_timeout_s').value)

        self.undock_dist = float(self.get_parameter('undock_distance').value)
        self.undock_push_dist = float(self.get_parameter('undock_push_dist').value)
        self.undock_push_vel = float(self.get_parameter('undock_push_vel').value)
        self.undock_cruise_vel = float(self.get_parameter('undock_cruise_vel').value)
        self.undock_timeout_s = float(self.get_parameter('undock_timeout_s').value)

        # Static TFs
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_tfs()

        # TF buffer & listener
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

        # Publishers & subscribers
        self.cmd_pub = self.create_publisher(Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.status_pub = self.create_publisher(String, '/tondo_dock/status', 10)
        self.create_subscription(AprilTagDetectionArray, '/detections', self._det_cb, 10)
        self.create_subscription(Bool, '/teleop/enable', self._teleop_cb, 10)
        self.create_subscription(String, '/tondo_reloc/status', self._reloc_status_cb, 10)
        self.reloc_client = self.create_client(Trigger, '/tondo_reloc/relocalize')

        # Nav2 NavigateToPose action client
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._nav_goal_handle = None

        # Services
        self.log_pub = self.create_publisher(String, '/tondo_dock/log', 50)
        self._cbg = ReentrantCallbackGroup()
        ActionServer(self, DockRobot, '/tondo_dock/dock_robot', execute_callback=self._act_dock,
                     cancel_callback=lambda gh: CancelResponse.ACCEPT, callback_group=self._cbg)
        ActionServer(self, UndockRobot, '/tondo_dock/undock_robot', execute_callback=self._act_undock,
                     cancel_callback=lambda gh: CancelResponse.ACCEPT, callback_group=self._cbg)
        self.create_service(Trigger, '/tondo_dock/dock', self._srv_dock)
        self.create_service(Trigger, '/tondo_dock/undock', self._srv_undock)
        self.create_service(Trigger, '/tondo_dock/cancel', self._srv_cancel)

        # Runtime state
        self.state = 'IDLE'
        self.state_enter_t = time.monotonic()
        self.last_result = 'ready'
        self.last_tag_seen_t = 0.0
        self.last_bf_to_tag = None  # kept for compatibility (unused since dockv3)
        self.tag_filter = TagPoseFilter(window=15, tag_xy=self.tag_ref_t[:2])
        self.last_tag_dist = None
        self.last_det_stamp = None
        self.reloc_status = None
        self.reloc_status_t = 0.0
        self.reloc_future = None
        self.reloc_requested_t = 0.0
        self.reloc_done_t = 0.0
        self.max_tag_distance = 2.3  # m; after a 0.6 m undock the tag is at ~2.0 m (docked 1.39 m)
        self.tag_fresh_s = 0.8
        self.manual_enabled = False
        self.undock_start_odom = None  # (x, y, yaw)
        self._log_tick = 0

        # Timers: 20 Hz control loop (no-op when IDLE), 1 Hz status publisher
        self.create_timer(0.05, self._control_loop)
        self.create_timer(1.0, self._status_tick)
        # Trajectories for RViz (frames published by this node):
        #   /tondo_dock/path/rear_actual     base_rear_footprint in base_rear_footprint_docked
        #   /tondo_dock/path/base_actual     base_footprint in base_footprint_docked
        #   /tondo_dock/path/rear_planned    spline planned from base_rear_footprint to the docked rear point
        #   /tondo_dock/tracking             [e_ct, e_theta, v, w, index, length]
        self.path_rear_pub = self.create_publisher(Path, '/tondo_dock/path/rear_actual', 1)
        self.path_base_pub = self.create_publisher(Path, '/tondo_dock/path/base_actual', 1)
        self.path_plan_pub = self.create_publisher(Path, '/tondo_dock/path/rear_planned', 1)
        self.tracking_pub = self.create_publisher(Float32MultiArray, '/tondo_dock/tracking', 10)
        self._path_rear = []
        self._path_base = []
        self.create_timer(0.2, self._path_tick)

        sx, sy, syaw = self._staging_goal_base_link()
        self._log(
            f'tondo_dock ready: base_footprint_docked=({self.dock_x:.4f}, {self.dock_y:.4f}, '
            f'yaw={math.degrees(self.dock_yaw):.2f}deg), '
            f'staging(base_link)=({sx:.3f}, {sy:.3f}, yaw={math.degrees(syaw):.2f}deg), '
            f'cmd_vel={self.get_parameter("cmd_vel_topic").value}'
        )

    def _log(self, text):
        self.get_logger().info(text)
        if getattr(self, 'log_pub', None) is not None:
            m = String(); m.data = text; self.log_pub.publish(m)

    def _publish_static_tfs(self):
        now = self.get_clock().now().to_msg()
        t1 = TransformStamped()
        t1.header.stamp = now
        t1.header.frame_id = self.map_frame
        t1.child_frame_id = self.docked_frame
        t1.transform.translation.x = self.dock_x
        t1.transform.translation.y = self.dock_y
        t1.transform.translation.z = self.dock_z
        t1.transform.rotation.x = self.dock_q[0]
        t1.transform.rotation.y = self.dock_q[1]
        t1.transform.rotation.z = self.dock_q[2]
        t1.transform.rotation.w = self.dock_q[3]

        t2 = TransformStamped()
        t2.header.stamp = now
        t2.header.frame_id = self.map_frame
        t2.child_frame_id = self.tag_ref_frame
        t2.transform.translation.x = self.tag_ref_t[0]
        t2.transform.translation.y = self.tag_ref_t[1]
        t2.transform.translation.z = self.tag_ref_t[2]
        t2.transform.rotation.x = self.tag_ref_q[0]
        t2.transform.rotation.y = self.tag_ref_q[1]
        t2.transform.rotation.z = self.tag_ref_q[2]
        t2.transform.rotation.w = self.tag_ref_q[3]

        # Control point: centre of the rear edge (the part that enters the dock).
        t4 = TransformStamped()
        t4.header.stamp = now
        # rear edge centre in the dock, child of the docked footprint (renamed 2027-01-01)
        t4.header.frame_id = self.docked_frame
        t4.child_frame_id = 'base_rear_footprint_docked'
        t4.transform.translation.x = self.cp_x
        t4.transform.rotation.w = 1.0
        # base_rear removed 2027-01-01: the URDF now publishes base_footprint -> base_rear_footprint (x -0.40)
        self.static_broadcaster.sendTransform([t1, t2, t4])

    def _staging_goal_base_link(self):
        # Nav2 navigates base_link, which is base_link_x_offset ahead of base_footprint.
        d = self.staging_dist + self.base_link_x_offset
        gx = self.dock_x + d * math.cos(self.dock_yaw)
        gy = self.dock_y + d * math.sin(self.dock_yaw)
        return gx, gy, self.dock_yaw

    def _det_cb(self, msg: AprilTagDetectionArray):
        det = next((d for d in msg.detections if d.id == self.tag_id), None)
        if det is None:
            return
        stamp_key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp_key == self.last_det_stamp:
            return
        self.last_det_stamp = stamp_key
        if det.hamming > 1 or det.decision_margin < 30.0:
            return
        est = tag_based_pose(self.buf, self.tag_ref, self.bf_frame, self.tag_frame,
                             Time.from_msg(msg.header.stamp))
        if est is None:
            return
        x, y, yaw, dist = est
        self.last_tag_seen_t = time.monotonic()
        self.last_tag_dist = dist
        if dist > self.max_tag_distance:
            return
        odom = self._get_odom_bf_pose()
        accepted = self.tag_filter.add((x, y, yaw), odom, now=time.monotonic())
        if accepted:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            # A detection captured before the robot stopped cannot verify docking.
            if self.state == 'FINAL_VERIFY':
                stopped = getattr(self, 'final_stopped_wall', 0.0)
                if stamp == 0.0 or stamp >= stopped:
                    self.last_dock_tag_pose = (x, y, yaw)
                    self.last_dock_tag_received = time.monotonic()
        if not accepted:
            self._log(
                f'tag sample rejected as outlier: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}deg'
            )

    def _reloc_status_cb(self, msg: String):
        try:
            self.reloc_status = json.loads(msg.data)
            self.reloc_status_t = time.monotonic()
        except Exception:
            pass

    def _teleop_cb(self, msg: Bool):
        was = self.manual_enabled
        self.manual_enabled = bool(msg.data)
        if self.manual_enabled and not was and self.state != 'IDLE':
            self.get_logger().warn('Manual deadman L2 pressed: aborting active dock/undock')
            self._abort('manual_override')

    def _amcl_cb(self, msg):
        c = msg.pose.covariance
        self.amcl_sigma = (math.sqrt(max(c[0], c[7], 0.0)), math.sqrt(max(c[35], 0.0)))

    def _amcl_confident(self):
        if self.amcl_sigma is None:
            return False
        return self.amcl_sigma[0] <= self.amcl_max_sxy and self.amcl_sigma[1] <= self.amcl_max_syaw

    def _amcl_sigma_str(self):
        if self.amcl_sigma is None:
            return 'amcl sigma n/a'
        return f'amcl sigma {self.amcl_sigma[0]*100:.1f}cm/{math.degrees(self.amcl_sigma[1]):.1f}deg'

    def _get_amcl_bf_pose(self):
        try:
            tf = self.buf.lookup_transform(self.map_frame, self.bf_frame, Time())
            return (
                tf.transform.translation.x,
                tf.transform.translation.y,
                yaw_from_quat(tf.transform.rotation),
            )
        except Exception:
            return None

    def _get_odom_bf_pose(self):
        try:
            tf = self.buf.lookup_transform(self.odom_frame, self.bf_frame, Time())
            return (
                tf.transform.translation.x,
                tf.transform.translation.y,
                yaw_from_quat(tf.transform.rotation),
            )
        except Exception:
            return None

    def _compute_robot_vs_dock(self):
        """Return (x_err, y_err, yaw_err, source, tag_age) in base_footprint_docked frame.

        source: 'tag' (fresh filtered tag pose), 'odom-propagated' (last filtered tag
        pose moved forward with odom, tag seen <= tag_lost_abort_s ago), or 'amcl'.
        """
        now = time.monotonic()
        tag_age = (now - self.last_tag_seen_t) if self.last_tag_seen_t > 0.0 else 999.0
        pose = None
        source = 'amcl'
        if self.tag_filter.samples and tag_age <= self.odom_hold_s:
            pose = self.tag_filter.estimate(self._get_odom_bf_pose())
            if pose is not None:
                source = 'tag' if tag_age <= self.tag_fresh_s else 'odom-propagated'
        if pose is None:
            pose = self._get_amcl_bf_pose()
            source = 'amcl'
            if pose is None:
                return None
        # While following the planned arc: tag frozen, pose = anchor (averaged tag pose
        # at plan time, robot standing) propagated with wheel odometry only.
        odom_now = self._get_odom_bf_pose()
        anchor = getattr(self, 'anchor', None)
        if self.state == 'APPROACHING' and anchor is not None and odom_now is not None:
            pose = propagate_with_odom(anchor[0], anchor[1], odom_now)
            source = 'odom-track'
        else:
            self._last_raw = (pose, odom_now)
        x_err, y_err, yaw_err = self._rel_rear_vs_docked(pose)
        return x_err, y_err, yaw_err, source, tag_age

    @staticmethod
    def _q_yaw(a):
        return (0.0, 0.0, math.sin(a / 2.0), math.cos(a / 2.0))

    @staticmethod
    def _q_mul(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz)

    def _q_rot(self, q, v):
        qc = (-q[0], -q[1], -q[2], q[3])
        r = self._q_mul(self._q_mul(q, (v[0], v[1], v[2], 0.0)), qc)
        return r[0], r[1], r[2]

    def _rel_rear_vs_docked(self, pose):
        """T_rel = inv(T_map_base_rear_footprint_docked) * T_map_base_rear_footprint (quaternions).
        Aligned  <=>  T_rel == identity: translation 0, q_rel = (0, 0, 0, 1)."""
        q_r = self._q_yaw(pose[2])
        q_d = self._q_yaw(self.dock_yaw)
        o_r = self._q_rot(q_r, (self.cp_x, 0.0, 0.0))
        o_d = self._q_rot(q_d, (self.cp_x, 0.0, 0.0))
        p_r = (pose[0] + o_r[0], pose[1] + o_r[1], 0.0)
        p_d = (self.dock_x + o_d[0], self.dock_y + o_d[1], 0.0)
        q_dc = (-q_d[0], -q_d[1], -q_d[2], q_d[3])
        t = self._q_rot(q_dc, (p_r[0] - p_d[0], p_r[1] - p_d[1], 0.0))
        q_rel = self._q_mul(q_dc, q_r)
        if q_rel[3] < 0.0:
            q_rel = tuple(-c for c in q_rel)
        self.q_rel = q_rel
        yaw = 2.0 * math.atan2(q_rel[2], q_rel[3])
        return t[0], t[1], yaw

    def _can_skip_staging(self, err):
        if err is None:
            return False
        x_err, y_err, yaw_err, source, tag_age = err
        if source == 'amcl' and not self._amcl_confident():
            return False
        x, y, yaw = self._rear_to_base_error(err)
        return x <= 2.5 and is_feasible(x, y, yaw) and abs(yaw) <= 0.35

    def _rear_to_base_error(self, err):
        base_x, base_y = rear_to_base(err[0], err[1], err[2])
        return base_x, base_y, err[2]

    def _begin_approach(self, reason: str):
        err = self._compute_robot_vs_dock()
        if err is None:
            self._abort('tf_unavailable before approach')
            return False
        x, y, yaw = self._rear_to_base_error(err)
        feasible = is_feasible(x, y, yaw)
        self.get_logger().debug(
            f'feasibility base_footprint x={x:.3f} y={y:.3f} '
            f'yaw={math.degrees(yaw):.1f}deg feasible={feasible}'
        )
        if not feasible:
            self._abort(
                f'infeasible approach: base_footprint x={x:.3f}m, y={y:.3f}m, '
                f'yaw={math.degrees(yaw):.1f}deg '
                '(required x >= 0.25m and |y| <= 0.3*x)'
            )
            return False
        if err[3] != 'tag':
            self._abort('no dock tag in view: cannot plan path')
            return False
        self._final_rear = None
        self._set_state('APPROACHING', reason)
        self._plan_rear_path((err[0], err[1], err[2]), 'approach start, tag in view')
        return True

    def _start_final_verification(self, reason: str):
        self._publish_stop()
        self._set_state('FINAL_VERIFY', reason)
        self.final_stopped_wall = self.get_clock().now().nanoseconds * 1e-9

    def _publish_stop(self):
        self.cmd_pub.publish(Twist())

    def _publish_tracking(self, e_ct, e_theta, v, w):
        msg = Float32MultiArray()
        msg.data = [float(e_ct), float(e_theta), float(v), float(w),
                    float(self._plan_index), float(max(0, len(self._plan) - 1))]
        self.tracking_pub.publish(msg)

    def _cancel_nav_goal(self):
        if self._nav_goal_handle is not None:
            try:
                self._nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._nav_goal_handle = None

    def _set_state(self, new_state: str, reason: str = ''):
        self._prev_w = 0.0
        old = self.state
        if old == 'IDLE' and new_state != 'IDLE':
            self._path_rear = []
            self._path_base = []
            self._plan = []
            self._plan_cum = []
            self._plan_index = 0
        self.state = new_state
        self._stall_ref = None
        self.last_dock_tag_pose = None
        self.last_dock_tag_received = 0.0
        self.state_enter_t = time.monotonic()
        self._log_tick = 0
        if reason:
            self.last_result = reason
        self._log(f'state: {old} -> {new_state}' + (f' ({reason})' if reason else ''))

    def _pose_stamped(self, frame, x, y, yaw, stamp):
        ps = PoseStamped()
        ps.header.frame_id = frame
        ps.header.stamp = stamp
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        return ps

    def _publish_path(self, pub, frame, pts, stamp):
        msg = Path()
        msg.header.frame_id = frame
        msg.header.stamp = stamp
        msg.poses = [self._pose_stamped(frame, x, y, a, stamp) for x, y, a in pts]
        pub.publish(msg)

    def _plan_rear_path(self, rear, reason: str):
        """Plan the rear spline from the current rear pose to (0, 0, 0). Caller checked the tag is fresh."""
        self._plan = hermite_spline(
            (rear[0], rear[1], rear[2]), (0.0, 0.0, 0.0),
            step=self.path_step, tangent_scale=self.path_tangent_scale,
        )
        # Store robot heading (travel direction + pi) so RViz arrows show the robot orientation.
        self._plan = [(x, y, normalize_angle(a + math.pi)) for x, y, a in self._plan]
        self._plan_cum = path_lengths(self._plan)
        self._plan_index = 0
        self._plan_count += 1
        self._publish_path(self.path_plan_pub, 'base_rear_footprint_docked', self._plan,
                           self.get_clock().now().to_msg())
        self._log(
            f'rear path planned ({reason}): start rear x={rear[0]:.3f}m y={rear[1]:.3f}m '
            f'yaw={math.degrees(rear[2]):.1f}deg, {len(self._plan)} points, '
            f'length={self._plan_cum[-1]:.3f}m'
        )

    def _plan_for_tracking(self):
        cached = getattr(self, '_plan_travel', None)
        if cached is None or cached[0] is not self._plan:
            travel = [(x, y, normalize_angle(h + math.pi)) for x, y, h in self._plan]
            self._plan_travel = (self._plan, travel)
        return self._plan_travel[1]

    def _path_tick(self):
        stamp = self.get_clock().now().to_msg()
        if self.state != 'IDLE':
            try:
                err = self._compute_robot_vs_dock()
            except Exception:
                err = None
            if err is not None:
                rx, ry, ryaw = err[0], err[1], err[2]
                bx, by, byaw = self._rear_to_base_error(err)
                self._path_rear.append((rx, ry, ryaw))
                self._path_base.append((bx, by, byaw))
                self._path_rear = self._path_rear[-1500:]
                self._path_base = self._path_base[-1500:]
        # IDLE: no TF lookup and no planning, only republish the stored paths.
        self._publish_path(self.path_rear_pub, 'base_rear_footprint_docked', self._path_rear, stamp)
        self._publish_path(self.path_base_pub, self.docked_frame, self._path_base, stamp)
        self._publish_path(self.path_plan_pub, 'base_rear_footprint_docked', self._plan, stamp)

    def _abort(self, reason: str):
        self._cancel_nav_goal()
        if self.state in ('APPROACHING', 'UNDOCKING', 'WAIT_TAG', 'FINAL_VERIFY'):
            self._publish_stop()
        self._set_state('IDLE', f'aborted: {reason}')

    def _finish(self, reason: str):
        self._cancel_nav_goal()
        self._publish_stop()
        self._set_state('IDLE', f'done: {reason}')

    def _act_dock(self, goal_handle):
        return _run_action(self, goal_handle, self._srv_dock, DockRobot, True)

    def _act_undock(self, goal_handle):
        return _run_action(self, goal_handle, self._srv_undock, UndockRobot, False)

    # --- Services ---
    def _srv_dock(self, req, resp):
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'Busy in state {self.state}; call /tondo_dock/cancel first'
            return resp
        if self.manual_enabled:
            resp.success = False
            resp.message = 'Manual deadman L2 is held; release it first'
            return resp

        err = self._compute_robot_vs_dock()
        if err is None:
            resp.success = False
            resp.message = 'TF map->base_footprint unavailable'
            return resp

        x_err, y_err, yaw_err, source, tag_age = err
        if final_tag_passes((x_err, y_err, yaw_err)) and source == 'tag':
            self._start_final_verification('near dock at request; verify with tag')
            resp.success = True
            resp.message = 'Near dock: verifying position against a fresh tag measurement'
            return resp

        if self._can_skip_staging(err):
            ok = self._begin_approach('feasible start, skipping staging')
            resp.success = ok
            resp.message = (
                'Starting reverse approach directly' if ok else self.last_result
            )
            return resp

        reloc_reason = self._reloc_needed_before_staging()
        if reloc_reason is not None:
            self.reloc_future = self.reloc_client.call_async(Trigger.Request())
            self.reloc_requested_t = time.monotonic()
            self.reloc_done_t = 0.0
            self._set_state('PRE_RELOC', f'relocalizing AMCL before staging ({reloc_reason})')
            resp.success = True
            resp.message = (
                f'Tag visible but AMCL disagrees ({reloc_reason}); relocalizing from the tag first, '
                f'then Phase A staging starts automatically'
            )
            return resp

        ok, msg = self._start_staging()
        resp.success = ok
        resp.message = msg
        return resp

    def _reloc_needed_before_staging(self):
        """Reason string if AMCL should be corrected from the tag before Nav2 staging, else None."""
        now = time.monotonic()
        tag_age = (now - self.last_tag_seen_t) if self.last_tag_seen_t > 0.0 else 999.0
        if tag_age > 1.0 or not self.tag_filter.samples:
            return None
        if self.last_tag_dist is None or self.last_tag_dist > self.max_tag_distance:
            return None
        rs = self.reloc_status
        if rs is None or now - self.reloc_status_t > 3.0 or not rs.get('fix_needed'):
            return None
        if not self.reloc_client.service_is_ready():
            self.get_logger().warn('relocalizer reports mismatch but /tondo_reloc/relocalize is unavailable')
            return None
        return (f"mismatch {rs.get('mismatch_m')} m / {rs.get('mismatch_yaw_deg')} deg, "
                f"sigma {rs.get('amcl_sigma_xy_m')} m / {rs.get('amcl_sigma_yaw_deg')} deg")

    def _start_staging(self):
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            if self.state != 'IDLE':
                self._set_state('IDLE', 'aborted: nav2 unavailable')
            return False, 'Nav2 /navigate_to_pose action server not available'

        gx, gy, gyaw = self._staging_goal_base_link()
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        self._set_state('STAGING', f'navigating to staging ({gx:.3f}, {gy:.3f}, {math.degrees(gyaw):.1f}deg)')
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(self._on_nav_goal_response)
        return True, (
            f'Phase A started: NavigateToPose to staging ({gx:.3f}, {gy:.3f}, '
            f'yaw={math.degrees(gyaw):.1f}deg facing tag)'
        )

    def _on_nav_goal_response(self, fut):
        if self.state != 'STAGING':
            return
        try:
            gh = fut.result()
        except Exception as ex:
            self._abort(f'nav2 send_goal exception: {ex}')
            return
        if not gh.accepted:
            self._abort('nav2 staging goal rejected')
            return
        self._nav_goal_handle = gh
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(self._on_nav_result)

    def _on_nav_result(self, fut):
        self._nav_goal_handle = None
        if self.state != 'STAGING':
            return
        try:
            status = fut.result().status
        except Exception as ex:
            self._abort(f'nav2 result exception: {ex}')
            return
        # action_msgs/GoalStatus: SUCCEEDED == 4
        if status == 4:
            self._set_state('WAIT_TAG', 'staging reached; waiting for AprilTag lock')
        else:
            self._abort(f'nav2 staging failed (status={status})')

    def _srv_undock(self, req, resp):
        if self.state != 'IDLE':
            resp.success = False
            resp.message = f'Busy in state {self.state}; call /tondo_dock/cancel first'
            return resp
        if self.manual_enabled:
            resp.success = False
            resp.message = 'Manual deadman L2 is held; release it first'
            return resp

        odom = self._get_odom_bf_pose()
        if odom is None:
            resp.success = False
            resp.message = 'TF odom->base_footprint unavailable'
            return resp

        self.undock_start_odom = odom
        self._set_state('UNDOCKING', f'driving straight forward {self.undock_dist:.2f}m')
        resp.success = True
        resp.message = (
            f'Undock started: straight forward {self.undock_dist:.2f}m '
            f'(firm push {self.undock_push_vel:.2f}m/s for {self.undock_push_dist:.2f}m)'
        )
        return resp

    def _srv_cancel(self, req, resp):
        if self.state == 'IDLE':
            resp.success = True
            resp.message = 'Already IDLE'
            return resp
        self._abort('cancelled_by_user')
        resp.success = True
        resp.message = 'Cancelled active dock/undock and stopped'
        return resp

    # --- Control loop (20 Hz) ---
    def _control_loop(self):
        if self.state == 'IDLE':
            return

        elapsed = time.monotonic() - self.state_enter_t

        if self.state == 'PRE_RELOC':
            now = time.monotonic()
            if self.reloc_done_t == 0.0 and self.reloc_future is not None and self.reloc_future.done():
                try:
                    r = self.reloc_future.result()
                    self._log(f'PRE_RELOC: relocalize response: success={r.success} {r.message}')
                except Exception as ex:
                    self.get_logger().warn(f'PRE_RELOC: relocalize call failed: {ex}')
                self.reloc_done_t = now
            # The service returns when collection starts; the fix lands ~3 s later.
            if self.reloc_done_t > 0.0 and now - self.reloc_done_t >= 5.0:
                rs = self.reloc_status or {}
                self._log(
                    f"PRE_RELOC: done, relocalizer last result: {rs.get('last_fix_result')}; "
                    f"mismatch now {rs.get('mismatch_m')} m / {rs.get('mismatch_yaw_deg')} deg"
                )
                ok, msg = self._start_staging()
                if not ok:
                    self.get_logger().error(msg)
                return
            if elapsed > 15.0:
                self.get_logger().warn('PRE_RELOC: timeout waiting for relocalizer; continuing with staging')
                ok, msg = self._start_staging()
                if not ok:
                    self.get_logger().error(msg)
            return

        if self.state == 'STAGING':
            if elapsed > self.staging_timeout_s:
                self._abort('staging_timeout')
            return

        if self.state == 'WAIT_TAG':
            # After Nav2 staging, allow a short time for a fresh tag detection. The path is
            # planned only from that detection; a direct dock without a fresh tag aborts at once.
            err = self._compute_robot_vs_dock()
            if err is not None and err[3] == 'tag':
                self._begin_approach(f'tag locked (x={err[0]:.3f}m, y={err[1]:.3f}m, yaw={math.degrees(err[2]):.1f}deg)')
                return
            if elapsed >= self.wait_tag_timeout_s:
                self._abort('no dock tag in view: cannot plan path')
            return

        if self.state == 'APPROACHING':
            if elapsed > self.approach_timeout_s:
                self._abort('approach_timeout')
                return

            err = self._compute_robot_vs_dock()
            if err is None:
                self._abort('tf_unavailable')
                return
            x_err, y_err, yaw_err, source, tag_age = err
            if source == 'amcl' and not self._amcl_confident():
                self._abort(f'tag lost {tag_age:.1f}s and AMCL not confident ({self._amcl_sigma_str()})')
                return
            if x_err < -0.05:
                self._abort(f'overshoot_x={x_err:.3f}m')
                return
            if abs(y_err) > 0.60 or abs(yaw_err) > 1.0:
                self._abort(f'deviation_y={y_err:.3f}m_yaw={math.degrees(yaw_err):.1f}deg')
                return

            if not self._plan:
                self._abort('no planned rear path')
                return

            # Errors of the current rear pose against the fixed plan made at approach start.
            track = tracking_errors(
                self._plan_for_tracking(), (x_err, y_err, yaw_err),
                self._plan_index, self._plan_cum,
            )
            self._plan_index = track['index']
            e_ct = track['e_ct']
            e_theta = track['e_theta']
            dist_to_end = track['dist_to_end']

            if abs(e_ct) > self.max_cross_track:
                self._publish_tracking(e_ct, e_theta, 0.0, 0.0)
                self._abort(f'cross_track={e_ct*100:.1f}cm > {self.max_cross_track*100:.0f}cm')
                return

            if dist_to_end <= self.path_end_tol or x_err <= 0.005:
                self._publish_tracking(e_ct, e_theta, 0.0, 0.0)
                self._final_rear = (x_err, y_err, yaw_err)
                self._start_final_verification('approach finished; verify with odom-propagated pose')
                return

            v_ref = reference_speed(dist_to_end, self.v_max, self.v_min, self.slow_dist)
            u_x, u_y = rear_velocity_command(track['travel'], e_ct, self.k_ct, v_ref)
            v, omega = rear_to_base_command(u_x, u_y, yaw_err, self.cp_x)
            v = clamp(v, -self.v_max, -self.v_min)
            omega = clamp(omega, -self.w_max, self.w_max)
            # Smooth the steering: limit how fast the angular speed can change.
            dw = self.w_accel * 0.05
            omega = clamp(omega, self._prev_w - dw, self._prev_w + dw)
            self._prev_w = omega
            self._publish_tracking(e_ct, e_theta, v, omega)

            # Stall detection: stop if commanded motion does not move the robot.
            odom = self._get_odom_bf_pose()
            now_s = time.monotonic()
            if odom is not None:
                ref = self._stall_ref
                if ref is None:
                    self._stall_ref = (now_s, odom)
                else:
                    moved = math.hypot(odom[0] - ref[1][0], odom[1] - ref[1][1])
                    rot = abs(normalize_angle(odom[2] - ref[1][2]))
                    if moved > self.stall_min_move or rot > self.stall_min_rot:
                        self._stall_ref = (now_s, odom)
                    elif now_s - ref[0] > self.stall_time and elapsed > self.stall_grace:
                        self._stall_ref = None
                        if 0.0 <= x_err <= self.contact_x:
                            self._final_rear = (x_err, y_err, yaw_err)
                            self._start_final_verification(
                                'stall near dock; verify contact with odom-propagated pose'
                            )
                        else:
                            self._abort(
                                f'stalled (x={x_err*100:.1f}cm, y={y_err*100:.1f}cm, '
                                f'yaw={math.degrees(yaw_err):.1f}deg)'
                            )
                        return

            tw = Twist()
            tw.linear.x = float(v)
            tw.angular.z = float(omega)
            self.cmd_pub.publish(tw)

            self.get_logger().debug(
                f'[APPROACHING {source}] rear_x={x_err:.3f} rear_y={y_err:.3f} '
                f'yaw={math.degrees(yaw_err):.1f}deg v={v:.3f} w={omega:.3f} '
                f'tag_age={tag_age:.2f}s'
            )
            self._log_tick += 1
            if self._log_tick % 10 == 1:
                self._log(
                    f'[APPROACHING {source}] rear_x={x_err*100:.1f}cm '
                    f'rear_y={y_err*100:.1f}cm yaw={math.degrees(yaw_err):.1f}deg '
                    f'e_ct={e_ct*100:.1f}cm e_th={math.degrees(e_theta):.1f}deg '
                    f'| v={v:.3f} w={omega:.3f} tag_age={tag_age:.2f}s'
                )
            return

        if self.state == 'FINAL_VERIFY':
            self._publish_stop()
            if elapsed < 0.3:
                return
            if getattr(self, '_final_rear', None) is not None:
                rear = self._final_rear
                self._final_rear = None
                position_error, angle_error = final_tag_error(rear)
                detail = (
                    f'final check (tag+odom pose): x={rear[0]*100:.1f}cm y={rear[1]*100:.1f}cm '
                    f'position={position_error*100:.1f}cm, yaw={math.degrees(angle_error):.1f}deg'
                )
                self._log(detail)
                if final_tag_passes(rear):
                    self._finish(f'docked ({detail})')
                else:
                    self._abort(f'{detail}; outside tolerance; no retry')
                return
            fresh = (
                getattr(self, 'last_dock_tag_pose', None) is not None
                and self.last_dock_tag_received >= self.state_enter_t + 0.3
                and time.monotonic() - self.last_dock_tag_received <= 0.5
            )
            if not fresh:
                if elapsed > 5.0:
                    self._abort('no fresh tag measurement for final verification (5 s); no retry')
                return

            rear = self._rel_rear_vs_docked(self.last_dock_tag_pose)
            position_error, angle_error = final_tag_error(rear)
            detail = (
                f'final tag check: position={position_error*100:.1f}cm, '
                f'yaw={math.degrees(angle_error):.1f}deg, attempt=1'
            )
            self._log(detail)
            if final_tag_passes(rear):
                self._finish(f'docked ({detail})')
            else:
                self._abort(f'{detail}; outside tolerance; no retry')
            return

        if self.state == 'UNDOCKING':
            if elapsed > self.undock_timeout_s:
                self._abort('undock_timeout')
                return
            odom = self._get_odom_bf_pose()
            if odom is None or self.undock_start_odom is None:
                self._abort('odom_unavailable')
                return
            x0, y0, yaw0 = self.undock_start_odom
            x, y, yaw = odom
            # Forward progress along initial heading
            prog = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
            rem = self.undock_dist - prog
            if rem <= 0.015:
                self._finish(f'undocked ({prog:.3f}m forward)')
                return
            if prog < self.undock_push_dist:
                v = self.undock_push_vel
            else:
                v = clamp(0.45 * rem, 0.06, self.undock_cruise_vel)
            yaw_err = normalize_angle(yaw - yaw0)
            omega = clamp(-1.8 * yaw_err, -0.35, 0.35)
            tw = Twist()
            tw.linear.x = float(v)
            tw.angular.z = float(omega)
            self.cmd_pub.publish(tw)

            self._log_tick += 1
            if self._log_tick % 10 == 1:
                self._log(
                    f'[UNDOCKING] prog={prog:.3f}/{self.undock_dist:.2f}m yaw_err={math.degrees(yaw_err):.1f}deg v={v:.2f} w={omega:.2f}'
                )

    def _status_tick(self):
        err = self._compute_robot_vs_dock()
        gx, gy, gyaw = self._staging_goal_base_link()
        payload = {
            'state': self.state,
            'last_result': self.last_result,
            'manual_enabled': self.manual_enabled,
            'staging_goal_base_link_map': {
                'x': round(gx, 4),
                'y': round(gy, 4),
                'yaw_deg': round(math.degrees(gyaw), 2),
            },
        }
        if err is not None:
            x_err, y_err, yaw_err, source, tag_age = err
            payload['pose_source'] = source
            payload['tag_visible'] = (tag_age <= 1.0)
            payload['tag_age_s'] = round(tag_age, 2) if tag_age < 900 else None
            payload['tag_distance_m'] = round(self.last_tag_dist, 3) if self.last_tag_dist is not None else None
            payload['tag_samples_rejected'] = self.tag_filter.rejected_total
            payload['offset_vs_dock'] = {
                'x_m': round(x_err, 4),
                'y_m': round(y_err, 4),
                'yaw_deg': round(math.degrees(yaw_err), 2),
            }
            payload['skip_staging_ready'] = self._can_skip_staging(err)
        else:
            payload['offset_vs_dock'] = None

        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)


_FB_STATE = {'STAGING': 1, 'WAIT_TAG': 2, 'APPROACHING': 3}


def _run_action(node, goal_handle, start_fn, action_cls, is_dock):
    resp = start_fn(Trigger.Request(), Trigger.Response())
    result = action_cls.Result()
    node._log(f'[action] {"dock" if is_dock else "undock"} goal: {resp.message}')
    if not resp.success:
        goal_handle.abort()
        result.success = False
        if hasattr(result, 'error_msg'):
            result.error_msg = str(resp.message)
        return result
    if node.state == 'IDLE':  # e.g. already docked
        goal_handle.succeed(); result.success = True; return result
    t0 = time.monotonic()
    while rclpy.ok() and node.state != 'IDLE':
        if goal_handle.is_cancel_requested:
            node._abort('cancelled via action')
            goal_handle.canceled(); result.success = False; return result
        if is_dock:
            fb = DockRobot.Feedback()
            fb.state = _FB_STATE.get(node.state, 0)
            fb.docking_time = Duration(seconds=time.monotonic() - t0).to_msg()
            goal_handle.publish_feedback(fb)
        time.sleep(0.25)
    ok = str(node.last_result).startswith('done')
    node._log(f'[action] result: {node.last_result}')
    result.success = ok
    if hasattr(result, "error_msg"):
        result.error_msg = str(node.last_result)
    (goal_handle.succeed if ok else goal_handle.abort)()
    return result


def main():
    rclpy.init()
    node = TondoDockNode()
    try:
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node.state != 'IDLE':
            node._publish_stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
