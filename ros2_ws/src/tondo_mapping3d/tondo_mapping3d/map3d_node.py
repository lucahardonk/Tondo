"""Nodo map3d: accumulo di nuvole di punti durante uno sweep di tilt.

Il nodo e' inattivo finche' non parte uno sweep (action ``/map3d/sweep`` o
trigger ``/map3d``). Durante lo sweep la macchina a stati decide i comandi
di tilt; le nuvole sono decodificate, filtrate per distanza, trasformate
nella mappa via TF2 e accumulate con downsampling a voxel.

Sicurezza: un feedback di tilt NaN e' interpretato come stato L2 (nessun
comando di tilt viene inviato); teleoperazione, movimento, odometria
assente o feedback scaduto abortiscono lo sweep.
"""

from __future__ import annotations

import math
import threading
from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener

from tondo_mapping3d_interfaces.action import Map3dSweep
from tondo_mapping3d_interfaces.srv import Map3dFile

from .cloud import (
    CloudData,
    decode_pointcloud2,
    encode_pointcloud2,
    transform_cloud,
    voxel_downsample,
)
from .sweep import STATE_STABLE, SweepConfig, SweepStateMachine
from .storage import load_map, save_map

_TF_TIMEOUT_SEC = 0.5
_TICK_PERIOD_SEC = 0.1


def _empty_cloud() -> CloudData:
    return CloudData(xyz=np.empty((0, 3), dtype=np.float32),
                     rgb=np.empty((0, 3), dtype=np.uint8))


def _transform_to_matrix(tf_msg) -> np.ndarray:
    t = tf_msg.transform
    r = t.rotation
    q = np.array([r.x, r.y, r.z, r.w], dtype=np.float64)
    q = q / np.linalg.norm(q)
    x, y, z, w = q
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return matrix


class Map3dNode(Node):
    """Gestisce sweep, accumulo, salvataggio e pubblicazione della mappa."""

    def __init__(self) -> None:
        super().__init__('map3d')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('input_topic', '/kinect/depth/points')
        self.declare_parameter('tilt_state_topic', '/kinect/tilt/state')
        self.declare_parameter('tilt_cmd_topic', '/kinect/tilt/cmd')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('teleop_enable_topic', '/teleop/enable')
        self.declare_parameter('data_directory', '/maps/mapping3d')
        self.declare_parameter('voxel_size', 0.05)
        self.declare_parameter('point_stride', 8)
        self.declare_parameter('max_points', 300000)
        self.declare_parameter('min_range', 0.5)
        self.declare_parameter('max_range', 4.0)
        self.declare_parameter('sweep_tilt_angles_deg', [-20.0, -10.0, 0.0, 10.0, 20.0])
        self.declare_parameter('settle_timeout_sec', 8.0)
        self.declare_parameter('stable_duration_sec', 0.6)
        self.declare_parameter('tilt_tolerance_deg', 0.5)
        self.declare_parameter('feedback_timeout_sec', 1.0)
        self.declare_parameter('max_frames_per_angle', 3)
        self.declare_parameter('odom_timeout_sec', 2.0)

        self._map_frame = self.get_parameter('map_frame').value
        self._data_directory = self.get_parameter('data_directory').value
        self._voxel_size = float(self.get_parameter('voxel_size').value)
        self._point_stride = int(self.get_parameter('point_stride').value)
        self._max_points = int(self.get_parameter('max_points').value)
        self._min_range = float(self.get_parameter('min_range').value)
        self._max_range = float(self.get_parameter('max_range').value)
        self._default_angles = list(self.get_parameter('sweep_tilt_angles_deg').value)
        self._default_max_frames = int(self.get_parameter('max_frames_per_angle').value)

        config = SweepConfig(
            settle_timeout=float(self.get_parameter('settle_timeout_sec').value),
            stable_duration=float(self.get_parameter('stable_duration_sec').value),
            tilt_tolerance_deg=float(self.get_parameter('tilt_tolerance_deg').value),
            feedback_timeout=float(self.get_parameter('feedback_timeout_sec').value),
            max_frames_per_angle=self._default_max_frames,
            odom_timeout=float(self.get_parameter('odom_timeout_sec').value),
        )
        self._sm = SweepStateMachine(config)

        self._lock = threading.RLock()
        self._accumulated: CloudData = _empty_cloud()
        self._latest_cloud: Optional[Tuple[float, PointCloud2]] = None
        self._site_name = 'site'
        self._l2 = False
        self._current_goal = None
        self._sweep_done = threading.Event()
        self._last_result: Optional[Map3dSweep.Result] = None

        tilt_pub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._tilt_cmd_pub = self.create_publisher(
            Float32, self.get_parameter('tilt_cmd_topic').value, tilt_pub_qos)
        cloud_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._cloud_pub = self.create_publisher(
            PointCloud2, '/map3d/cloud', cloud_qos)

        self.create_subscription(
            PointCloud2, self.get_parameter('input_topic').value,
            self._on_points, qos_profile_sensor_data)
        self.create_subscription(
            Float32, self.get_parameter('tilt_state_topic').value,
            self._on_tilt_state, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self._on_odom, 10)
        self.create_subscription(
            Bool, self.get_parameter('teleop_enable_topic').value,
            self._on_teleop, 10)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_service(Trigger, '/map3d', self._on_trigger)
        self.create_service(Map3dFile, '/map3d/save', self._on_save)
        self.create_service(Map3dFile, '/map3d/load', self._on_load)
        self.create_service(Map3dFile, '/map3d/reset', self._on_reset)

        self._action_server = ActionServer(
            self, Map3dSweep, '/map3d/sweep',
            execute_callback=self._execute_sweep,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback)

        self.create_timer(_TICK_PERIOD_SEC, self._on_timer)
        self.get_logger().info(
            f'map3d pronto: directory {self._data_directory}, '
            f'angoli {self._default_angles}')

    # ---------------------------------------------------------- utilita'
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_tilt(self, angle_deg: float) -> None:
        if self._l2:
            return
        msg = Float32()
        msg.data = float(angle_deg)
        self._tilt_cmd_pub.publish(msg)

    def _publish_cloud(self, cloud: CloudData) -> None:
        payload = encode_pointcloud2(
            cloud, frame_id=self._map_frame,
            stamp_sec=int(self._now()), stamp_nanosec=0)
        msg = PointCloud2()
        msg.header.stamp.sec = payload['stamp_sec']
        msg.header.stamp.nanosec = payload['stamp_nanosec']
        msg.header.frame_id = payload['frame_id']
        msg.height = payload['height']
        msg.width = payload['width']
        msg.fields = [self._make_point_field(fd) for fd in payload['fields']]
        msg.point_step = payload['point_step']
        msg.row_step = payload['row_step']
        msg.is_dense = payload['is_dense']
        msg.is_bigendian = payload['is_bigendian']
        msg.data = payload['data']
        self._cloud_pub.publish(msg)

    @staticmethod
    def _make_point_field(field: dict):
        from sensor_msgs.msg import PointField
        pf = PointField()
        pf.name = field['name']
        pf.offset = field['offset']
        pf.datatype = field['datatype']
        pf.count = field['count']
        return pf

    # -------------------------------------------------------- subscription
    def _on_points(self, msg: PointCloud2) -> None:
        if self._l2:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._lock:
            if not self._sm.active:
                return
            self._latest_cloud = (stamp, msg)
            if self._sm.state != STATE_STABLE:
                return
            stable_since = self._sm.stable_since
            if stable_since is not None and stamp <= stable_since:
                return
            self._capture_cloud(stamp, msg)

    def _capture_cloud(self, stamp: float, msg: PointCloud2) -> None:
        try:
            cloud = decode_pointcloud2(
                msg.data, msg.fields, msg.point_step, msg.row_step,
                msg.height, msg.width, msg.is_bigendian,
                stride=self._point_stride)
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(f'decodifica nuvola fallita: {exc}')
            return
        if cloud.xyz.shape[0] == 0:
            return
        distances = np.linalg.norm(cloud.xyz, axis=1)
        keep = (distances >= self._min_range) & (distances <= self._max_range)
        cloud = CloudData(xyz=cloud.xyz[keep], rgb=cloud.rgb[keep])
        if cloud.xyz.shape[0] == 0:
            return
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                self._map_frame, msg.header.frame_id,
                Time(sec=int(stamp), nanosec=int((stamp % 1) * 1e9)),
                timeout=Duration(seconds=_TF_TIMEOUT_SEC))
        except TransformException as exc:
            self.get_logger().warning(
                f'TF {msg.header.frame_id} -> {self._map_frame} non disponibile: {exc}')
            return
        matrix = _transform_to_matrix(tf_msg)
        transformed = transform_cloud(cloud, matrix)
        downsampled = voxel_downsample(
            transformed, voxel_size=self._voxel_size, max_points=self._max_points)
        with self._lock:
            if self._accumulated.xyz.shape[0] == 0:
                self._accumulated = downsampled
            else:
                merged = CloudData(
                    xyz=np.concatenate([self._accumulated.xyz, downsampled.xyz]),
                    rgb=np.concatenate([self._accumulated.rgb, downsampled.rgb]))
                self._accumulated = voxel_downsample(
                    merged, voxel_size=self._voxel_size,
                    max_points=self._max_points)
            self._sm.on_cloud_arrival(self._now(), accepted=True)
        self.get_logger().debug(
            f'nuvola accettata: {downsampled.xyz.shape[0]} punti, '
            f'totale {self._accumulated.xyz.shape[0]}')

    def _on_tilt_state(self, msg: Float32) -> None:
        if math.isnan(msg.data):
            if not self._l2:
                self.get_logger().warning('tilt L2 rilevato: nessun comando inviato')
            self._l2 = True
            with self._lock:
                if self._sm.active:
                    self._sm.l2_event()
            return
        self._l2 = False
        with self._lock:
            self._sm.update_tilt(msg.data, self._now())

    def _on_odom(self, msg: Odometry) -> None:
        with self._lock:
            self._sm.update_odom(
                [msg.pose.pose.position.x,
                 msg.pose.pose.position.y,
                 msg.pose.pose.position.z], self._now())

    def _on_teleop(self, msg: Bool) -> None:
        with self._lock:
            self._sm.teleop_enable(msg.data)

    # ------------------------------------------------------------- action
    def _goal_callback(self, goal_request) -> GoalResponse:
        with self._lock:
            if self._sm.active:
                self.get_logger().warning("sweep gia' attivo: goal rifiutato")
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> bool:
        with self._lock:
            if self._sm.active:
                self._sm.cancel()
        return True

    def _execute_sweep(self, goal_handle) -> None:
        angles = list(goal_handle.request.tilt_angles_deg) or self._default_angles
        max_frames = (int(goal_handle.request.max_frames_per_angle)
                      if goal_handle.request.max_frames_per_angle > 0
                      else self._default_max_frames)
        site_name = goal_handle.request.site_name or 'site'
        with self._lock:
            start_events = self._sm.start(
                angles=angles, max_frames_per_angle=max_frames)
            if not start_events:
                goal_handle.abort(self._result(False, "sweep gia' attivo", 0, ''))
                return
            self._accumulated = _empty_cloud()
            self._site_name = site_name
            self._current_goal = goal_handle
            self._sweep_done.clear()
        goal_handle.accept()
        for event in start_events:
            self._handle_event(event)
        self._publish_feedback(goal_handle)
        self._sweep_done.wait()
        with self._lock:
            result = self._last_result
            self._last_result = None
        if result is None:
            result = self._result(False, 'sweep terminato senza risultato', 0, '')
        if result.success:
            goal_handle.succeed(result)
        else:
            goal_handle.abort(result)

    def _result(self, success: bool, message: str, clouds: int,
                output_path: str) -> Map3dSweep.Result:
        result = Map3dSweep.Result()
        result.success = success
        result.message = message
        result.clouds_accumulated = int(clouds)
        result.output_path = output_path
        return result

    def _publish_feedback(self, goal_handle) -> None:
        sm = self._sm
        feedback = Map3dSweep.Feedback()
        feedback.angle_index = sm.index
        feedback.total_angles = len(sm.angles)
        feedback.current_tilt_deg = sm.last_tilt if sm.last_tilt is not None else 0.0
        feedback.target_tilt_deg = (sm.current_target
                                    if sm.current_target is not None else 0.0)
        feedback.frames_captured = sm.frames_captured
        feedback.state = sm.state
        goal_handle.publish_feedback(feedback)

    # --------------------------------------------------------------- tick
    def _on_timer(self) -> None:
        now = self._now()
        with self._lock:
            events = self._sm.tick(now)
            goal = self._current_goal
        for event in events:
            self._handle_event(event)
        if goal is not None:
            with self._lock:
                if self._sm.active:
                    self._publish_feedback(goal)

    def _handle_event(self, event: dict) -> None:
        etype = event['type']
        if etype == 'command_tilt':
            self._publish_tilt(event['angle'])
        elif etype == 'return_zero':
            self._publish_tilt(0.0)
        elif etype == 'capture':
            pass
        elif etype == 'finish':
            self._finalize_sweep(True, event['message'])
        elif etype == 'abort':
            self._finalize_sweep(False, event['reason'])

    def _finalize_sweep(self, success: bool, message: str) -> None:
        with self._lock:
            cloud = self._accumulated
            site_name = self._site_name
            clouds = self._sm.clouds_accumulated
        output_path = ''
        if success:
            try:
                paths = save_map(
                    self._data_directory, site_name, cloud,
                    frame_id=self._map_frame, voxel_size=self._voxel_size)
                output_path = paths['pcd']
                self.get_logger().info(f'mappa salvata in {output_path}')
            except (ValueError, OSError) as exc:
                self.get_logger().error(f'salvataggio mappa fallito: {exc}')
        self._publish_cloud(cloud)
        with self._lock:
            self._last_result = self._result(success, message, clouds, output_path)
            self._current_goal = None
        self._sweep_done.set()

    # ------------------------------------------------------------- servizi
    def _on_trigger(self, request, response):
        with self._lock:
            if self._sm.active:
                response.success = False
                response.message = "sweep gia' attivo"
                return response
            start_events = self._sm.start(
                angles=self._default_angles,
                max_frames_per_angle=self._default_max_frames)
            if start_events:
                self._accumulated = _empty_cloud()
                self._site_name = 'site'
                self._current_goal = None
                self._sweep_done.clear()
        for event in start_events:
            self._handle_event(event)
        if start_events:
            response.success = True
            response.message = 'sweep avviato'
        else:
            response.success = False
            response.message = 'impossibile avviare lo sweep'
        return response

    def _on_save(self, request, response):
        try:
            with self._lock:
                cloud = self._accumulated
            paths = save_map(
                self._data_directory, request.file_name, cloud,
                frame_id=self._map_frame, voxel_size=self._voxel_size)
            response.success = True
            response.message = 'mappa salvata'
            response.output_path = paths['pcd']
            response.points_loaded = int(cloud.xyz.shape[0])
        except (ValueError, OSError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _on_load(self, request, response):
        try:
            cloud, _metadata = load_map(self._data_directory, request.file_name)
            with self._lock:
                self._accumulated = cloud
            self._publish_cloud(cloud)
            response.success = True
            response.message = 'mappa caricata'
            response.output_path = ''
            response.points_loaded = int(cloud.xyz.shape[0])
        except (ValueError, FileNotFoundError, OSError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _on_reset(self, request, response):
        """Svuota la mappa: la richiesta e' intenzionalmente ignorata."""
        with self._lock:
            self._accumulated = _empty_cloud()
        self._publish_cloud(_empty_cloud())
        response.success = True
        response.message = 'mappa azzerata'
        response.output_path = ''
        response.points_loaded = 0
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Map3dNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
