"""ROS 2 node publishing IMU collision events without commanding motion."""

import argparse
import math
import signal
from typing import Optional
import sys
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

from tondo_collision_interfaces.msg import CollisionEvent
from .detector import CollisionDetector, DetectorConfig


class CollisionNode(Node):
    """Combine IMU, cmd_vel and wheel odometry into collision events."""

    def __init__(self, config: Optional[DetectorConfig] = None):
        super().__init__('tondo_collision_detect')
        self._declare_parameters(config)
        self.config = self._read_parameters()
        self.detector = CollisionDetector(self.config)
        self.imu_topic = self.get_parameter('imu_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.docking_topic = self.get_parameter('docking_topic').value
        self.event_pub = self.create_publisher(
            CollisionEvent, self.get_parameter('event_topic').value, 10)
        self.metrics_pub = self.create_publisher(
            String, self.get_parameter('metrics_topic').value, 10)
        self.create_subscription(Imu, self.imu_topic, self._imu_callback, 10)
        self.create_subscription(
            Twist, self.cmd_vel_topic, self._cmd_callback, 10)
        self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, 10)
        self.create_subscription(
            Bool, self.docking_topic, self._docking_callback, 10)
        self.metrics_timer = self.create_timer(1.0, self._publish_metrics)
        self.get_logger().info(
            'Collision detector started (read-only); accel=%.2f m/s^2, '
            'jerk=%.1f m/s^3, gyro=%.2f rad/s, stall=%.2f s'
            % (self.config.accel_threshold, self.config.jerk_threshold,
               self.config.gyro_threshold, self.config.stall_duration))

    def _declare_parameters(self, config):
        if config is None:
            config = DetectorConfig()
        defaults = {
            'imu_topic': '/imu/data',
            'cmd_vel_topic': '/diff_drive_controller/cmd_vel',
            'odom_topic': '/odom',
            'event_topic': '/tondo/collision',
            'metrics_topic': '/tondo/collision/metrics',
            'docking_topic': '/tondo/collision/docking',
            'accel_threshold': config.accel_threshold,
            'jerk_threshold': config.jerk_threshold,
            'gyro_threshold': config.gyro_threshold,
            'stall_min_command': config.stall_min_command,
            'stall_command_ratio': config.stall_command_ratio,
            'stall_duration': config.stall_duration,
            'stale_timeout': config.stale_timeout,
            'dock_min_reverse_speed': config.dock_min_reverse_speed,
            'dock_allow_duration': config.dock_allow_duration,
            'event_cooldown': config.event_cooldown,
            'gravity': config.gravity,
            'lateral_ratio': config.lateral_ratio,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self):
        values = {
            name: float(self.get_parameter(name).value)
            for name in (
                'accel_threshold', 'jerk_threshold', 'gyro_threshold',
                'stall_min_command', 'stall_command_ratio', 'stall_duration',
                'stale_timeout', 'dock_min_reverse_speed',
                'dock_allow_duration', 'event_cooldown', 'gravity',
                'lateral_ratio')
        }
        config = DetectorConfig(**values)
        positive = ('accel_threshold', 'jerk_threshold', 'gyro_threshold',
                    'stall_duration', 'stale_timeout', 'event_cooldown',
                    'gravity', 'lateral_ratio')
        if any(getattr(config, name) <= 0.0 for name in positive):
            raise ValueError('thresholds, durations and gravity must be positive')
        return config

    @staticmethod
    def _stamp_to_seconds(stamp) -> float:
        return stamp.sec + stamp.nanosec * 1e-9

    def _imu_callback(self, msg):
        event = self.detector.update_imu(
            self.get_clock().now().nanoseconds * 1e-9,
            (msg.linear_acceleration.x, msg.linear_acceleration.y,
             msg.linear_acceleration.z),
            (msg.angular_velocity.x, msg.angular_velocity.y,
             msg.angular_velocity.z))
        if event is not None:
            self._publish_event(event)

    def _cmd_callback(self, msg):
        self.detector.update_command(
            self.get_clock().now().nanoseconds * 1e-9,
            msg.linear.x, msg.angular.z)

    def _odom_callback(self, msg):
        self.detector.update_odometry(
            self.get_clock().now().nanoseconds * 1e-9,
            msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def _docking_callback(self, msg):
        self.detector.set_docking(
            msg.data, self.get_clock().now().nanoseconds * 1e-9)
        self.get_logger().info(
            'Expected reverse dock contact %s' % ('enabled' if msg.data else 'disabled'))

    def _publish_event(self, event):
        msg = CollisionEvent()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.direction = event.direction
        msg.intensity = event.intensity
        msg.kind = event.kind
        msg.expected_dock = event.expected_dock
        msg.acceleration = event.acceleration
        msg.jerk = event.jerk
        msg.gyro_delta = event.gyro_delta
        msg.commanded_speed = event.commanded_speed
        msg.wheel_speed = event.wheel_speed
        self.event_pub.publish(msg)
        classification = 'EXPECTED_DOCK' if event.expected_dock else 'UNEXPECTED'
        self.get_logger().warn(
            'COLLISION %s direction=%s kind=%s intensity=%.2f '
            'accel=%.2f m/s^2 jerk=%.1f m/s^3 gyro_delta=%.2f rad/s '
            'cmd=%.3f m/s wheel=%.3f m/s'
            % (classification, event.direction, event.kind, event.intensity,
               event.acceleration, event.jerk, event.gyro_delta,
               event.commanded_speed, event.wheel_speed))

    def _publish_metrics(self):
        import json
        metrics = self.detector.metrics
        self.metrics_pub.publish(String(data=json.dumps({
            'imu_samples': metrics.imu_samples,
            'cmd_samples': metrics.cmd_samples,
            'odom_samples': metrics.odom_samples,
            'events': metrics.events,
            'expected_dock_events': metrics.expected_dock_events,
            'unexpected_events': metrics.unexpected_events,
            'rejected_stale_samples': metrics.rejected_stale_samples,
            'docking': self.detector.docking,
        }, sort_keys=True)))

    def destroy_node(self):
        self.metrics_timer.cancel()
        return super().destroy_node()


def _parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--accel-threshold', type=float, default=4.0)
    parser.add_argument('--jerk-threshold', type=float, default=35.0)
    parser.add_argument('--gyro-threshold', type=float, default=1.8)
    parser.add_argument('--stall-min-command', type=float, default=0.08)
    parser.add_argument('--stall-command-ratio', type=float, default=0.20)
    parser.add_argument('--dock-min-reverse-speed', type=float, default=0.04)
    parser.add_argument('--dock-allow-duration', type=float, default=1.5)
    parser.add_argument('--event-cooldown', type=float, default=0.60)
    parser.add_argument('--gravity', type=float, default=9.80665)
    parser.add_argument('--lateral-ratio', type=float, default=1.5)
    parser.add_argument('--stall-duration', type=float, default=0.35)
    parser.add_argument('--stale-timeout', type=float, default=0.5)
    parser.add_argument('--docking', action='store_true',
                        help='initially allow expected reverse dock contact')
    parser.add_argument('--once', action='store_true',
                        help='run one spin iteration, then clean up')
    return parser


def main(args=None):
    """Run until SIGINT/SIGTERM and always destroy publishers, node and context."""
    cli_args = sys.argv[1:] if args is None else args
    options, ros_args = _parser().parse_known_args(cli_args)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()

    def handle_signal(signum, frame):
        stop.set()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)
    node = None
    executor = SingleThreadedExecutor()
    try:
        config = DetectorConfig(
            accel_threshold=options.accel_threshold,
            jerk_threshold=options.jerk_threshold,
            gyro_threshold=options.gyro_threshold,
            stall_min_command=options.stall_min_command,
            stall_command_ratio=options.stall_command_ratio,
            stall_duration=options.stall_duration,
            stale_timeout=options.stale_timeout,
            dock_min_reverse_speed=options.dock_min_reverse_speed,
            dock_allow_duration=options.dock_allow_duration,
            event_cooldown=options.event_cooldown,
            gravity=options.gravity,
            lateral_ratio=options.lateral_ratio)
        node = CollisionNode(config)
        if options.docking:
            node.detector.set_docking(True, node.get_clock().now().nanoseconds * 1e-9)
        executor.add_node(node)
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.2)
            if options.once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
