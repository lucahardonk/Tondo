"""
Differential-drive bridge for Tondo.

Wheel commands use linear m/s; encoder messages use metres.  The ODrive node
performs the final m/s -> counts/s conversion.  TF ownership is deliberately
single-writer: this node publishes only odom -> base_footprint, while
robot_state_publisher publishes the URDF joints from /joint_states.
"""

import math
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_euler


class DiffDriveBridge(Node):
    def __init__(self):
        super().__init__('diff_drive_bridge')
        self.declare_parameter('wheel_radius', 0.1155)
        self.declare_parameter('wheel_separation', 0.41)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        # Position of base_frame_id along x relative to the wheel axle centre
        # (the rotation centre). base_footprint sits at the chassis centre,
        # 0.15 m behind the axle.
        self.declare_parameter('base_offset_x', 0.0)
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('command_publish_rate', 20.0)
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('command_timeout', 0.5)

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_separation = float(self.get_parameter('wheel_separation').value)
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.base_offset_x = float(self.get_parameter('base_offset_x').value)
        self.publish_odom_tf = bool(self.get_parameter('publish_odom_tf').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        rate = float(self.get_parameter('rate').value)
        if self.wheel_radius <= 0 or self.wheel_separation <= 0 or rate <= 0:
            raise ValueError('wheel dimensions and rate must be positive')
        if self.command_timeout <= 0:
            raise ValueError('command_timeout must be positive')
        command_rate = float(self.get_parameter('command_publish_rate').value)
        if not math.isfinite(rate) or not math.isfinite(command_rate) or command_rate <= 0:
            raise ValueError('publish rates must be finite and positive')
        self._odom_fallback_timeout = max(0.1, 2.0 / rate)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.left_cmd_pub = self.create_publisher(Float32, '/left_wheel/cmd_vel', 10)
        self.right_cmd_pub = self.create_publisher(Float32, '/right_wheel/cmd_vel', 10)
        self.create_subscription(
            Twist, '/diff_drive_controller/cmd_vel', self.cmd_vel_callback, 10
        )
        self.create_subscription(
            Float32, '/left_wheel/encoder', self.left_encoder_callback, 10
        )
        self.create_subscription(
            Float32, '/right_wheel/encoder', self.right_encoder_callback, 10
        )

        self.left_encoder = None  # None until the first encoder message
        self.right_encoder = None
        self.last_left_encoder = 0.0
        self.last_right_encoder = 0.0
        self.last_time_encoders = None
        self.encoders_initialized = False
        self.left_cmd = 0.0
        self.right_cmd = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self._left_new = False
        self._right_new = False
        self._last_odom_mono = time.monotonic()
        # Odometry normally follows each new pair of encoder samples.
        self.timer = self.create_timer(1.0 / rate, self._odom_fallback)
        self.command_timer = self.create_timer(1.0 / command_rate, self.publish_commands)
        self.get_logger().info(
            f'Diff-drive bridge: radius={self.wheel_radius}m, '
            f'separation={self.wheel_separation}m, base={self.base_frame_id}'
        )

    def cmd_vel_callback(self, msg):
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        self.left_cmd = linear - angular * self.wheel_separation / 2.0
        self.right_cmd = linear + angular * self.wheel_separation / 2.0
        self.last_cmd_time = self.get_clock().now()

    def left_encoder_callback(self, msg):
        self.left_encoder = float(msg.data)
        self._left_new = True
        self._on_encoder()

    def right_encoder_callback(self, msg):
        self.right_encoder = float(msg.data)
        self._right_new = True
        self._on_encoder()

    def _on_encoder(self):
        if self._left_new and self._right_new:
            self.update_and_publish()

    def _odom_fallback(self):
        # Keep TF alive if encoder messages stop arriving.
        if time.monotonic() - self._last_odom_mono >= self._odom_fallback_timeout:
            self.update_and_publish()

    def publish_commands(self):
        if not self.encoders_initialized:
            return
        current_time = self.get_clock().now()
        command_is_fresh = (
            (current_time - self.last_cmd_time).nanoseconds * 1e-9
            <= self.command_timeout
        )
        if not command_is_fresh:
            self.left_cmd = 0.0
            self.right_cmd = 0.0
        self.left_cmd_pub.publish(Float32(data=self.left_cmd))
        self.right_cmd_pub.publish(Float32(data=self.right_cmd))

    def publish_tf(self, current_time):
        transform = TransformStamped()
        transform.header.stamp = current_time.to_msg()
        transform.header.frame_id = self.odom_frame_id
        transform.child_frame_id = self.base_frame_id
        bx, by = self._base_xy()
        transform.transform.translation.x = bx
        transform.transform.translation.y = by
        transform.transform.translation.z = 0.0
        quaternion = quaternion_from_euler(0.0, 0.0, self.odom_theta)
        transform.transform.rotation.x = quaternion[0]
        transform.transform.rotation.y = quaternion[1]
        transform.transform.rotation.z = quaternion[2]
        transform.transform.rotation.w = quaternion[3]
        self.tf_broadcaster.sendTransform(transform)

    def _base_xy(self):
        # Odometry integrates the axle centre; shift it to base_frame_id.
        return (self.odom_x + self.base_offset_x * math.cos(self.odom_theta),
                self.odom_y + self.base_offset_x * math.sin(self.odom_theta))

    def _stop_wheels(self):
        self.left_cmd_pub.publish(Float32(data=0.0))
        self.right_cmd_pub.publish(Float32(data=0.0))

    def update_and_publish(self):
        current_time = self.get_clock().now()
        self._left_new = False
        self._right_new = False
        if self.left_encoder is None or self.right_encoder is None:
            # Wait for real encoder readings, otherwise the first delta is the
            # whole accumulated ODrive count and odom jumps away from zero.
            return
        if self.last_time_encoders is None:
            self.last_time_encoders = current_time
            self.last_left_encoder = self.left_encoder
            self.last_right_encoder = self.right_encoder
            self.encoders_initialized = True
            return

        dt = (current_time - self.last_time_encoders).nanoseconds * 1e-9
        if dt <= 0:
            return
        delta_left = self.left_encoder - self.last_left_encoder
        delta_right = self.right_encoder - self.last_right_encoder
        self.last_left_encoder = self.left_encoder
        self.last_right_encoder = self.right_encoder
        self.last_time_encoders = current_time
        self._last_odom_mono = time.monotonic()

        # Encoder messages are already metres at the wheel perimeter.
        left_distance = delta_left
        right_distance = delta_right
        distance_center = (left_distance + right_distance) / 2.0
        delta_theta = (right_distance - left_distance) / self.wheel_separation
        if abs(delta_theta) < 1e-9:
            self.odom_x += distance_center * math.cos(self.odom_theta)
            self.odom_y += distance_center * math.sin(self.odom_theta)
        else:
            radius = distance_center / delta_theta
            self.odom_x += radius * (
                math.sin(self.odom_theta + delta_theta) - math.sin(self.odom_theta)
            )
            self.odom_y += radius * (
                math.cos(self.odom_theta) - math.cos(self.odom_theta + delta_theta)
            )
        self.odom_theta += delta_theta

        joint_state = JointState()
        joint_state.header.stamp = current_time.to_msg()
        joint_state.header.frame_id = self.base_frame_id
        joint_state.name = ['base_left_wheel_joint', 'base_right_wheel_joint']
        joint_state.position = [
            self.left_encoder / self.wheel_radius,
            self.right_encoder / self.wheel_radius,
        ]
        joint_state.velocity = [
            delta_left / (self.wheel_radius * dt),
            delta_right / (self.wheel_radius * dt),
        ]
        self.joint_state_pub.publish(joint_state)

        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = self._base_xy()
        quaternion = quaternion_from_euler(0.0, 0.0, self.odom_theta)
        odom.pose.pose.orientation.x = quaternion[0]
        odom.pose.pose.orientation.y = quaternion[1]
        odom.pose.pose.orientation.z = quaternion[2]
        odom.pose.pose.orientation.w = quaternion[3]
        odom.twist.twist.linear.x = distance_center / dt
        odom.twist.twist.angular.z = delta_theta / dt
        odom.twist.twist.linear.y = self.base_offset_x * delta_theta / dt
        # Nonzero initial variances for sensor fusion; tune on the robot.
        for index, value in enumerate((0.01, 0.01, 1e6, 1e6, 1e6, 0.01)):
            odom.pose.covariance[index * 7] = value
        for index, value in enumerate((0.01, 0.01, 1e6, 1e6, 1e6, 0.04)):
            odom.twist.covariance[index * 7] = value
        self.odom_pub.publish(odom)
        if self.publish_odom_tf:
            self.publish_tf(current_time)

    def destroy_node(self):
        try:
            self._stop_wheels()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DiffDriveBridge()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
