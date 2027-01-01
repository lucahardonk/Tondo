"""
Deadman-safe differential-drive joystick.

The joystick publishes on a separate topic and only while the deadman button
is held.  The bringup velocity mux owns the final command topic and also stops
commands when this node or the joystick input disappears.
"""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class DiffDriveJoystick(Node):
    def __init__(self):
        super().__init__('diff_drive_joystick')
        self.declare_parameter('linear_axis', 1)
        self.declare_parameter('angular_axis', 0)
        self.declare_parameter('deadman_button', 5)
        self.declare_parameter('scale_linear', 1.0)
        self.declare_parameter('scale_angular', 1.5)
        self.declare_parameter('max_linear', 1.0)
        self.declare_parameter('max_angular', 2.0)
        self.declare_parameter('joy_topic', '/cmd_vel/joy')
        self.declare_parameter('enable_topic', '/teleop/enable')

        self.linear_axis = int(self.get_parameter('linear_axis').value)
        self.angular_axis = int(self.get_parameter('angular_axis').value)
        self.deadman_button = int(self.get_parameter('deadman_button').value)
        self.scale_linear = float(self.get_parameter('scale_linear').value)
        self.scale_angular = float(self.get_parameter('scale_angular').value)
        self.max_linear = abs(float(self.get_parameter('max_linear').value))
        self.max_angular = abs(float(self.get_parameter('max_angular').value))
        self._manual = False
        self._warned_bad_button = False

        self.command_pub = self.create_publisher(
            Twist, self.get_parameter('joy_topic').value, 10
        )
        self.enable_pub = self.create_publisher(
            Bool, self.get_parameter('enable_topic').value, 10
        )
        self.enable_pub.publish(Bool(data=False))
        self.create_subscription(
            Joy, '/joy', self.joy_callback, 10
        )
        self.get_logger().info(
            f'Joystick deadman button={self.deadman_button}; '
            'release or input loss stops the robot'
        )

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def _set_manual(self, enabled):
        if enabled == self._manual:
            return
        self._manual = enabled
        self.enable_pub.publish(Bool(data=enabled))
        if not enabled:
            self.command_pub.publish(Twist())

    def joy_callback(self, msg):
        if self.deadman_button >= len(msg.buttons):
            if not self._warned_bad_button:
                self.get_logger().warning(
                    f'Deadman button {self.deadman_button} is not present; '
                    'manual commands disabled'
                )
                self._warned_bad_button = True
            self._set_manual(False)
            return

        pressed = bool(msg.buttons[self.deadman_button])
        self._set_manual(pressed)
        if not pressed:
            return

        linear_value = msg.axes[self.linear_axis] if self.linear_axis < len(msg.axes) else 0.0
        angular_value = msg.axes[self.angular_axis] if self.angular_axis < len(msg.axes) else 0.0
        command = Twist()
        command.linear.x = self._clamp(
            linear_value * self.scale_linear, self.max_linear
        )
        command.angular.z = self._clamp(
            angular_value * self.scale_angular, self.max_angular
        )
        self.command_pub.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveJoystick()
    try:
        rclpy.spin(node)
    finally:
        node._set_manual(False)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
