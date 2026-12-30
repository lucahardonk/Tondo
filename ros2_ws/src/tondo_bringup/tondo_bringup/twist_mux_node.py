"""ROS 2 node joining joystick and Nav2 velocity commands safely."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

from tondo_bringup.twist_mux_logic import TwistMuxLogic


class TwistMuxNode(Node):
    def __init__(self):
        super().__init__('twist_mux')
        self.declare_parameter('joy_topic', '/cmd_vel/joy')
        self.declare_parameter('nav_topic', '/cmd_vel/nav')
        self.declare_parameter('output_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('enable_topic', '/teleop/enable')
        self.declare_parameter('timeout', 0.5)
        self.declare_parameter('rate', 20.0)

        timeout = self.get_parameter('timeout').value
        rate = self.get_parameter('rate').value
        if rate <= 0:
            raise ValueError('rate must be positive')
        self.logic = TwistMuxLogic(timeout=timeout)
        self.publisher = self.create_publisher(
            Twist, self.get_parameter('output_topic').value, 10
        )
        self.create_subscription(
            Twist, self.get_parameter('joy_topic').value, self._joy_callback, 10
        )
        self.create_subscription(
            Twist, self.get_parameter('nav_topic').value, self._nav_callback, 10
        )
        self.create_subscription(
            Bool, self.get_parameter('enable_topic').value, self._enable_callback, 10
        )
        self.timer = self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f'Velocity mux ready: manual={self.get_parameter("joy_topic").value}, '
            f'nav={self.get_parameter("nav_topic").value}, timeout={timeout}s'
        )

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _command(msg):
        return (msg.linear.x, msg.angular.z)

    def _joy_callback(self, msg):
        self.logic.update_joy(self._command(msg), self._now())

    def _nav_callback(self, msg):
        self.logic.update_nav(self._command(msg), self._now())

    def _enable_callback(self, msg):
        self.logic.set_manual(msg.data)
        if not msg.data:
            # Do not let a stale manual command survive the release edge.
            self.logic.update_joy((0.0, 0.0), self._now())

    def _publish(self):
        linear, angular = self.logic.select(self._now())
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.publisher.publish(msg)

    def destroy_node(self):
        # Best-effort stop before ROS tears down the publisher.
        try:
            self.publisher.publish(Twist())
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TwistMuxNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
