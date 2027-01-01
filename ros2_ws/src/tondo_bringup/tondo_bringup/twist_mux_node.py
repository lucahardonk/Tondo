"""ROS 2 node joining joystick and Nav2 velocity commands safely."""

import rclpy
from geometry_msgs.msg import Twist
from action_msgs.srv import CancelGoal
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
        self.declare_parameter('panic_topic', '/teleop/panic')
        self.declare_parameter('timeout', 0.5)
        self.declare_parameter('rate', 20.0)
        # Taking manual control (deadman pressed) cancels any running Nav2 goal,
        # so releasing the deadman never resumes an old autonomous order.
        self.declare_parameter('cancel_nav_on_manual', True)
        self.declare_parameter(
            'nav_actions', ['/navigate_to_pose', '/navigate_through_poses', '/follow_waypoints']
        )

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
        self.create_subscription(
            Bool, self.get_parameter('panic_topic').value, self._panic_callback, 10
        )
        self.timer = self.create_timer(1.0 / rate, self._publish)
        self._cancel_on_manual = bool(self.get_parameter('cancel_nav_on_manual').value)
        self._cancel_clients = [
            self.create_client(CancelGoal, f'{name}/_action/cancel_goal')
            for name in self.get_parameter('nav_actions').value
        ]
        self.get_logger().info(
            f'Velocity mux ready: manual={self.get_parameter("joy_topic").value}, '
            f'nav={self.get_parameter("nav_topic").value}, '
            f'panic={self.get_parameter("panic_topic").value}, timeout={timeout}s'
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

    def _cancel_nav_goals(self):
        # Zero goal id and zero stamp: cancel every goal of that action server.
        for client in self._cancel_clients:
            if not client.service_is_ready():
                continue
            client.call_async(CancelGoal.Request())
            self.get_logger().info(f'Manual takeover: cancel sent to {client.srv_name}')

    def _enable_callback(self, msg):
        if msg.data and not self.logic.manual and self._cancel_on_manual:
            self._cancel_nav_goals()
        self.logic.set_manual(msg.data)
        if not msg.data:
            # Do not let a stale manual command survive the release edge.
            self.logic.update_joy((0.0, 0.0), self._now())

    def _panic_callback(self, msg):
        if msg.data and not self.logic.panic:
            self._cancel_nav_goals()
        self.logic.set_panic(msg.data)
        if msg.data:
            # Publish a zero immediately, without waiting for the next timer tick.
            self.publisher.publish(Twist())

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
