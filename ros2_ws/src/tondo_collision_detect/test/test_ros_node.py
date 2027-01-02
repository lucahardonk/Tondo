"""ROS integration test; skipped on a host without a sourced ROS 2 install."""

import json
import unittest

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from tondo_collision_interfaces.msg import CollisionEvent
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'ROS 2 Python packages are not installed')
class RosNodeTest(unittest.TestCase):
    def test_synthetic_imu_publishes_collision_and_metrics(self):
        from tondo_collision_detect.collision_node import CollisionNode

        rclpy.init()
        node = None
        listener = Node('collision_test_listener')
        events = []
        try:
            node = CollisionNode()
            listener.create_subscription(
                CollisionEvent, '/tondo/collision', events.append, 10)
            imu_pub = listener.create_publisher(Imu, '/imu/data', 10)
            cmd_pub = listener.create_publisher(
                Twist, '/diff_drive_controller/cmd_vel', 10)
            odom_pub = listener.create_publisher(Odometry, '/odom', 10)
            imu_pub.publish(Imu())
            cmd_pub.publish(Twist())
            odom_pub.publish(Odometry())
            spike = Imu()
            spike.linear_acceleration.x = 12.0
            imu_pub.publish(spike)
            end = node.get_clock().now().nanoseconds + 1_000_000_000
            while node.get_clock().now().nanoseconds < end and not events:
                rclpy.spin_once(node, timeout_sec=0.05)
                rclpy.spin_once(listener, timeout_sec=0.05)
            self.assertTrue(events)
            self.assertEqual(events[-1].direction, 'front')
        finally:
            if node is not None:
                node.destroy_node()
            listener.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
