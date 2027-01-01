#!/usr/bin/env python3
"""Publish the dock pose estimated from the wall AprilTag for opennav_docking.

detected_dock_pose = (live tag position in map, registered tag orientation in map) * (dock_tag -> home_dock),
where the registered values come from the robot docked at home_dock.
The 5 cm tag at ~1.5 m has a noisy orientation (normal heading jumps ~15 deg between
two pose solutions), which would move the dock estimate ~1.36 m away by 10-30 cm.
The tag position is stable to a few mm, and the tag orientation in map is constant
while AMCL keeps the map consistent, so the registered orientation is used.
The message is published in the 'map' frame with z = 0 and yaw only, and only while
tag 0 is actually detected, so the docking server's external_detection_timeout
catches a lost tag. With simple_dock external offsets at identity the docking
server then uses this pose as the dock pose.
"""
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from apriltag_msgs.msg import AprilTagDetectionArray
from tf2_ros import Buffer, TransformListener


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class DockTagBridge(Node):
    def __init__(self):
        super().__init__('dock_tag_bridge')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('tag_frame', 'dock_tag')
        self.declare_parameter('tag_id', 0)
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('output_topic', '/detected_dock_pose')
        # dock_tag -> home_dock, registered 2027-01-01 with the robot docked.
        self.declare_parameter('tag_to_dock_translation', [-0.101631, 0.891207, 1.246909])
        # Registered orientation of dock_tag in map (used instead of the noisy live orientation).
        self.declare_parameter('map_to_tag_rotation_xyzw', [-0.50103, -0.42548, 0.49738, 0.56616])
        self.declare_parameter('use_registered_orientation', True)
        self.declare_parameter('tag_to_dock_matrix', [
            -0.111525, -0.993633, -0.016614,
            0.136882, 0.001210, -0.990598,
            0.984300, -0.112761, 0.135864])
        self.map_frame = self.get_parameter('map_frame').value
        self.tag_frame = self.get_parameter('tag_frame').value
        self.tag_id = int(self.get_parameter('tag_id').value)

        T = np.eye(4)
        T[:3, :3] = np.array(self.get_parameter('tag_to_dock_matrix').value, dtype=float).reshape(3, 3)
        T[:3, 3] = self.get_parameter('tag_to_dock_translation').value
        self.tag_to_dock = T
        self.use_registered = bool(self.get_parameter('use_registered_orientation').value)
        self.R_map_tag_ref = quat_to_R(*self.get_parameter('map_to_tag_rotation_xyzw').value)

        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, self.get_parameter('output_topic').value, 10)
        self.create_subscription(AprilTagDetectionArray, self.get_parameter('detections_topic').value, self.cb, 10)
        self.count = 0
        self.missed = 0
        self.get_logger().info(
            f'dock_tag_bridge ready: {self.tag_frame} -> dock translation '
            f'{np.round(T[:3, 3], 4).tolist()}, registered_orientation={self.use_registered}, publishing {self.get_parameter("output_topic").value}')

    def cb(self, msg: AprilTagDetectionArray):
        if not any(d.id == self.tag_id for d in msg.detections):
            return
        stamp = Time.from_msg(msg.header.stamp)
        try:
            try:
                tf = self.buf.lookup_transform(self.map_frame, self.tag_frame, stamp, Duration(seconds=0.1))
            except Exception:
                tf = self.buf.lookup_transform(self.map_frame, self.tag_frame, Time())
        except Exception as ex:
            self.missed += 1
            if self.missed % 20 == 1:
                self.get_logger().warn(f'no TF {self.map_frame}->{self.tag_frame}: {ex}')
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        M = np.eye(4)
        M[:3, :3] = self.R_map_tag_ref if self.use_registered else quat_to_R(q.x, q.y, q.z, q.w)
        M[:3, 3] = [t.x, t.y, t.z]
        D = M @ self.tag_to_dock
        yaw = math.atan2(D[1, 0], D[0, 0])
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.map_frame
        out.pose.position.x = float(D[0, 3])
        out.pose.position.y = float(D[1, 3])
        out.pose.position.z = 0.0
        out.pose.orientation.z = math.sin(yaw / 2.0)
        out.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub.publish(out)
        self.count += 1
        if self.count % 100 == 1:
            self.get_logger().info(
                f'detected dock pose #{self.count}: x={D[0, 3]:.3f} y={D[1, 3]:.3f} yaw={yaw:.3f}')


def main():
    rclpy.init()
    node = DockTagBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
