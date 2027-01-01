#!/usr/bin/env python3
"""Unsharp-mask the Kinect RGB image so the low-contrast 5 cm AprilTag is decoded reliably.

Kinect v1 RGB at ~1.5 m renders the printed tag with very low contrast (gray 36..98);
without sharpening apriltag_ros detects it in only ~50% of frames, with this ~95%.
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Sharpen(Node):
    def __init__(self):
        super().__init__('kinect_rgb_sharpen')
        self.declare_parameter('input_topic', '/kinect/rgb/image_raw')
        self.declare_parameter('output_topic', '/kinect/rgb/image_sharp')
        self.declare_parameter('amount', 1.0)
        self.declare_parameter('sigma', 2.0)
        self.amount = float(self.get_parameter('amount').value)
        self.sigma = float(self.get_parameter('sigma').value)
        self.pub = self.create_publisher(Image, self.get_parameter('output_topic').value, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('input_topic').value, self.cb, qos_profile_sensor_data)
        self.n = 0
        self.get_logger().info(f'sharpen amount={self.amount} sigma={self.sigma}')

    def cb(self, msg: Image):
        ch = 3 if msg.encoding in ('rgb8', 'bgr8') else 1
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
        img = a.reshape(msg.height, msg.width, ch) if ch == 3 else a
        blur = cv2.GaussianBlur(img, (0, 0), self.sigma)
        out = cv2.addWeighted(img, 1.0 + self.amount, blur, -self.amount, 0)
        m = Image()
        m.header = msg.header
        m.height, m.width, m.encoding = msg.height, msg.width, msg.encoding
        m.is_bigendian = msg.is_bigendian
        m.step = msg.width * ch
        m.data = np.ascontiguousarray(out).tobytes()
        self.pub.publish(m)
        self.n += 1
        if self.n % 300 == 1:
            self.get_logger().info(f'published {self.n} sharpened frames')


def main():
    rclpy.init()
    node = Sharpen()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
