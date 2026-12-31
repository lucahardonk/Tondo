"""Remove robot self-hits from the RPLidar scan.

Subscribes to /scan_raw (RPLidar driver) and republishes /scan with two cuts,
both replacing the range with +inf so SLAM, costmaps and the collision monitor
never see the robot's own body:

* every return closer than ``min_range`` (e.g. the Kinect pole);
* every return whose point falls inside the robot box, given in the scan
  frame (lidar_link).  Default box = Nav2 footprint (base_link x -0.41..0.11,
  y +-0.235) shifted by the lidar mount (x -0.07) plus ``box_margin``.

Beam count and timing are unchanged.  A 5 s log reports how many beams the
box cut removes, so self-hits are visible in the logs.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanMinRangeNode(Node):
    def __init__(self):
        super().__init__('scan_min_range')
        self.declare_parameter('min_range', 0.20)
        self.declare_parameter('input_topic', '/scan_raw')
        self.declare_parameter('output_topic', '/scan')
        self.declare_parameter('box_enabled', True)
        self.declare_parameter('box_x_min', -0.34)
        self.declare_parameter('box_x_max', 0.18)
        self.declare_parameter('box_y_min', -0.235)
        self.declare_parameter('box_y_max', 0.235)
        self.declare_parameter('box_margin', 0.02)
        self.min_range = float(self.get_parameter('min_range').value)
        self.box_enabled = bool(self.get_parameter('box_enabled').value)
        m = float(self.get_parameter('box_margin').value)
        self.x0 = float(self.get_parameter('box_x_min').value) - m
        self.x1 = float(self.get_parameter('box_x_max').value) + m
        self.y0 = float(self.get_parameter('box_y_min').value) - m
        self.y1 = float(self.get_parameter('box_y_max').value) + m
        # Beyond this range no point can be inside the box: skip the trig.
        self.box_reach = max(math.hypot(x, y) for x in (self.x0, self.x1) for y in (self.y0, self.y1))
        self._box_cut = 0
        self._scans = 0
        self.pub = self.create_publisher(
            LaserScan, self.get_parameter('output_topic').value, QoSProfile(depth=10))
        self.create_subscription(
            LaserScan, self.get_parameter('input_topic').value, self._on_scan,
            qos_profile_sensor_data)
        self.create_timer(5.0, self._report)
        self.get_logger().info(
            'scan_min_range: dropping returns < %.2f m; box %s x[%.2f, %.2f] y[%.2f, %.2f]'
            % (self.min_range, 'on' if self.box_enabled else 'off', self.x0, self.x1, self.y0, self.y1))

    def _in_box(self, r, angle):
        if r > self.box_reach:
            return False
        x = r * math.cos(angle)
        y = r * math.sin(angle)
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1

    def _on_scan(self, msg):
        cut = self.min_range
        out = []
        a = msg.angle_min
        inc = msg.angle_increment
        cut_box = 0
        for r in msg.ranges:
            if r < cut:
                out.append(math.inf)
            elif self.box_enabled and math.isfinite(r) and self._in_box(r, a):
                out.append(math.inf)
                cut_box += 1
            else:
                out.append(r)
            a += inc
        msg.ranges = out
        msg.range_min = max(msg.range_min, cut)
        self._box_cut += cut_box
        self._scans += 1
        self.pub.publish(msg)

    def _report(self):
        if self._scans:
            self.get_logger().info(
                'box cut: %.1f beams/scan over %d scans' % (self._box_cut / self._scans, self._scans))
        self._box_cut = 0
        self._scans = 0


def main(args=None):
    rclpy.init(args=args)
    node = ScanMinRangeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
