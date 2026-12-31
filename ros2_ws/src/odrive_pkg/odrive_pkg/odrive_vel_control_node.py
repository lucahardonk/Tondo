"""ODrive velocity control and encoder telemetry for Tondo."""

import logging

import odrive
from odrive.enums import (
    AXIS_STATE_CLOSED_LOOP_CONTROL,
    AXIS_STATE_IDLE,
    CONTROL_MODE_VELOCITY_CONTROL,
)
from odrive_pkg.kinematics import (
    DEFAULT_COUNTS_PER_REV,
    encoder_multiplier,
    linear_to_counts,
)
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


class ODriveVelocityController(Node):
    def __init__(self):
        super().__init__('odrive_velocity_controller')
        self.declare_parameter('device', 'usb')
        self.declare_parameter('wheel_radius', 0.125)
        self.declare_parameter('max_wheel_velocity', 20.0)
        self.declare_parameter('counts_per_rev', DEFAULT_COUNTS_PER_REV)
        self.declare_parameter('left_wheel/direction', 1.0)
        self.declare_parameter('right_wheel/direction', 1.0)
        radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_radius = radius
        self.max_wheel_velocity = float(self.get_parameter('max_wheel_velocity').value)
        self.counts_per_rev = float(self.get_parameter('counts_per_rev').value)
        if radius <= 0 or self.max_wheel_velocity < 0 or self.counts_per_rev <= 0:
            raise ValueError('invalid wheel radius, velocity limit or CPR')
        default_multiplier = encoder_multiplier(radius, self.counts_per_rev)
        self.declare_parameter('left_wheel/encoder/multiplier', default_multiplier)
        self.declare_parameter('right_wheel/encoder/multiplier', default_multiplier)

        self.device = self.get_parameter('device').value
        self.odrv = None
        self.connect()
        self.create_subscription(Float32, '/left_wheel/cmd_vel', self.left_wheel_callback, 10)
        self.create_subscription(Float32, '/right_wheel/cmd_vel', self.right_wheel_callback, 10)
        self.left_encoder_pub = self.create_publisher(Float32, '/left_wheel/encoder', 10)
        self.right_encoder_pub = self.create_publisher(Float32, '/right_wheel/encoder', 10)
        self.left_temp_pub = self.create_publisher(Float32, '/left_wheel/temperature', 10)
        self.right_temp_pub = self.create_publisher(Float32, '/right_wheel/temperature', 10)
        self.battery_pub = self.create_publisher(Float32, '/battery/voltage', 10)
        self.timer = self.create_timer(0.1, self.publish_sensor_data)
        self.reconnect_timer = self.create_timer(2.0, self.connect)
        self.detach_service = self.create_service(
            Trigger, '/detach_odrive', self.detach_odrive_callback
        )
        self.reset_encoder_service = self.create_service(
            Trigger, '/reset_encoder', self.reset_encoder_callback
        )

    def connect(self):
        if self.odrv is not None:
            return
        try:
            # odrive 0.5.4: no printer= argument; timeout so the node keeps retrying
            self.odrv = odrive.find_any(path=self.device, timeout=10)
            if self.odrv is None:
                self.get_logger().warning('ODrive not found; retrying every 2 s')
                return
            for axis in (self.odrv.axis0, self.odrv.axis1):
                # zero velocity and velocity mode first, then enable the motors
                axis.controller.input_vel = 0.0
                axis.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
                axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
            self.get_logger().info('ODrive connected; both axes are in velocity mode')
        except Exception as exc:
            self.odrv = None
            self.get_logger().warning(f'ODrive connection failed: {exc}')

    def _set_wheel_velocity(self, axis, linear, direction):
        if self.odrv is None:
            return
        counts = linear_to_counts(
            linear, self.wheel_radius, direction, self.max_wheel_velocity,
            self.counts_per_rev,
        )
        axis.controller.input_vel = counts

    def left_wheel_callback(self, msg):
        direction = float(self.get_parameter('left_wheel/direction').value)
        self._set_wheel_velocity(self.odrv.axis0 if self.odrv else None, msg.data, direction)

    def right_wheel_callback(self, msg):
        direction = float(self.get_parameter('right_wheel/direction').value)
        self._set_wheel_velocity(self.odrv.axis1 if self.odrv else None, msg.data, direction)

    def publish_sensor_data(self):
        if self.odrv is None:
            return
        left_multiplier = float(self.get_parameter('left_wheel/encoder/multiplier').value)
        right_multiplier = float(self.get_parameter('right_wheel/encoder/multiplier').value)
        left_position = self.odrv.axis0.encoder.pos_estimate * left_multiplier
        right_position = self.odrv.axis1.encoder.pos_estimate * right_multiplier
        self.left_encoder_pub.publish(Float32(data=left_position))
        self.right_encoder_pub.publish(Float32(data=right_position))
        left_temp = float(self.odrv.axis0.fet_thermistor.temperature)
        right_temp = float(self.odrv.axis1.fet_thermistor.temperature)
        self.left_temp_pub.publish(Float32(data=left_temp))
        self.right_temp_pub.publish(Float32(data=right_temp))
        self.battery_pub.publish(Float32(data=float(self.odrv.vbus_voltage)))

    def stop(self):
        if self.odrv is not None:
            try:
                self.odrv.axis0.controller.input_vel = 0.0
                self.odrv.axis1.controller.input_vel = 0.0
            except Exception:
                pass

    def detach_odrive_callback(self, request, response):
        self.stop()
        try:
            if self.odrv is not None:
                self.odrv.axis0.requested_state = AXIS_STATE_IDLE
                self.odrv.axis1.requested_state = AXIS_STATE_IDLE
                self.odrv = None
            response.success = True
            response.message = 'ODrive detached; reconnect timer is active.'
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def reset_encoder_callback(self, request, response):
        if self.odrv is None:
            response.success = False
            response.message = 'ODrive is disconnected.'
            return response
        try:
            self.odrv.axis0.encoder.set_linear_count(0)
            self.odrv.axis1.encoder.set_linear_count(0)
            response.success = True
            response.message = 'Encoder counts reset to zero.'
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ODriveVelocityController()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
