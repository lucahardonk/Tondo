"""ODrive velocity control and encoder telemetry for Tondo."""

import logging
import math
import threading
import time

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
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger


class ODriveVelocityController(Node):
    def __init__(self):
        super().__init__('odrive_velocity_controller')
        self.declare_parameter('device', 'usb')
        # USB serial as in /dev/serial/by-id (hex, upper case); '' = first ODrive found
        # dynamic typing: a numeric-looking serial is parsed by ROS as an integer
        self.declare_parameter(
            'serial_number', '', ParameterDescriptor(dynamic_typing=True)
        )
        # ODrive watchdog: motors go idle if the host stops feeding it (USB drop); 0 disables
        self.declare_parameter('watchdog_timeout', 0.5)
        # log state, velocity and current of both axes every second (debug)
        self.declare_parameter('status_log', False)
        # live tuning, ODrive native units (fw 0.5.x): vel_gain Nm/(turn/s),
        # vel_integrator_gain Nm/turn, vel_ramp_rate turn/s^2. Negative = keep ODrive value.
        # vel_ramp_rate > 0 selects INPUT_MODE_VEL_RAMP, 0 selects passthrough.
        self.declare_parameter('vel_gain', -1.0)
        self.declare_parameter('vel_integrator_gain', -1.0)
        self.declare_parameter('vel_ramp_rate', -1.0)
        self.declare_parameter('wheel_radius', 0.1155)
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
        self.serial_number = str(self.get_parameter('serial_number').value).strip().upper() or None
        self.watchdog_timeout = float(self.get_parameter('watchdog_timeout').value)
        self.status_log = bool(self.get_parameter('status_log').value)
        self.declare_parameter('battery_publish_rate', 1.0)
        self.battery_publish_rate = float(self.get_parameter('battery_publish_rate').value)
        if not math.isfinite(self.battery_publish_rate) or self.battery_publish_rate <= 0.0:
            raise ValueError('battery_publish_rate must be finite and > 0')
        for name, default in (('encoder_publish_rate', 50.0),
                              ('temperature_publish_rate', 1.0)):
            self.declare_parameter(name, default)
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError('%s must be finite and > 0' % name)
            setattr(self, name, value)
        self.add_on_set_parameters_callback(self._on_params)
        self.odrv = None
        self.desired_state = 'closed_loop'
        self._published_state = None
        self._last_idle_cmd_log = None
        self.state_pub = self.create_publisher(
            String, '/odrive/state',
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.connect()
        self.create_subscription(Float32, '/left_wheel/cmd_vel', self.left_wheel_callback, 10)
        self.create_subscription(Float32, '/right_wheel/cmd_vel', self.right_wheel_callback, 10)
        self.left_encoder_pub = self.create_publisher(Float32, '/left_wheel/encoder', 10)
        self.right_encoder_pub = self.create_publisher(Float32, '/right_wheel/encoder', 10)
        self.left_temp_pub = self.create_publisher(Float32, '/left_wheel/temperature', 10)
        self.right_temp_pub = self.create_publisher(Float32, '/right_wheel/temperature', 10)
        self.battery_pub = self.create_publisher(Float32, '/battery/voltage', 10)
        self.timer = self.create_timer(
            1.0 / self.encoder_publish_rate, self.publish_sensor_data)
        self.temperature_timer = self.create_timer(
            1.0 / self.temperature_publish_rate, self.publish_temperatures)
        self.status_timer = self.create_timer(1.0, self.check_axis_state)
        self.battery_timer = self.create_timer(
            1.0 / self.battery_publish_rate, self.publish_battery_voltage)
        self._last_vel = {}
        self._wd_stop = threading.Event()
        self._wd_thread = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._wd_thread.start()
        self.reconnect_timer = self.create_timer(2.0, self.connect)
        self.idle_service = self.create_service(
            Trigger, '/odrive/idle', self.idle_callback
        )
        self.closed_loop_service = self.create_service(
            Trigger, '/odrive/closed_loop', self.closed_loop_callback
        )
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
            self.odrv = odrive.find_any(
                path=self.device, serial_number=self.serial_number, timeout=10
            )
            if self.odrv is None:
                self._publish_state('disconnected')
                self.get_logger().warning('ODrive not found; retrying every 2 s')
                return
            for axis in (self.odrv.axis0, self.odrv.axis1):
                # zero velocity and velocity mode first, then enable the motors
                # 1) watchdog off first: if it is still on and expired from a previous
                #    run, it re-raises 0x800 right after the clear and closed loop fails
                axis.config.enable_watchdog = False
                # 2) clear errors, zero velocity, velocity mode
                self._clear_axis_errors(axis)
                axis.controller.input_vel = 0.0
                axis.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
                # 3) re-arm the watchdog (if enabled), then enable the motors
                self._apply_tuning(axis)
                self._setup_watchdog(axis)
                # restore the state last requested by the user
                axis.requested_state = (
                    AXIS_STATE_IDLE if self.desired_state == 'idle'
                    else AXIS_STATE_CLOSED_LOOP_CONTROL
                )
            self._last_vel = {}
            target = (
                AXIS_STATE_IDLE if self.desired_state == 'idle'
                else AXIS_STATE_CLOSED_LOOP_CONTROL
            )
            self._wait_for_state(target)
            self._update_state()
            self.get_logger().info(
                f'ODrive {self.serial_number or "(any)"} connected; both axes in velocity '
                f'mode, watchdog {self.watchdog_timeout:.2f} s, state {self._published_state}'
            )
        except Exception as exc:
            self.odrv = None
            self._publish_state('disconnected')
            self.get_logger().warning(f'ODrive connection failed: {exc}')

    def _publish_state(self, state):
        if state != self._published_state:
            self.state_pub.publish(String(data=state))
            self._published_state = state
            self.get_logger().info(f'ODrive state: {state}')

    def _wait_for_state(self, target, timeout=1.0):
        deadline = time.monotonic() + timeout
        while True:
            states = (self.odrv.axis0.current_state, self.odrv.axis1.current_state)
            if all(state == target for state in states):
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)

    def _update_state(self):
        if self.odrv is None:
            self._publish_state('disconnected')
            return
        states = (self.odrv.axis0.current_state, self.odrv.axis1.current_state)
        if all(state == AXIS_STATE_CLOSED_LOOP_CONTROL for state in states):
            self._publish_state('closed_loop')
        elif all(state == AXIS_STATE_IDLE for state in states):
            self._publish_state('idle')
        else:
            self._publish_state('error')

    def _axis_errors(self):
        details = []
        for name, axis in (('left/axis0', self.odrv.axis0), ('right/axis1', self.odrv.axis1)):
            details.append(
                f'{name} state={axis.current_state} axis_err={hex(axis.error)} '
                f'motor_err={hex(axis.motor.error)} enc_err={hex(axis.encoder.error)} '
                f'ctrl_err={hex(axis.controller.error)}'
            )
        return '; '.join(details)

    def _apply_tuning(self, axis, values=None):
        v = values or {
            name: float(self.get_parameter(name).value)
            for name in ('vel_gain', 'vel_integrator_gain', 'vel_ramp_rate')
        }
        c = axis.controller.config
        if v.get('vel_gain', -1.0) >= 0:
            c.vel_gain = v['vel_gain']
        if v.get('vel_integrator_gain', -1.0) >= 0:
            c.vel_integrator_gain = v['vel_integrator_gain']
        ramp = v.get('vel_ramp_rate', -1.0)
        if ramp > 0:
            c.vel_ramp_rate = ramp
            c.input_mode = 2  # INPUT_MODE_VEL_RAMP
        elif ramp == 0:
            c.input_mode = 1  # INPUT_MODE_PASSTHROUGH

    def _on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        tuning = {p.name: float(p.value) for p in params
                  if p.name in ('vel_gain', 'vel_integrator_gain', 'vel_ramp_rate')}
        if tuning and self.odrv is not None:
            try:
                for axis in (self.odrv.axis0, self.odrv.axis1):
                    self._apply_tuning(axis, tuning)
                c = self.odrv.axis0.controller.config
                self.get_logger().info(
                    f'tuning applied: vel_gain={c.vel_gain:.3f} '
                    f'vel_integrator_gain={c.vel_integrator_gain:.3f} '
                    f'input_mode={c.input_mode} vel_ramp_rate={c.vel_ramp_rate:.2f}'
                )
            except Exception as exc:
                return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _clear_axis_errors(self, axis):
        # errors left by a previous watchdog trip would block closed loop
        for obj in (axis, axis.motor, axis.encoder, axis.controller):
            try:
                obj.error = 0
            except Exception:
                pass

    def _setup_watchdog(self, axis):
        if self.watchdog_timeout <= 0:
            axis.config.enable_watchdog = False
            return
        axis.config.watchdog_timeout = self.watchdog_timeout
        axis.watchdog_feed()
        axis.config.enable_watchdog = True

    def _watchdog_loop(self):
        import time
        last_ok = None
        last_log = 0.0
        while not self._wd_stop.wait(0.1):
            odrv = self.odrv
            if odrv is None or self.watchdog_timeout <= 0:
                last_ok = None
                continue
            t0 = time.monotonic()
            try:
                odrv.axis0.watchdog_feed()
                odrv.axis1.watchdog_feed()
                now = time.monotonic()
                gap = (now - last_ok) if last_ok else 0.0
                if gap > 0.3 or now - t0 > 0.1:
                    self.get_logger().warning(
                        f'watchdog feed slow: gap {gap:.3f} s, call {now - t0:.3f} s'
                    )
                last_ok = now
            except Exception as exc:
                if time.monotonic() - last_log > 1.0:
                    last_log = time.monotonic()
                    self.get_logger().error(
                        f'watchdog feed failed: {type(exc).__name__}: {exc!r}'
                    )

    def check_axis_state(self):
        # log once per second if an axis is not in closed loop, with its error codes
        if self.odrv is None:
            return
        try:
            for name, axis in (('left/axis0', self.odrv.axis0), ('right/axis1', self.odrv.axis1)):
                if self.status_log:
                    self.get_logger().info(
                        f'{name} state={axis.current_state} input_vel={axis.controller.input_vel:.2f} '
                        f'vel_est={axis.encoder.vel_estimate:.2f} pos={axis.encoder.pos_estimate:.2f} '
                        f'Iq_set={axis.motor.current_control.Iq_setpoint:.2f} '
                        f'Iq={axis.motor.current_control.Iq_measured:.2f} '
                        f'vel_gain={axis.controller.config.vel_gain:.3f} '
                        f'vel_int_gain={axis.controller.config.vel_integrator_gain:.3f} '
                        f'cur_lim={axis.motor.config.current_lim:.1f}'
                    )
                if (axis.current_state != AXIS_STATE_CLOSED_LOOP_CONTROL
                        and self.desired_state != 'idle'):
                    self.get_logger().warning(
                        f'{name} not in closed loop: state={axis.current_state} '
                        f'axis_err={hex(axis.error)} motor_err={hex(axis.motor.error)} '
                        f'enc_err={hex(axis.encoder.error)} ctrl_err={hex(axis.controller.error)}'
                    )
            self._update_state()
        except Exception as exc:
            self._lost(exc)

    def _lost(self, exc):
        # USB dropped (EMI, cable): forget the object, the reconnect timer finds it again;
        # the ODrive watchdog has already put the motors in idle
        self.get_logger().error(f'ODrive connection lost: {exc}; reconnecting')
        self.odrv = None
        self._last_vel = {}
        self._publish_state('disconnected')

    def _ignore_idle_command(self):
        if self.desired_state != 'idle':
            return False
        now = time.monotonic()
        if self._last_idle_cmd_log is None or now - self._last_idle_cmd_log >= 5.0:
            self._last_idle_cmd_log = now
            self.get_logger().info('ODrive is idle; ignoring wheel cmd_vel')
        return True

    def _set_wheel_velocity(self, axis, linear, direction):
        if self.odrv is None or self.desired_state == 'idle':
            return
        counts = linear_to_counts(
            linear, self.wheel_radius, direction, self.max_wheel_velocity,
            self.counts_per_rev,
        )
        # write only when the value changes: the bridge repeats commands at 20 Hz
        if self._last_vel.get(id(axis)) == counts:
            return
        try:
            axis.controller.input_vel = counts
            self._last_vel[id(axis)] = counts
        except Exception as exc:
            self._lost(exc)

    def left_wheel_callback(self, msg):
        if self._ignore_idle_command():
            return
        direction = float(self.get_parameter('left_wheel/direction').value)
        try:
            axis = self.odrv.axis0 if self.odrv else None
        except Exception as exc:
            self._lost(exc)
            return
        self._set_wheel_velocity(axis, msg.data, direction)

    def right_wheel_callback(self, msg):
        if self._ignore_idle_command():
            return
        direction = float(self.get_parameter('right_wheel/direction').value)
        try:
            axis = self.odrv.axis1 if self.odrv else None
        except Exception as exc:
            self._lost(exc)
            return
        self._set_wheel_velocity(axis, msg.data, direction)

    def publish_sensor_data(self):
        if self.odrv is None:
            return
        try:
            self._read_and_publish()
        except Exception as exc:
            self._lost(exc)

    def _read_and_publish(self):
        left_multiplier = float(self.get_parameter('left_wheel/encoder/multiplier').value)
        right_multiplier = float(self.get_parameter('right_wheel/encoder/multiplier').value)
        left_position = self.odrv.axis0.encoder.pos_estimate * left_multiplier
        right_position = self.odrv.axis1.encoder.pos_estimate * right_multiplier
        self.left_encoder_pub.publish(Float32(data=left_position))
        self.right_encoder_pub.publish(Float32(data=right_position))

    def publish_temperatures(self):
        if self.odrv is None:
            return
        try:
            left_temp = float(self.odrv.axis0.fet_thermistor.temperature)
            right_temp = float(self.odrv.axis1.fet_thermistor.temperature)
            self.left_temp_pub.publish(Float32(data=left_temp))
            self.right_temp_pub.publish(Float32(data=right_temp))
        except Exception as exc:
            self._lost(exc)

    def publish_battery_voltage(self):
        if self.odrv is None:
            return
        try:
            self.battery_pub.publish(Float32(data=float(self.odrv.vbus_voltage)))
        except Exception as exc:
            self._lost(exc)

    def stop(self):
        self._wd_stop.set()
        if self._wd_thread.is_alive():
            self._wd_thread.join(timeout=0.2)
        if self.odrv is not None:
            try:
                self.odrv.axis0.controller.input_vel = 0.0
                self.odrv.axis1.controller.input_vel = 0.0
            except Exception:
                pass

    def idle_callback(self, request, response):
        # keep the USB connection: encoders and odometry continue while idle
        self.desired_state = 'idle'
        self._last_vel = {}
        if self.odrv is None:
            response.success = False
            response.message = 'ODrive is disconnected; idle will apply on reconnect.'
            self.get_logger().warning(response.message)
            return response
        try:
            errors = []
            # try both axes even if one fails
            for name, axis in (('left/axis0', self.odrv.axis0), ('right/axis1', self.odrv.axis1)):
                try:
                    axis.controller.input_vel = 0.0
                except Exception as exc:
                    errors.append(f'{name} input_vel: {exc}')
                try:
                    axis.requested_state = AXIS_STATE_IDLE
                except Exception as exc:
                    errors.append(f'{name} idle: {exc}')
            ok = self._wait_for_state(AXIS_STATE_IDLE)
            self._update_state()
            response.success = bool(ok and not errors)
            if response.success:
                response.message = 'ODrive idle; USB connected, wheel commands ignored.'
                self.get_logger().info(response.message)
            else:
                response.message = 'ODrive idle not confirmed: ' + self._axis_errors()
                if errors:
                    response.message += '; ' + '; '.join(errors)
                self.get_logger().error(response.message)
        except Exception as exc:
            response.success = False
            response.message = f'ODrive idle failed: {exc}'
            self.get_logger().error(response.message)
            self._lost(exc)
        return response

    def detach_odrive_callback(self, request, response):
        # alias kept for existing clients
        return self.idle_callback(request, response)

    def closed_loop_callback(self, request, response):
        previous_state = self.desired_state
        self._last_vel = {}
        if self.odrv is None:
            self.desired_state = 'closed_loop'
            response.success = False
            response.message = 'ODrive is disconnected; closed loop will apply on reconnect.'
            self.get_logger().warning(response.message)
            return response
        try:
            for axis in (self.odrv.axis0, self.odrv.axis1):
                axis.controller.input_vel = 0.0
                axis.config.enable_watchdog = False
            for axis in (self.odrv.axis0, self.odrv.axis1):
                self._clear_axis_errors(axis)
                axis.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
                self._setup_watchdog(axis)
            for axis in (self.odrv.axis0, self.odrv.axis1):
                axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
            ok = self._wait_for_state(AXIS_STATE_CLOSED_LOOP_CONTROL)
            if ok:
                self.desired_state = 'closed_loop'
                response.success = True
                response.message = 'ODrive closed loop; both axes active with zero velocity.'
                self.get_logger().info(response.message)
            else:
                response.success = False
                response.message = 'ODrive closed loop not confirmed: ' + self._axis_errors()
                if previous_state == 'idle':
                    # do not leave one wheel active if the other axis failed
                    for axis in (self.odrv.axis0, self.odrv.axis1):
                        axis.controller.input_vel = 0.0
                        axis.requested_state = AXIS_STATE_IDLE
                    self._wait_for_state(AXIS_STATE_IDLE)
                    response.message += '; returned both axes to idle'
                self.get_logger().error(response.message)
            self._update_state()
        except Exception as exc:
            response.success = False
            response.message = f'ODrive closed loop failed: {exc}'
            self.get_logger().error(response.message)
            self._lost(exc)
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
