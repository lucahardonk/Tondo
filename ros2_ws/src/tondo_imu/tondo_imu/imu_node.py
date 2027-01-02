"""
ROS 2 Jazzy node for the Yahboom 10-axis IMU module (USB serial).

Publishes:
    /imu/data     sensor_msgs/msg/Imu          (orientation, angular velocity,
                                                linear acceleration in m/s^2)
    /imu/mag      sensor_msgs/msg/MagneticField (Tesla)
    /imu/pressure sensor_msgs/msg/FluidPressure (Pascal)

Reconnects automatically when the device is unplugged or absent at startup,
detects a stalled stream, and shuts down cleanly on SIGINT/SIGTERM.

The serial protocol lives in tondo_imu.protocol (pure Python, no ROS imports)
so it can be unit-tested without a ROS graph.
"""

import math
import signal
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import FluidPressure, Imu, MagneticField

try:
    import serial
    from serial.serialutil import SerialException
except ImportError:  # pragma: no cover - pyserial is an exec_depend
    serial = None
    SerialException = Exception

from . import protocol


class YahboomImuNode(Node):
    """Read the Yahboom IMU serial stream and publish ROS 2 messages."""

    def __init__(self):
        super().__init__('tondo_imu')

        default_port = '/dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0'
        self.declare_parameter('port', default_port)
        # Container mount of host /dev, used to follow USB re-enumeration.
        self.declare_parameter('dev_mount', '')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('rate', 100)  # module output rate, 10..100 Hz
        self.declare_parameter('mag_rate', 10)
        self.declare_parameter('pressure_rate', 10)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('set_rate', True)
        self.declare_parameter('reconnect_delay', 2.0)
        self.declare_parameter('stream_timeout', 3.0)
        # Sensible nonzero covariances (configurable 3x3 row-major lists).
        self.declare_parameter('orientation_covariance',
                               [0.01, 0.0, 0.0,
                                0.0, 0.01, 0.0,
                                0.0, 0.0, 0.01])
        # Gyro: 1e-4 (std 0.01 rad/s). Measured at rest 2027-01-02: firmware zeroes
        # the gyro when still, quantization 0.00107 rad/s; 0.01 rad/s covers slow drift.
        self.declare_parameter('angular_velocity_covariance',
                               [1e-4, 0.0, 0.0,
                                0.0, 1e-4, 0.0,
                                0.0, 0.0, 1e-4])
        self.declare_parameter('linear_acceleration_covariance',
                               [0.1, 0.0, 0.0,
                                0.0, 0.1, 0.0,
                                0.0, 0.0, 0.1])
        self.declare_parameter('magnetic_field_covariance',
                               [1e-8, 0.0, 0.0,
                                0.0, 1e-8, 0.0,
                                0.0, 0.0, 1e-8])
        self.declare_parameter('fluid_pressure_covariance', 100.0)

        self.port = self.get_parameter('port').value
        self.dev_mount = self.get_parameter('dev_mount').value
        self.baud = self.get_parameter('baud').value
        self.rate = self.get_parameter('rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.set_rate = self.get_parameter('set_rate').value
        self.reconnect_delay = self.get_parameter('reconnect_delay').value
        self.stream_timeout = self.get_parameter('stream_timeout').value

        self.imu_cov = list(self.get_parameter(
            'orientation_covariance').value)
        self.gyro_cov = list(self.get_parameter(
            'angular_velocity_covariance').value)
        self.accel_cov = list(self.get_parameter(
            'linear_acceleration_covariance').value)
        self.mag_cov = list(self.get_parameter(
            'magnetic_field_covariance').value)
        self.pressure_cov = float(self.get_parameter(
            'fluid_pressure_covariance').value)

        self._validate_covariances()
        if not 10 <= self.rate <= 100:
            raise ValueError('rate must be between 10 and 100 Hz')
        self.mag_rate = self.get_parameter('mag_rate').value
        self.pressure_rate = self.get_parameter('pressure_rate').value
        for name, value in (('mag_rate', self.mag_rate),
                            ('pressure_rate', self.pressure_rate)):
            if not 1 <= value <= 100:
                raise ValueError('%s must be between 1 and 100 Hz' % name)
        self._mag_acc = 0
        self._pressure_acc = 0

        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.mag_pub = self.create_publisher(MagneticField, '/imu/mag', 10)
        self.pressure_pub = self.create_publisher(
            FluidPressure, '/imu/pressure', 10)

        self._serial = None
        self._parser = protocol.FrameParser()
        self._raw = None       # latest raw report (accel/gyro/mag)
        self._quat = None      # latest quaternion (w, x, y, z)
        self._pressure = None  # latest barometer pressure [Pa]
        self._last_rx = 0.0
        self._stop_event = threading.Event()
        self._reader_thread = None
        self._warned_bad_frame = False

        self.get_logger().info(
            'tondo_imu starting: port=%s baud=%d rate=%d frame_id=%s'
            % (self.port, self.baud, self.rate, self.frame_id))
        self._reader_thread = threading.Thread(
            target=self._run, name='imu_serial_reader', daemon=True)
        self._reader_thread.start()

    # ------------------------------------------------------------------ setup

    def _validate_covariances(self):
        for name, value in (
                ('orientation_covariance', self.imu_cov),
                ('angular_velocity_covariance', self.gyro_cov),
                ('linear_acceleration_covariance', self.accel_cov),
                ('magnetic_field_covariance', self.mag_cov)):
            if len(value) != 9:
                raise ValueError('%s must have 9 elements' % name)

    # ------------------------------------------------------------- main loop

    def _run(self):
        """Reader thread: connect, read, publish, reconnect forever."""
        while not self._stop_event.is_set() and rclpy.ok():
            try:
                self._open()
            except (SerialException, OSError) as exc:
                self._close()
                self.get_logger().warn(
                    'IMU %s not available (%s); retrying in %.1f s'
                    % (self.port, exc, self.reconnect_delay))
                self._stop_event.wait(self.reconnect_delay)
                continue

            self.get_logger().info('IMU connected on %s' % self.port)
            try:
                self._read_loop()
            except (SerialException, OSError) as exc:
                self.get_logger().warn('IMU serial error: %s' % exc)
            except Exception as exc:  # keep the node alive on parser bugs
                self.get_logger().error('IMU reader error: %s' % exc)

            self._close()
            self.get_logger().warn(
                'IMU disconnected; reconnecting in %.1f s'
                % self.reconnect_delay)
            self._stop_event.wait(self.reconnect_delay)

        self.get_logger().info('IMU reader stopped')

    def _open(self):
        if serial is None:
            raise SerialException('pyserial is not installed')
        path = self.port
        if self.dev_mount and path.startswith('/dev/'):
            path = self.dev_mount.rstrip('/') + path[len('/dev'):]
        self._serial = serial.Serial(path, self.baud, timeout=0.5, exclusive=True)
        self._serial.reset_input_buffer()
        self._parser = protocol.FrameParser()
        self._raw = None
        self._quat = None
        self._pressure = None
        self._last_rx = time.monotonic()
        if self.set_rate:
            # Documented command only; does not change baud or start calibration.
            self._serial.write(protocol.set_report_rate(self.rate))
            self._serial.flush()
            self.get_logger().info('Requested module output rate %d Hz'
                                   % self.rate)

    def _close(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def _read_loop(self):
        while not self._stop_event.is_set() and rclpy.ok():
            # Return as soon as data arrives instead of waiting to fill 256 bytes.
            chunk = self._serial.read(1)
            if chunk:
                waiting = self._serial.in_waiting
                if waiting:
                    chunk += self._serial.read(min(waiting, 4096))
            now = time.monotonic()
            if chunk:
                self._last_rx = now
                self._handle_bytes(chunk)
            elif now - self._last_rx > self.stream_timeout:
                self.get_logger().warn(
                    'IMU stream stalled for %.1f s; reconnecting'
                    % (now - self._last_rx))
                return

    def _handle_bytes(self, chunk):
        frames = self._parser.feed(chunk)
        if self._parser.invalid_frames and not self._warned_bad_frame:
            self.get_logger().warn(
                'Invalid IMU frames detected (checksum/length); '
                'resynchronizing')
            self._warned_bad_frame = True
        for func, data in frames:
            try:
                self._handle_frame(func, data)
            except protocol.ProtocolError as exc:
                self.get_logger().warn('Bad IMU frame: %s' % exc)

    # --------------------------------------------------------------- parsing

    def _handle_frame(self, func, data):
        sample = protocol.convert_frame(func, data)
        if sample is None:
            return
        kind = sample['type']
        if kind == 'raw':
            self._raw = sample
            self._mag_acc += self.mag_rate
            publish_mag = self._mag_acc >= self.rate
            if publish_mag:
                self._mag_acc = max(0, self._mag_acc - self.rate)
            self._publish(imu=self._quat is not None, mag=publish_mag)
        elif kind == 'quat':
            q = (sample['w'], sample['x'], sample['y'], sample['z'])
            norm = math.sqrt(sum(v * v for v in q))
            if not math.isfinite(norm) or norm < 1e-6:
                raise protocol.ProtocolError('invalid quaternion')
            first = self._quat is None
            self._quat = q
            if first and self._raw is not None:
                self._publish(imu=True)
        elif kind == 'baro':
            self._pressure = sample['pressure_pa']
            self._pressure_acc += self.pressure_rate
            if self._pressure_acc >= self.rate:
                self._pressure_acc = max(0, self._pressure_acc - self.rate)
                self._publish(pressure=True)

    def _publish(self, imu=False, mag=False, pressure=False):
        stamp = self.get_clock().now().to_msg()

        if imu and self._raw is not None and self._quat is not None:
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id

            w, x, y, z = self._quat
            norm = math.sqrt(w * w + x * x + y * y + z * z)
            if norm < 1e-6:
                # Invalid quaternion: mark orientation as unknown.
                msg.orientation_covariance[0] = -1.0
            else:
                # ROS 2 Imu uses (x, y, z, w); the module sends (w, x, y, z).
                msg.orientation.x = x / norm
                msg.orientation.y = y / norm
                msg.orientation.z = z / norm
                msg.orientation.w = w / norm
                msg.orientation_covariance = self.imu_cov

            ax, ay, az = self._raw['accel_g']
            msg.linear_acceleration.x = ax * protocol.STANDARD_GRAVITY
            msg.linear_acceleration.y = ay * protocol.STANDARD_GRAVITY
            msg.linear_acceleration.z = az * protocol.STANDARD_GRAVITY
            msg.linear_acceleration_covariance = self.accel_cov

            gx, gy, gz = self._raw['gyro_rads']
            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz
            msg.angular_velocity_covariance = self.gyro_cov
            self.imu_pub.publish(msg)

        if mag and self._raw is not None:
            mag = MagneticField()
            mag.header.stamp = stamp
            mag.header.frame_id = self.frame_id
            mx, my, mz = self._raw['mag_ut']
            mag.magnetic_field.x = mx * protocol.MICROTESLA_TO_TESLA
            mag.magnetic_field.y = -my * protocol.MICROTESLA_TO_TESLA  # vendor ROS Y axis
            mag.magnetic_field.z = mz * protocol.MICROTESLA_TO_TESLA
            mag.magnetic_field_covariance = self.mag_cov
            self.mag_pub.publish(mag)

        if pressure and self._pressure is not None:
            pressure = FluidPressure()
            pressure.header.stamp = stamp
            pressure.header.frame_id = self.frame_id
            pressure.fluid_pressure = self._pressure
            pressure.variance = self.pressure_cov
            self.pressure_pub.publish(pressure)

    # ------------------------------------------------------------- shutdown

    def destroy_node(self):
        self._stop_event.set()
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=2.0)
        self._close()
        super().destroy_node()


def main(args=None):
    """Run the node and stop the serial reader before shutting down ROS."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()

    def handle_signal(signum, frame):
        stop.set()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)
    node = None
    try:
        node = YahboomImuNode()
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
