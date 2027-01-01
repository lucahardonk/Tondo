"""ROS 2 node that reads the Tondo charger monitor (Arduino) over serial.

Reads the NMEA-style ``$CHG`` / ``$ID`` frames, converts the raw ADC readings
to volts / amperes and publishes battery, charging, raw and diagnostic topics.
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

try:
    from rclpy.exceptions import ExternalShutdownException
    _SHUTDOWN_ERRORS = (KeyboardInterrupt, ExternalShutdownException)
except ImportError:  # pragma: no cover - older rclpy
    _SHUTDOWN_ERRORS = (KeyboardInterrupt,)

import serial
from serial import SerialException

from std_msgs.msg import Bool, Float32MultiArray
from sensor_msgs.msg import BatteryState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from . import protocol
from .protocol import ChargerFrame, ChargingDetector, IdFrame, LineBuffer, ProtocolError

DEFAULT_PORT = '/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0'
DEFAULT_BAUD = 115200
EXPECTED_ID = 'tondo_charger_monitor'

STALE_S = 2.0          # no valid data for this long -> STALE / not charging
ID_RETRY_S = 1.0       # re-request ID shortly after open (Arduino resets on open)
ID_PERIOD_S = 5.0      # periodic ID request period
DIAG_PERIOD_S = 1.0    # diagnostics at 1 Hz
DATA_PERIOD_S = 1.0    # data topics at 1 Hz (default)
BACKOFF_MIN_S = 1.0
BACKOFF_MAX_S = 10.0
READ_TIMEOUT_S = 0.5   # short read timeout in the serial thread
WRITE_TIMEOUT_S = 1.0  # bound ID-request writes so a hung port cannot block
NO_DATA_S = 5.0        # reconnect after this long without any data
NO_DATA_WARN_S = 5.0   # warn after this long without a valid frame
ID_WARN_PERIOD_S = 10.0  # throttle for the no-ID / no-data warnings
NAN = float('nan')


class TondoChargerNode(Node):
    """Node that owns the serial reader thread and the publishers/timers."""

    def __init__(self, port: str, baud: int, cli_port: str = None,
                 dry_run: bool = False, verbose: bool = False):
        super().__init__('tondo_charger_node')

        self.declare_parameter('port', port)
        self.declare_parameter('baud', baud)
        self.declare_parameter('acs712_sensitivity_v_per_a', 0.100)
        self.declare_parameter('acs712_zero_v', 2.5)
        self.declare_parameter('adc_vref', 5.0)
        # Legacy relay sketch converted A1 as voltage = adc / 1024 * 30 + 1.1;
        # with the current adc/1023*vref*scale+offset form that is scale=30/1024*1023/5.
        self.declare_parameter('batt_scale', 5.994140625)
        self.declare_parameter('batt_offset', 1.1)
        # No recorded charger conversion exists: assume the charger divider
        # matches the battery divider (same scale/offset).
        self.declare_parameter('charger_scale', 5.994140625)
        self.declare_parameter('charger_offset', 1.1)
        self.declare_parameter('charging_source', 'voltage')
        self.declare_parameter('charging_threshold_v', 20.0)
        self.declare_parameter('charging_current_threshold_a', 0.1)
        self.declare_parameter('charging_hysteresis_v', 1.0)
        self.declare_parameter('charging_hysteresis_a', 0.05)
        self.declare_parameter('charging_debounce_s', 1.0)
        self.declare_parameter('battery_publish_rate', 1.0 / DATA_PERIOD_S)
        battery_rate = float(self.get_parameter('battery_publish_rate').value)
        if not math.isfinite(battery_rate) or battery_rate <= 0.0:
            raise ValueError('battery_publish_rate must be finite and > 0')

        # The CLI --port flag overrides the ROS parameter when given.
        self._port = cli_port if cli_port else self.get_parameter('port').value
        self._baud = int(self.get_parameter('baud').value)
        self._v_per_a = float(self.get_parameter('acs712_sensitivity_v_per_a').value)
        if self._v_per_a == 0.0:
            raise ValueError('acs712_sensitivity_v_per_a must not be zero')
        self._zero_v = float(self.get_parameter('acs712_zero_v').value)
        self._vref = float(self.get_parameter('adc_vref').value)
        self._batt_scale = float(self.get_parameter('batt_scale').value)
        self._batt_offset = float(self.get_parameter('batt_offset').value)
        self._charger_scale = float(self.get_parameter('charger_scale').value)
        self._charger_offset = float(self.get_parameter('charger_offset').value)
        self._chg_v_thresh = float(self.get_parameter('charging_threshold_v').value)
        self._chg_a_thresh = float(self.get_parameter('charging_current_threshold_a').value)
        # Invalid detection parameters (unknown source, negative
        # hysteresis/debounce) raise ValueError here, at node construction.
        self._detector = ChargingDetector(
            source=str(self.get_parameter('charging_source').value),
            voltage_threshold=self._chg_v_thresh,
            current_threshold=self._chg_a_thresh,
            hysteresis_v=float(self.get_parameter('charging_hysteresis_v').value),
            hysteresis_a=float(self.get_parameter('charging_hysteresis_a').value),
            debounce_s=float(self.get_parameter('charging_debounce_s').value),
        )

        self._dry_run = dry_run
        self._verbose = verbose
        if verbose:
            # --verbose must actually show every frame: debug is hidden by default.
            from rclpy.logging import LoggingSeverity
            self.get_logger().set_level(LoggingSeverity.DEBUG)

        # Shared state (protected by self._lock), written by the serial thread.
        self._lock = threading.Lock()
        self._connected = False
        self._firmware_id = None
        self._id_ok = False
        self._last_frame = None
        self._last_valid_time = None
        self._opened_time = None
        self._valid_count = 0
        self._invalid_count = 0
        self._opens = 0
        self._charging = False   # stored ChargingDetector state

        self._stop_event = threading.Event()
        self._serial_thread = None
        self._backoff = BACKOFF_MIN_S    # reset only after a valid frame
        self._last_logged_id = None      # throttle: log ID identification only on change
        self._last_no_data_warn = None   # monotonic time of last no-data warning

        self._pub_battery = None
        self._pub_battery_alias = None
        self._pub_charging = None
        self._pub_raw = None
        self._pub_diag = None
        if not dry_run:
            qos = QoSProfile(depth=10,
                             reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
            # Latched so late subscribers receive the last charging state.
            charging_qos = QoSProfile(depth=1,
                                      reliability=ReliabilityPolicy.RELIABLE,
                                      history=HistoryPolicy.KEEP_LAST,
                                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._pub_battery = self.create_publisher(BatteryState, '/battery_state', qos)
            self._pub_battery_alias = self.create_publisher(BatteryState, '/charger/battery_state', qos)
            self._pub_charging = self.create_publisher(Bool, '/charger/charging', charging_qos)
            self._pub_raw = self.create_publisher(Float32MultiArray, '/charger/raw', qos)
            self._pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', qos)
            # Latched: late subscribers get the initial state immediately.
            self._publish_charging(False)
            self.create_timer(1.0 / battery_rate, self._publish_data)
            self.create_timer(DIAG_PERIOD_S, self._publish_diag)

        self.get_logger().info(
            'TondoChargerNode: port=%s baud=%d dry_run=%s' % (self._port, self._baud, dry_run))
        # The serial thread runs in both modes; dry run just skips publishing.
        self._serial_thread = threading.Thread(target=self._serial_loop, name='tondo-serial', daemon=True)
        self._serial_thread.start()

    # ------------------------------------------------------------------ #
    # Serial I/O (background thread)
    # ------------------------------------------------------------------ #

    def _open_serial(self):
        kwargs = dict(timeout=READ_TIMEOUT_S, write_timeout=WRITE_TIMEOUT_S)
        try:
            return serial.Serial(self._port, self._baud, exclusive=True, **kwargs)
        except TypeError:
            # exclusive kwarg not supported on this platform.
            return serial.Serial(self._port, self._baud, **kwargs)

    def _send_id_request(self, ser) -> None:
        try:
            ser.write(b'?')
            ser.flush()
        except (SerialException, OSError) as exc:
            self.get_logger().warn('ID request failed: %s' % exc)

    def _serial_loop(self) -> None:
        while not self._stop_event.is_set():
            ser = None
            try:
                ser = self._open_serial()
                with self._lock:
                    self._connected = True
                    self._opened_time = time.monotonic()
                    self._opens += 1
                self.get_logger().info('serial port opened: %s' % self._port)
                # Request identity, then again shortly after (Arduino resets on open).
                self._send_id_request(ser)
                self._stop_event.wait(ID_RETRY_S)
                if not self._stop_event.is_set():
                    self._send_id_request(ser)

                buf = LineBuffer()
                last_id_req = time.monotonic()
                last_data_time = time.monotonic()
                while not self._stop_event.is_set():
                    if time.monotonic() - last_id_req >= ID_PERIOD_S:
                        self._send_id_request(ser)
                        last_id_req = time.monotonic()
                    try:
                        # Read only what is available; an empty result is a
                        # normal timeout, not a disconnect.
                        waiting = ser.in_waiting
                        data = ser.read(min(waiting, 256)) if waiting else ser.read(1)
                    except (SerialException, OSError) as exc:
                        self.get_logger().warn('serial read error: %s' % exc)
                        break
                    if not data:
                        now = time.monotonic()
                        if not os.path.exists(self._port):
                            self.get_logger().warn('port %s disappeared (unplugged?)' % self._port)
                            break
                        if now - last_data_time >= NO_DATA_S:
                            self.get_logger().warn('no data for %.0f s, reconnecting' % NO_DATA_S)
                            break
                        continue
                    last_data_time = time.monotonic()
                    for line in buf.feed(data):
                        self._handle_line(line)
            except (SerialException, OSError) as exc:
                self.get_logger().warn('serial open error: %s' % exc)
            finally:
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:  # noqa: BLE001 - best effort close
                        pass
            if self._stop_event.is_set():
                break
            # Drop stale state so old data/identity is not republished after a
            # disconnect; the data timer will publish charging=False on its own.
            with self._lock:
                self._connected = False
                self._firmware_id = None
                self._id_ok = False
                self._last_frame = None
                self._last_valid_time = None
                self._opened_time = None
                self._detector.reset()
                self._charging = False
            self.get_logger().info('reconnecting in %.1f s' % self._backoff)
            self._stop_event.wait(self._backoff)
            self._backoff = min(self._backoff * 2, BACKOFF_MAX_S)

    def _handle_line(self, line: str) -> None:
        try:
            frame = protocol.parse_line(line)
        except ValueError as exc:
            # ProtocolError is a ValueError; also covers any encoding error.
            with self._lock:
                self._invalid_count += 1
            if self._verbose:
                self.get_logger().debug('invalid line %r: %s' % (line, exc))
            return
        if isinstance(frame, IdFrame):
            with self._lock:
                self._firmware_id = frame.name
                self._id_ok = (frame.name == EXPECTED_ID)
            # ID is requested every few seconds: log identification only on change.
            if frame.name != self._last_logged_id:
                self._last_logged_id = frame.name
                if frame.name == EXPECTED_ID:
                    self.get_logger().info('identified firmware %s %s' % (frame.name, frame.version))
                else:
                    self.get_logger().warn(
                        'unexpected firmware id %r (expected %r); data may be invalid'
                        % (frame.name, EXPECTED_ID))
            return
        # ChargerFrame: a valid frame means the link is healthy, so reset backoff.
        # The detector is updated once per valid frame; publishing uses the
        # stored result so ROS timers and dry-run output always agree.
        now = time.monotonic()
        batt_v = protocol.adc_to_voltage(frame.a1, self._vref, self._batt_scale, self._batt_offset)
        chg_v = protocol.adc_to_voltage(frame.a2, self._vref, self._charger_scale, self._charger_offset)
        cur_a = protocol.adc_to_current(frame.a0, self._vref, self._zero_v, self._v_per_a)
        with self._lock:
            self._valid_count += 1
            self._last_frame = frame
            self._last_valid_time = now
            self._backoff = BACKOFF_MIN_S
            self._detector.update(chg_v, cur_a, now)
            self._charging = self._detector.state
        if self._dry_run:
            self._print_frame(frame, batt_v, chg_v, cur_a)
        elif self._verbose:
            self.get_logger().debug('CHG seq=%d a0=%.2f a1=%.2f a2=%.2f'
                                    % (frame.seq, frame.a0, frame.a1, frame.a2))

    def _print_frame(self, frame: ChargerFrame, batt_v: float, chg_v: float,
                     cur_a: float) -> None:
        with self._lock:
            charging = self._charging
        # Raw ADC values plus pin voltages (before the divider scale) for
        # multimeter calibration.
        pin_a0 = frame.a0 / 1023.0 * self._vref
        pin_a1 = frame.a1 / 1023.0 * self._vref
        pin_a2 = frame.a2 / 1023.0 * self._vref
        print('seq=%d a0=%.2f a1=%.2f a2=%.2f pin_a0=%.3fV pin_a1=%.3fV pin_a2=%.3fV '
              'batt=%.3fV charger=%.3fV current=%.3fA charging=%s'
              % (frame.seq, frame.a0, frame.a1, frame.a2,
                 pin_a0, pin_a1, pin_a2, batt_v, chg_v, cur_a, charging), flush=True)

    # ------------------------------------------------------------------ #
    # Publishing (ROS timers)
    # ------------------------------------------------------------------ #

    def _snapshot(self):
        with self._lock:
            return {
                'connected': self._connected,
                'firmware_id': self._firmware_id,
                'id_ok': self._id_ok,
                'last_frame': self._last_frame,
                'last_valid_time': self._last_valid_time,
                'opened_time': self._opened_time,
                'valid_count': self._valid_count,
                'invalid_count': self._invalid_count,
                'opens': self._opens,
                'charging': self._charging,
            }

    def _publish_data(self) -> None:
        try:
            snap = self._snapshot()
            now = time.monotonic()
            fresh = (snap['last_frame'] is not None and snap['last_valid_time'] is not None
                     and (now - snap['last_valid_time']) <= STALE_S)
            if not fresh:
                # Stale or disconnected: reset the detector so no pending
                # change survives the gap. Re-check freshness under the lock
                # so a frame that arrived after the snapshot is not discarded.
                with self._lock:
                    now = time.monotonic()
                    fresh = (self._last_frame is not None
                             and self._last_valid_time is not None
                             and (now - self._last_valid_time) <= STALE_S)
                    if not fresh:
                        self._detector.reset()
                        self._charging = False
                        self._publish_charging(False)
                        return
                snap = self._snapshot()
            self._publish_frame(snap['last_frame'], snap['charging'])
        except Exception as exc:  # noqa: BLE001 - never let a timer kill the node
            self.get_logger().debug('publish data failed (shutting down?): %s' % exc)

    def _publish_frame(self, frame: ChargerFrame, charging: bool) -> None:
        batt_v = protocol.adc_to_voltage(frame.a1, self._vref, self._batt_scale, self._batt_offset)
        chg_v = protocol.adc_to_voltage(frame.a2, self._vref, self._charger_scale, self._charger_offset)
        cur_a = protocol.adc_to_current(frame.a0, self._vref, self._zero_v, self._v_per_a)

        stamp = self.get_clock().now().to_msg()

        self._pub_raw.publish(Float32MultiArray(data=[float(frame.seq), frame.a0, frame.a1, frame.a2]))

        bat = BatteryState()
        bat.header.stamp = stamp
        bat.header.frame_id = 'battery'
        bat.voltage = batt_v
        bat.current = cur_a
        bat.present = True
        bat.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                   else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        bat.temperature = NAN
        bat.charge = NAN
        bat.capacity = NAN
        bat.design_capacity = NAN
        bat.percentage = NAN
        bat.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        bat.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        self._pub_battery.publish(bat)
        self._pub_battery_alias.publish(bat)

        self._publish_charging(charging)

    def _publish_charging(self, value: bool) -> None:
        if self._pub_charging is not None:
            self._pub_charging.publish(Bool(data=bool(value)))

    def _publish_diag(self) -> None:
        try:
            self._publish_diag_locked()
        except Exception as exc:  # noqa: BLE001 - never let a timer kill the node
            self.get_logger().debug('publish diag failed (shutting down?): %s' % exc)

    def _publish_diag_locked(self) -> None:
        snap = self._snapshot()
        now = time.monotonic()
        stale = (not snap['connected']) or (snap['last_valid_time'] is None) \
            or (now - snap['last_valid_time']) > STALE_S

        # Throttled warning: no valid data for a while. The old firmware sends
        # plain CSV lines and no $ID, so also flag the missing/odd identity.
        # Until the first valid frame arrives, use the open time as the
        # reference so the warning is not emitted immediately after open.
        ref_time = snap['last_valid_time']
        if ref_time is None:
            ref_time = snap['opened_time']
        if snap['connected'] and ref_time is not None \
                and now - ref_time > NO_DATA_WARN_S:
            if self._last_no_data_warn is None \
                    or now - self._last_no_data_warn >= ID_WARN_PERIOD_S:
                self._last_no_data_warn = now
                self.get_logger().warn(
                    'no valid $CHG data for >%.0f s (id_ok=%s); '
                    'old firmware sends plain CSV lines and no $ID'
                    % (NO_DATA_WARN_S, snap['id_ok']))

        status = DiagnosticStatus()
        status.name = 'tondo_charger'
        status.hardware_id = str(self._port)
        if not snap['connected']:
            status.level = DiagnosticStatus.ERROR
            status.message = 'disconnected'
        elif stale:
            status.level = DiagnosticStatus.ERROR
            status.message = 'stale: no valid data'
        elif not snap['id_ok']:
            status.level = DiagnosticStatus.WARN
            status.message = 'unexpected firmware id'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'ok'
        status.values = [
            KeyValue(key='connected', value=str(snap['connected'])),
            KeyValue(key='firmware_id', value=snap['firmware_id'] or 'unknown'),
            KeyValue(key='id_ok', value=str(snap['id_ok'])),
            KeyValue(key='valid_frames', value=str(snap['valid_count'])),
            KeyValue(key='invalid_frames', value=str(snap['invalid_count'])),
            KeyValue(key='reconnects', value=str(max(0, snap['opens'] - 1))),
            KeyValue(key='stale', value=str(stale)),
        ]

        if self._pub_diag is None:
            return
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(status)
        self._pub_diag.publish(arr)

    # ------------------------------------------------------------------ #
    # Lifecycle
    # ------------------------------------------------------------------ #

    def stop(self) -> None:
        self._stop_event.set()
        if self._serial_thread is not None:
            self._serial_thread.join(timeout=2.0)
            self._serial_thread = None
        # Best-effort final publish so the latched state is false on shutdown.
        if not self._dry_run:
            try:
                if rclpy.ok():
                    self._publish_charging(False)
            except Exception:  # noqa: BLE001 - shutting down, never raise
                pass
        self.get_logger().info('serial thread stopped')


def _build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Tondo charger monitor ROS 2 node',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--port', default=None,
                        help='serial port path (default: the by-id CH340 path)')
    parser.add_argument('--dry-run', action='store_true',
                        help='print parsed/converted values; do not create ROS publishers')
    parser.add_argument('--verbose', action='store_true',
                        help='log every valid frame')
    return parser


def main(argv=None) -> int:
    if argv is None:
        argv = sys.argv[1:]
    # Split ROS arguments so argparse never chokes on --ros-args / -p name:=value.
    ros_cli_args = []
    cli_args = list(argv)
    if '--ros-args' in cli_args:
        idx = cli_args.index('--ros-args')
        ros_cli_args = cli_args[idx:]
        cli_args = cli_args[:idx]
    args = _build_arg_parser().parse_args(cli_args)

    rclpy.init(args=ros_cli_args)

    port = args.port if args.port else DEFAULT_PORT
    node = TondoChargerNode(port=port, baud=DEFAULT_BAUD, cli_port=args.port,
                            dry_run=args.dry_run, verbose=args.verbose)

    # rclpy may install its own signal handlers; make sure we still observe
    # SIGINT/SIGTERM so the read loop exits and the port is closed. The handler
    # must only set the event (no logging, no join) to avoid deadlock risk;
    # all cleanup happens in the finally block below.
    stop = threading.Event()

    def _on_signal(_signum, _frame):
        stop.set()

    try:
        signal.signal(signal.SIGINT, _on_signal)
        signal.signal(signal.SIGTERM, _on_signal)
    except (ValueError, RuntimeError):
        # Not on the main thread or handler already replaced; rely on stop().
        pass

    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except _SHUTDOWN_ERRORS:
        # KeyboardInterrupt, or rclpy's ExternalShutdownException when the
        # context is shut down from a (possibly rclpy-installed) signal path.
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
