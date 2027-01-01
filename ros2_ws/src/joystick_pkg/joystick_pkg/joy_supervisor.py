#!/usr/bin/env python3
"""Supervise both joystick nodes and monitor /joy with one ROS subscriber."""

# The bind-mounted copy must precede an installed older package.
import glob  # noqa: E402
import os  # noqa: E402
from pathlib import Path  # noqa: E402
import signal  # noqa: E402
import subprocess  # noqa: E402
import sys  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))

from ament_index_python.packages import (  # noqa: E402
    get_package_share_directory,
)
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Joy  # noqa: E402


JOY_PARAMETERS = [
    '-p', 'device_id:=0', '-p', 'autorepeat_rate:=20.0',
]
DEADMAN_PARAMETERS = [
    '-p', 'deadman_button:=6', '-p', 'scale_linear:=1.0',
    '-p', 'scale_angular:=1.5', '-p', 'joy_topic:=/cmd_vel/joy',
    '-p', 'enable_topic:=/teleop/enable',
]


def executable(package, name):
    """Resolve a node directly, avoiding a ros2 run wrapper process."""
    return str(Path(get_package_share_directory(package)).parent.parent /
               'lib' / package / name)


def should_restart(js_present, age, timeout, joy_running, elapsed=None,
                   startup_grace=5.0):
    """Return whether a running joy node exceeded its stale/startup window."""
    if not js_present or not joy_running:
        return False
    if age is None:
        return elapsed is not None and elapsed > startup_grace
    return age > timeout


class JoyMonitor(Node):
    """One long-lived subscription; callbacks only record receipt times."""

    def __init__(self, supervisor):
        super().__init__('joy_reconnect_monitor')
        self.supervisor = supervisor
        self.create_subscription(Joy, '/joy', self.on_joy, 10)

    def on_joy(self, _message):
        self.supervisor.on_joy_message()


class JoySupervisor:
    def __init__(self, input_dir='/dev/input', topic='/joy', timeout=2.0,
                 startup_grace=5.0, poll_interval=0.5, restart_delay=1.0,
                 process_factory=subprocess.Popen, clock=time.monotonic,
                 node_factory=JoyMonitor):
        self.input_dir = input_dir
        self.topic = topic
        self.timeout = timeout
        self.startup_grace = startup_grace
        self.poll_interval = poll_interval
        self.restart_delay = restart_delay
        self.process_factory = process_factory
        self.clock = clock
        self.node_factory = node_factory
        self.joy = None
        self.deadman = None
        self.last_message = None
        self.started_at = None
        self.next_deadman_start = None
        self.stopping = threading.Event()
        self.lock = threading.Lock()

    def js_devices(self):
        return glob.glob(os.path.join(self.input_dir, 'js[0-9]*'))

    def start_process(self, command):
        # A separate process group lets cleanup reach every descendant.
        return self.process_factory(command, start_new_session=True)

    def start_joy(self):
        if self.stopping.is_set() or (self.joy and self.joy.poll() is None):
            return
        now = self.clock()
        with self.lock:
            self.last_message = None
            self.started_at = now
        print('[joy-supervisor] starting joy_node', flush=True)
        self.joy = self.start_process([
            executable('joy', 'joy_node'), '--ros-args', *JOY_PARAMETERS,
        ])

    def start_deadman(self):
        if self.stopping.is_set() or (self.deadman and self.deadman.poll() is None):
            return
        print('[joy-supervisor] starting diff_drive_joystick', flush=True)
        self.deadman = self.start_process([
            executable('joystick_pkg', 'diff_drive_joystick'), '--ros-args',
            *DEADMAN_PARAMETERS,
        ])

    def on_joy_message(self):
        with self.lock:
            self.last_message = self.clock()

    @staticmethod
    def stop_child(child):
        if child is None or child.poll() is not None:
            return
        try:
            os.killpg(child.pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait(timeout=5)

    def restart_joy(self):
        self.stop_child(self.joy)
        self.joy = None
        with self.lock:
            self.last_message = None
            self.started_at = None
        if not self.stopping.wait(self.restart_delay):
            self.start_joy()

    def spin_once(self):
        # rclpy.spin_once provides DDS discovery and callbacks without CLI processes.
        rclpy.spin_once(self.ros_node, timeout_sec=0)

    def run(self):
        rclpy.init()
        self.ros_node = self.node_factory(self)
        try:
            self.start_deadman()
            self.start_joy()
            while not self.stopping.is_set():
                self.spin_once()
                if self.joy is not None and self.joy.poll() is not None:
                    print(f'[joy-supervisor] joy_node exited '
                          f'({self.joy.returncode}); restarting', flush=True)
                    self.restart_joy()
                if self.deadman is not None and self.deadman.poll() is not None:
                    # Keep a delay even if a node repeatedly fails at startup.
                    print('[joy-supervisor] diff_drive_joystick exited; '
                          'restarting after delay', flush=True)
                    self.stop_child(self.deadman)
                    self.deadman = None
                    self.next_deadman_start = self.clock() + self.restart_delay
                if (self.deadman is None and self.next_deadman_start is not None
                        and self.clock() >= self.next_deadman_start):
                    self.start_deadman()
                    self.next_deadman_start = None

                with self.lock:
                    last_message = self.last_message
                    started_at = self.started_at
                now = self.clock()
                age = now - last_message if last_message is not None else None
                elapsed = now - started_at if started_at is not None else None
                if should_restart(bool(self.js_devices()), age, self.timeout,
                                  self.joy is not None and self.joy.poll() is None,
                                  elapsed, self.startup_grace):
                    reason = (f'/joy stale for {age:.1f}s' if age is not None
                              else f'no /joy message after {elapsed:.1f}s startup')
                    print(f'[joy-supervisor] {reason}; restarting joy_node', flush=True)
                    self.restart_joy()
                self.stopping.wait(self.poll_interval)
        finally:
            self.stopping.set()
            self.stop_child(self.joy)
            self.stop_child(self.deadman)
            self.ros_node.destroy_node()
            rclpy.shutdown()


def main():
    supervisor = JoySupervisor()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda _number, _frame: supervisor.stopping.set())
    try:
        supervisor.run()
    except KeyboardInterrupt:
        supervisor.stopping.set()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
