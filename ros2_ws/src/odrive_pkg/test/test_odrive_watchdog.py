"""Mock-only regression tests for the ODrive watchdog lifecycle."""

import threading
import time
from types import SimpleNamespace

from odrive_pkg.odrive_vel_control_node import ODriveVelocityController


class FakeAxis:
    def __init__(self):
        self.feeds = 0
        self.requested_states = []
        self.controller = SimpleNamespace(input_vel=1.0)

    def watchdog_feed(self):
        self.feeds += 1


class FakeODrive:
    def __init__(self):
        self.axis0 = FakeAxis()
        self.axis1 = FakeAxis()


def make_controller():
    controller = ODriveVelocityController.__new__(ODriveVelocityController)
    controller.odrv = FakeODrive()
    controller.watchdog_timeout = 0.5
    controller.desired_state = 'idle'
    controller._wd_stop = threading.Event()
    return controller


def test_feeder_only_feeds_without_changing_motor_state():
    controller = make_controller()
    requested_states = list(controller.odrv.axis0.requested_states)

    controller._wd_stop.set()
    controller._watchdog_loop()

    assert controller.odrv.axis0.feeds == 0
    assert controller.odrv.axis0.requested_states == requested_states


def test_stop_stops_feeder_and_zeroes_velocity():
    controller = make_controller()
    controller._wd_thread = threading.Thread(target=controller._watchdog_loop)
    controller._wd_thread.start()
    time.sleep(0.15)
    feeds_before_stop = controller.odrv.axis0.feeds
    assert feeds_before_stop > 0

    controller.stop()
    feeds_after_stop = controller.odrv.axis0.feeds
    time.sleep(0.15)

    assert not controller._wd_thread.is_alive()
    assert controller.odrv.axis0.feeds == feeds_after_stop
    assert controller.odrv.axis0.controller.input_vel == 0.0
    assert controller.odrv.axis0.requested_states == []
    assert feeds_after_stop >= feeds_before_stop
