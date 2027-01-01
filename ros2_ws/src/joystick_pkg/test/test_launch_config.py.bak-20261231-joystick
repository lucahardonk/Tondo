"""Regression tests for the joystick launch configuration."""

from pathlib import Path


LAUNCH_PATH = Path(__file__).parents[1] / 'launch' / 'joystick_launch.py'


def test_joy_node_uses_jazzy_device_name_parameter():
    source = LAUNCH_PATH.read_text()

    assert "'device_name': joystick_device" in source
    assert "'dev': joystick_device" not in source
