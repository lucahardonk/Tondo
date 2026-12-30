"""Regression checks for the robot's topic, TF and device wiring."""

import os

import pytest

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
SRC_ROOT = os.path.abspath(os.path.join(PKG_ROOT, '..'))
REPO_ROOT = os.path.abspath(os.path.join(SRC_ROOT, '..', '..'))


def _read(*parts):
    with open(os.path.join(*parts), encoding='utf-8') as handle:
        return handle.read()


def test_robot_wires_navigation_through_mux_and_bridge():
    robot = _read(PKG_ROOT, 'launch', 'robot.launch.py')
    nav2 = _read(PKG_ROOT, 'launch', 'nav2.launch.py')
    assert 'twist_mux_node' in robot
    assert "'/cmd_vel/nav'" in nav2
    assert "'/diff_drive_controller/cmd_vel'" in robot


def test_real_robot_has_optional_rviz_and_no_zero_joint_publisher():
    display = _read(SRC_ROOT, 'tondo_description', 'launch', 'display.launch.py')
    assert 'rviz2' in display
    assert 'enable_rviz' in display
    assert 'joint_state_publisher' not in display


def test_stable_device_configuration_is_present():
    if not os.path.isfile(os.path.join(REPO_ROOT, 'docker', 'compose.yaml')):
        pytest.skip('repository configuration is not mounted in the package image')
    compose = _read(REPO_ROOT, 'docker', 'compose.yaml')
    rules = _read(REPO_ROOT, 'host', 'udev', '99-tondo.rules')
    env = _read(REPO_ROOT, '.env.example')
    expected = (
        'TONDO_LIDAR_DEVICE', 'TONDO_ODRIVE_DEVICE',
        'TONDO_JOYSTICK_DEVICE', 'TONDO_KINECT_DEVICE_INDEX',
    )
    for name in expected:
        assert name in compose
        assert name in env
    assert 'rplidar' in rules
    assert 'odrive' in rules
    assert 'tondo_joystick' in rules
