"""Regression tests for ROS 2 Jazzy message timestamp conversion."""

from pathlib import Path


SOURCE = (
    Path(__file__).resolve().parents[1]
    / 'diff_drive_bridge'
    / 'diff_drive_bridge.py'
)


def test_tf_and_published_message_stamps_are_ros_messages():
    source = SOURCE.read_text()
    for assignment in (
        'transform.header.stamp = current_time.to_msg()',
        'joint_state.header.stamp = current_time.to_msg()',
        'odom.header.stamp = current_time.to_msg()',
    ):
        assert assignment in source
