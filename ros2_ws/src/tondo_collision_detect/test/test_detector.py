"""Synthetic tests: no ROS graph or robot hardware required."""

import math
import unittest

from tondo_collision_detect.detector import CollisionDetector, DetectorConfig

G = 9.80665


class DetectorTest(unittest.TestCase):
    def setUp(self):
        self.detector = CollisionDetector(DetectorConfig(
            event_cooldown=0.0, stall_duration=0.2))
        self.detector.update_command(0.0, 0.2, 0.0)
        self.detector.update_odometry(0.0, 0.2, 0.0)

    def imu(self, time, acceleration=(0.0, 0.0, G), gyro=(0.0, 0.0, 0.0)):
        self.detector.update_command(time, 0.2, 0.0)
        self.detector.update_odometry(time, 0.2, 0.0)
        return self.detector.update_imu(time, acceleration, gyro)

    def test_normal_motion_and_gravity_do_not_trigger(self):
        self.assertIsNone(self.imu(0.01))
        self.assertIsNone(self.imu(0.02))

    def test_front_impact_reports_acceleration_and_direction(self):
        self.imu(0.01)
        event = self.imu(0.02, acceleration=(6.0, 0.0, G))
        self.assertIsNotNone(event)
        self.assertEqual(event.direction, 'front')
        self.assertEqual(event.kind, 'impact')
        self.assertFalse(event.expected_dock)
        self.assertGreaterEqual(event.intensity, 1.0)

    def test_lateral_impact_direction(self):
        self.imu(0.01)
        event = self.imu(0.02, acceleration=(0.0, 5.0, G))
        self.assertEqual(event.direction, 'left')

    def test_gyro_peak_is_an_impact_cue(self):
        self.imu(0.01)
        event = self.imu(0.02, gyro=(2.5, 0.0, 0.0))
        self.assertIsNotNone(event)
        self.assertEqual(event.kind, 'impact')

    def test_stall_needs_sustained_command_wheel_mismatch(self):
        for index in range(1, 20):
            time = index * 0.02
            self.detector.update_command(time, 0.2, 0.0)
            self.detector.update_odometry(time, 0.0, 0.0)
            event = self.detector.update_imu(time, (0.0, 0.0, G), (0.0, 0.0, 0.0))
        self.assertIsNotNone(event)
        self.assertEqual(event.kind, 'stall')

    def test_normal_acceleration_does_not_create_false_stall(self):
        for index in range(1, 20):
            time = index * 0.02
            self.detector.update_command(time, 0.2, 0.0)
            self.detector.update_odometry(time, 0.2, 0.0)
            self.assertIsNone(self.detector.update_imu(
                time, (0.0, 0.0, G), (0.0, 0.0, 0.0)))

    def test_reverse_dock_contact_is_expected_only_in_docking_mode(self):
        self.detector = CollisionDetector(DetectorConfig(
            event_cooldown=0.0, stall_duration=0.1, dock_allow_duration=3.0))
        self.detector.set_docking(True, 0.0)
        event = None
        for index in range(1, 20):
            time = index * 0.02
            self.detector.update_command(time, -0.2, 0.0)
            self.detector.update_odometry(time, 0.0, 0.0)
            event = self.detector.update_imu(
                time, (0.0, 0.0, G), (0.0, 0.0, 0.0))
        self.assertIsNotNone(event)
        self.assertEqual(event.direction, 'back')
        self.assertTrue(event.expected_dock)

    def test_same_contact_is_unexpected_outside_docking_mode(self):
        for index in range(1, 20):
            time = index * 0.02
            self.detector.update_command(time, -0.2, 0.0)
            self.detector.update_odometry(time, 0.0, 0.0)
            event = self.detector.update_imu(
                time, (0.0, 0.0, G), (0.0, 0.0, 0.0))
        self.assertFalse(event.expected_dock)

    def test_stale_input_is_rejected(self):
        self.detector.update_imu(0.01, (0.0, 0.0, G), (0.0, 0.0, 0.0))
        event = self.detector.update_imu(2.0, (8.0, 0.0, G), (0.0, 0.0, 0.0))
        self.assertIsNone(event)
        self.assertEqual(self.detector.metrics.rejected_stale_samples, 1)

    def test_metrics_count_classified_events(self):
        self.imu(0.01)
        self.imu(0.02, acceleration=(6.0, 0.0, G))
        self.assertEqual(self.detector.metrics.unexpected_events, 1)
        self.assertEqual(self.detector.metrics.events, 1)


if __name__ == '__main__':
    unittest.main()
