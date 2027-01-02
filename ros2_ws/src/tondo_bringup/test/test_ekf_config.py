"""Controlli statici del draft EKF, senza avviare il grafo ROS."""

from pathlib import Path
import unittest

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[2]


class EkfConfigTest(unittest.TestCase):
    def test_2d_inputs_and_single_odom_tf_owner(self):
        config = yaml.safe_load((PACKAGE / 'config' / 'ekf.yaml').read_text())
        params = config['ekf_filter_node']['ros__parameters']
        self.assertTrue(params['two_d_mode'])
        self.assertTrue(params['publish_tf'])
        self.assertEqual(params['base_link_frame'], 'base_footprint')
        self.assertEqual(params['world_frame'], 'odom')
        self.assertEqual(params['odom0'], '/odom')
        self.assertEqual(params['imu0'], '/imu/data')
        self.assertEqual(
            [i for i, enabled in enumerate(params['imu0_config']) if enabled],
            [11, 12, 13],
        )
        self.assertEqual(
            [i for i, enabled in enumerate(params['odom0_config']) if enabled],
            [6, 7],
        )
        self.assertEqual(params['frequency'], 100.0)
        self.assertTrue(params['predict_to_current_time'])
        self.assertTrue(params['imu0_remove_gravitational_acceleration'])

    def test_compose_ekf_is_profile_only(self):
        compose = yaml.safe_load((ROOT / 'docker' / 'compose.yaml').read_text())
        service = compose['services']['ekf']
        self.assertEqual(service['profiles'], ['ekf'])
        command = service['command']
        self.assertIn('ekf.launch.py', command)
        drive_command = compose['services']['diff_drive']['command']
        self.assertIn('publish_odom_tf:=${PUBLISH_ODOM_TF:-true}', drive_command)


if __name__ == '__main__':
    unittest.main()
