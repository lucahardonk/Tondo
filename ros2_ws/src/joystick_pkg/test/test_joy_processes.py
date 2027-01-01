import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import unittest


SUPERVISOR = Path(__file__).parents[1] / 'joystick_pkg' / 'joy_supervisor.py'


def load_supervisor():
    spec = importlib.util.spec_from_file_location('joy_supervisor_process', SUPERVISOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ChildProcessTest(unittest.TestCase):
    def test_stop_child_terminates_entire_process_group(self):
        module = load_supervisor()
        child = subprocess.Popen(
            [sys.executable, '-c',
             'import subprocess,sys,time; '
             'child=subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"]); '
             'print(child.pid,flush=True); time.sleep(60)'],
            start_new_session=True, stdout=subprocess.PIPE, text=True,
        )
        grandchild_pid = int(child.stdout.readline())
        try:
            module.JoySupervisor.stop_child(child)
            self.assertIsNotNone(child.poll())
            # A killed grandchild may briefly remain as a zombie until init reaps it.
            status = Path(f'/proc/{grandchild_pid}/stat')
            if status.exists():
                self.assertEqual(status.read_text().split()[2], 'Z')
        finally:
            if child.poll() is None:
                module.JoySupervisor.stop_child(child)
            child.stdout.close()
            child.wait(timeout=5)

    def test_direct_executable_resolution_avoids_ros2_run(self):
        module = load_supervisor()
        joy = module.executable('joy', 'joy_node')
        deadman = module.executable('joystick_pkg', 'diff_drive_joystick')
        self.assertTrue(os.path.isfile(joy), joy)
        self.assertTrue(os.access(joy, os.X_OK), joy)
        self.assertTrue(os.path.isfile(deadman), deadman)
        self.assertTrue(joy.endswith('/lib/joy/joy_node'), joy)
        self.assertTrue(deadman.endswith('/lib/joystick_pkg/diff_drive_joystick'), deadman)

    def test_joy_parameters_omit_empty_device_name(self):
        module = load_supervisor()
        self.assertEqual(module.JOY_PARAMETERS, [
            '-p', 'device_id:=0', '-p', 'autorepeat_rate:=20.0',
        ])

    def test_deadman_parameters_are_unchanged(self):
        module = load_supervisor()
        self.assertEqual(module.DEADMAN_PARAMETERS, [
            '-p', 'deadman_button:=6', '-p', 'scale_linear:=1.0',
            '-p', 'scale_angular:=1.5', '-p', 'joy_topic:=/cmd_vel/joy',
            '-p', 'enable_topic:=/teleop/enable',
        ])


if __name__ == '__main__':
    unittest.main()
