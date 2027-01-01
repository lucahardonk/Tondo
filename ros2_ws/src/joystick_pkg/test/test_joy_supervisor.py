import importlib.util
from pathlib import Path
import unittest


SUPERVISOR = Path(__file__).parents[1] / 'joystick_pkg' / 'joy_supervisor.py'


def load_supervisor():
    spec = importlib.util.spec_from_file_location('joy_supervisor', SUPERVISOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class JoyPolicyTest(unittest.TestCase):
    def test_stale_message_requires_js_device_and_running_joy(self):
        supervisor = load_supervisor()
        self.assertTrue(supervisor.should_restart(True, 3.0, 2.0, True))
        self.assertFalse(supervisor.should_restart(True, 3.0, 2.0, False))
        self.assertFalse(supervisor.should_restart(False, 3.0, 2.0, True))
        self.assertFalse(supervisor.should_restart(True, 2.0, 2.0, True))

    def test_start_grace_period_prevents_immediate_restart(self):
        supervisor = load_supervisor()
        self.assertFalse(supervisor.should_restart(True, None, 2.0, True, 3.0, 5.0))
        self.assertTrue(supervisor.should_restart(True, None, 2.0, True, 10.0, 5.0))
        self.assertFalse(supervisor.should_restart(True, None, 2.0, True, 10.0, 10.0))

    def test_each_joy_start_resets_both_message_and_grace_times(self):
        supervisor = load_supervisor().JoySupervisor(startup_grace=5.0)
        clock = iter([10.0, 20.0])
        supervisor.clock = lambda: next(clock)

        class FakeProcess:
            def __init__(self):
                self.returncode = None

            def poll(self):
                return self.returncode

        supervisor.process_factory = lambda _args, **_kwargs: FakeProcess()
        supervisor.start_joy()
        self.assertEqual(supervisor.started_at, 10.0)
        self.assertIsNone(supervisor.last_message)
        supervisor.joy.returncode = 0
        supervisor.start_joy()
        self.assertEqual(supervisor.started_at, 20.0)

    def test_message_callback_updates_only_message_time(self):
        supervisor = load_supervisor().JoySupervisor()
        supervisor.clock = lambda: 12.5
        supervisor.on_joy_message()
        self.assertEqual(supervisor.last_message, 12.5)
        supervisor.on_joy_message()
        self.assertEqual(supervisor.last_message, 12.5)


if __name__ == '__main__':
    unittest.main()
