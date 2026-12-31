"""Regression tests for ODrive discovery configuration."""

from pathlib import Path


PACKAGE_ROOT = Path(__file__).parents[1]
REPO_ROOT = PACKAGE_ROOT.parents[2]


def test_odrive_node_uses_usb_and_odrive_054_discovery():
    source = (PACKAGE_ROOT / 'odrive_pkg' / 'odrive_vel_control_node.py').read_text()

    assert "self.declare_parameter('device', 'usb')" in source
    assert 'path=self.device' in source
    assert 'path=self.device, serial_number=self.serial_number, timeout=10' in source
    assert 'watchdog_feed()' in source
    assert 'printer=logging.getLogger(__name__)' not in source


def test_drive_compose_selects_usb_discovery():
    source = (REPO_ROOT / 'docker' / 'compose.yaml').read_text()

    assert '-p device:=usb' in source
    assert 'c 189:* rmw' in source
