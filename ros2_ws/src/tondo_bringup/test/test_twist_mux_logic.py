"""Unit tests for the hardware-independent velocity multiplexer state."""

import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from tondo_bringup.twist_mux_logic import TwistMuxLogic


def test_manual_deadman_has_priority_and_stale_manual_commands_stop_the_robot():
    mux = TwistMuxLogic(timeout=0.5)
    mux.set_manual(True)
    mux.update_joy((1.0, 0.5), now=10.0)
    mux.update_nav((0.2, 0.1), now=10.0)
    assert mux.select(now=10.1) == (1.0, 0.5)
    assert mux.select(now=10.6) == (0.0, 0.0)


def test_navigation_resumes_after_deadman_release():
    mux = TwistMuxLogic(timeout=0.5)
    mux.update_nav((0.2, 0.1), now=10.0)
    mux.set_manual(True)
    mux.update_joy((1.0, 0.5), now=10.0)
    mux.set_manual(False)
    assert mux.select(now=10.1) == (0.2, 0.1)


def test_no_fresh_command_produces_zero():
    mux = TwistMuxLogic(timeout=0.5)
    mux.update_nav((0.2, 0.1), now=10.0)
    assert mux.select(now=11.0) == (0.0, 0.0)
