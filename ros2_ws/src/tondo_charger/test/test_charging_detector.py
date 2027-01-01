"""Unit tests for :class:`tondo_charger.protocol.ChargingDetector`.

These tests import only the pure protocol module (no ROS), so they run without
a ROS environment.
"""

import pytest

from tondo_charger.protocol import ChargingDetector


def make_detector(**overrides):
    """Build a detector with deterministic defaults; override as needed."""
    params = dict(
        source='voltage',
        voltage_threshold=20.0,
        current_threshold=0.1,
        hysteresis_v=1.0,
        hysteresis_a=0.05,
        debounce_s=0.0,
    )
    params.update(overrides)
    return ChargingDetector(**params)


# --------------------------------------------------------------------- #
# Initial state
# --------------------------------------------------------------------- #

def test_initial_state_is_false():
    assert make_detector().state is False


# --------------------------------------------------------------------- #
# Hysteresis
# --------------------------------------------------------------------- #

def test_hysteresis_voltage():
    d = make_detector()
    assert d.update(20.0, 0.0, 0.0) is True   # on at >= threshold
    assert d.update(19.5, 0.0, 1.0) is True   # inside band: stays on
    assert d.update(19.0, 0.0, 2.0) is True   # at band edge: stays on
    assert d.update(18.9, 0.0, 3.0) is False  # below threshold - hysteresis
    assert d.update(19.5, 0.0, 4.0) is False  # inside band: stays off
    assert d.update(20.0, 0.0, 5.0) is True   # re-arms at threshold


def test_hysteresis_current():
    d = make_detector(source='current')
    assert d.update(0.0, 0.1, 0.0) is True    # on at >= threshold
    assert d.update(0.0, 0.075, 1.0) is True  # inside band: stays on
    assert d.update(0.0, 0.05, 2.0) is True   # at band edge: stays on
    assert d.update(0.0, 0.049, 3.0) is False # below threshold - hysteresis
    assert d.update(0.0, 0.075, 4.0) is False # inside band: stays off
    assert d.update(0.0, 0.1, 5.0) is True    # re-arms at threshold


# --------------------------------------------------------------------- #
# Debounce
# --------------------------------------------------------------------- #

def test_debounce_delays_state_change():
    d = make_detector(debounce_s=1.0)
    assert d.update(24.0, 0.0, 0.0) is False  # candidate pending
    assert d.update(24.0, 0.0, 0.5) is False  # still inside the window
    assert d.update(24.0, 0.0, 1.0) is True   # window elapsed


def test_debounce_applies_in_both_directions():
    d = make_detector(debounce_s=1.0)
    assert d.update(24.0, 0.0, 0.0) is False
    assert d.update(24.0, 0.0, 1.0) is True
    assert d.update(10.0, 0.0, 2.0) is True   # off-candidate pending
    assert d.update(10.0, 0.0, 2.9) is True   # still inside the window
    assert d.update(10.0, 0.0, 3.0) is False  # window elapsed


def test_debounce_window_is_continuous():
    # A sample back inside the current state cancels the pending change,
    # so the window must restart from the first sample of the new run.
    d = make_detector(debounce_s=1.0)
    assert d.update(24.0, 0.0, 0.0) is False  # pending on starts at t=0
    assert d.update(10.0, 0.0, 0.5) is False  # reverts: pending cancelled
    assert d.update(24.0, 0.0, 0.9) is False  # new window starts at t=0.9
    assert d.update(24.0, 0.0, 1.5) is False  # 0.6 s into the new window
    assert d.update(24.0, 0.0, 2.0) is True   # 1.1 s >= 1.0 s


# --------------------------------------------------------------------- #
# Sources
# --------------------------------------------------------------------- #

def test_source_voltage_ignores_current():
    d = make_detector(source='voltage')
    assert d.update(24.0, 0.0, 0.0) is True   # high voltage, zero current
    assert d.update(10.0, 5.0, 1.0) is False  # low voltage, high current


def test_source_current_ignores_voltage():
    d = make_detector(source='current')
    assert d.update(10.0, 5.0, 0.0) is True   # low voltage, high current
    assert d.update(24.0, 0.0, 1.0) is False  # high voltage, zero current


def test_source_both_requires_agreement():
    d = make_detector(source='both')
    assert d.update(24.0, 0.0, 0.0) is False  # voltage only
    assert d.update(10.0, 5.0, 1.0) is False  # current only
    assert d.update(24.0, 5.0, 2.0) is True   # both agree
    assert d.update(24.0, 0.0, 3.0) is False  # current drops out


# --------------------------------------------------------------------- #
# Reset
# --------------------------------------------------------------------- #

def test_reset_clears_state():
    d = make_detector()
    assert d.update(24.0, 0.0, 0.0) is True
    d.reset()
    assert d.state is False


def test_reset_clears_pending_change():
    d = make_detector(debounce_s=1.0)
    assert d.update(24.0, 0.0, 0.0) is False  # pending on
    d.reset()
    # The pending change is gone: the debounce window must start over.
    assert d.update(24.0, 0.0, 0.5) is False
    assert d.update(24.0, 0.0, 1.0) is False  # 0.5 s since reset, not 1.0
    assert d.update(24.0, 0.0, 1.5) is True   # 1.0 s since reset


# --------------------------------------------------------------------- #
# Invalid parameters
# --------------------------------------------------------------------- #

def test_invalid_source_rejected():
    with pytest.raises(ValueError):
        make_detector(source='power')


def test_negative_hysteresis_v_rejected():
    with pytest.raises(ValueError):
        make_detector(hysteresis_v=-0.1)


def test_negative_hysteresis_a_rejected():
    with pytest.raises(ValueError):
        make_detector(hysteresis_a=-0.1)


def test_negative_debounce_rejected():
    with pytest.raises(ValueError):
        make_detector(debounce_s=-1.0)
