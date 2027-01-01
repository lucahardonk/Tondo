"""Test pytest per la macchina a stati ``sweep.py`` di ``tondo_mapping3d``.

Il modulo sotto test e' puro Python (non importa ROS), quindi i test usano
tempi espliciti (float) e una :class:`SweepConfig` con parametri ridotti per
velocita'. Ogni test e' indipendente: crea una propria ``SweepStateMachine``.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

# Import robusto: il package vive nel genitore della cartella test/.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tondo_mapping3d.sweep import (  # noqa: E402
    STATE_ABORTED,
    STATE_FINISHED,
    STATE_IDLE,
    STATE_RETURNING,
    STATE_SETTLING,
    STATE_STABLE,
    SweepConfig,
    SweepStateMachine,
)


# --------------------------------------------------------------------- helpers
def make_config(**overrides) -> SweepConfig:
    """Config di default da test: tempi ridotti per velocita'."""
    params = dict(
        settle_timeout=8.0,
        stable_duration=0.1,
        tilt_tolerance_deg=0.5,
        feedback_timeout=1.0,
        max_frames_per_angle=3,
        odom_timeout=2.0,
        return_to_zero=True,
        movement_threshold_m=0.05,
    )
    params.update(overrides)
    return SweepConfig(**params)


def drive_to_stable(sm: SweepStateMachine, now: float, target: float) -> float:
    """Porta ``sm`` allo stato STABLE sull'angolo ``target``.

    Aggiorna feedback di tilt e odometria e fa i tick necessari. Restituisce il
    nuovo tempo corrente (``now`` avanzato di ``stable_duration``).
    """
    sm.update_odom([0.0, 0.0, 0.0], now)
    sm.update_tilt(target, now)
    sm.tick(now)
    now += 0.1
    sm.update_odom([0.0, 0.0, 0.0], now)
    sm.update_tilt(target, now)
    sm.tick(now)
    assert sm.state == STATE_STABLE
    return now


def advance_past_angle(sm: SweepStateMachine, now: float, target: float) -> float:
    """Completa l'angolo corrente: porta a STABLE, cattura i frame e fa il tick
    che innesca ``_advance``. Restituisce il nuovo tempo corrente."""
    now = drive_to_stable(sm, now, target)
    for _ in range(sm._max_frames):
        sm.on_cloud_arrival(now)
    events = sm.tick(now)
    if events:
        last = events[-1]
        if last.get('type') == 'command_tilt':
            target = last['angle']
        elif last.get('type') == 'return_zero':
            target = 0.0
    return now + 0.1


# ===================================================================== start
def test_start_emits_command_tilt_and_settling():
    sm = SweepStateMachine(make_config())
    events = sm.start(angles=[10.0, 20.0])
    assert events == [{'type': 'command_tilt', 'angle': 10.0}]
    assert sm.state == STATE_SETTLING
    assert sm.active is True
    assert sm.current_target == 10.0
    assert sm.angles == [10.0, 20.0]
    assert sm.index == 0


def test_start_empty_angles_raises_value_error():
    sm = SweepStateMachine(make_config())
    with pytest.raises(ValueError):
        sm.start(angles=[])


def test_start_max_frames_lt_one_raises_value_error():
    sm = SweepStateMachine(make_config())
    with pytest.raises(ValueError):
        sm.start(angles=[10.0], max_frames_per_angle=0)


def test_start_while_active_is_ignored():
    sm = SweepStateMachine(make_config())
    sm.start(angles=[10.0])
    events = sm.start(angles=[5.0, 7.0])
    assert events == []
    # Lo sweep originario non e' stato toccato.
    assert sm.angles == [10.0]
    assert sm.current_target == 10.0


# ==================================================================== aborts
def test_tick_without_odom_aborts_odom_timeout():
    sm = SweepStateMachine(make_config())
    sm.start(angles=[10.0])
    sm.update_tilt(10.0, 1.0)
    events = sm.tick(1.0)
    assert events == [
        {'type': 'abort', 'reason': 'odom_timeout'},
        {'type': 'return_zero'},
    ]
    assert sm.state == STATE_ABORTED
    assert sm.active is False
    assert sm.current_target is None


def test_movement_beyond_threshold_aborts():
    sm = SweepStateMachine(make_config())  # movement_threshold_m=0.05
    sm.start(angles=[10.0])
    t0 = 1.0
    sm.update_odom([0.0, 0.0, 0.0], t0)
    sm.update_tilt(10.0, t0)
    # Posizione che si sposta oltre la soglia.
    sm.update_odom([0.1, 0.0, 0.0], t0)
    events = sm.tick(t0)
    assert events == [
        {'type': 'abort', 'reason': 'movement'},
        {'type': 'return_zero'},
    ]
    assert sm.state == STATE_ABORTED
    assert sm.active is False


def test_teleop_enabled_aborts_without_return_zero():
    sm = SweepStateMachine(make_config())
    sm.start(angles=[10.0])
    t0 = 1.0
    sm.update_odom([0.0, 0.0, 0.0], t0)
    sm.update_tilt(10.0, t0)
    sm.teleop_enable(True)
    events = sm.tick(t0)
    assert events == [{'type': 'abort', 'reason': 'teleop_enabled'}]
    assert {'type': 'return_zero'} not in events
    assert sm.state == STATE_ABORTED
    assert sm.active is False


def test_l2_event_aborts_without_return_zero():
    sm = SweepStateMachine(make_config())
    sm.start(angles=[10.0])
    t0 = 1.0
    sm.update_odom([0.0, 0.0, 0.0], t0)
    sm.update_tilt(10.0, t0)
    events = sm.l2_event()
    assert events == [{'type': 'abort', 'reason': 'l2'}]
    assert {'type': 'return_zero'} not in events
    assert sm.state == STATE_ABORTED
    assert sm.active is False


def test_feedback_timeout_aborts():
    sm = SweepStateMachine(make_config())  # feedback_timeout=1.0
    sm.start(angles=[10.0])
    t0 = 1.0
    sm.update_odom([0.0, 0.0, 0.0], t0)
    sm.update_tilt(10.0, t0)
    # Nessun update_tilt per piu' di feedback_timeout.
    sm.update_odom([0.0, 0.0, 0.0], t0 + 2.0)
    events = sm.tick(t0 + 2.0)
    assert events == [
        {'type': 'abort', 'reason': 'feedback_timeout'},
        {'type': 'return_zero'},
    ]
    assert sm.state == STATE_ABORTED
    assert sm.active is False


def test_cancel_aborts_with_return_zero():
    sm = SweepStateMachine(make_config())
    sm.start(angles=[10.0])
    t0 = 1.0
    sm.update_odom([0.0, 0.0, 0.0], t0)
    sm.update_tilt(10.0, t0)
    events = sm.cancel()
    assert events == [
        {'type': 'abort', 'reason': 'cancelled'},
        {'type': 'return_zero'},
    ]
    assert sm.state == STATE_ABORTED
    assert sm.active is False


# ================================================================== transizioni
def test_settling_to_stable_emits_capture():
    sm = SweepStateMachine(make_config())  # stable_duration=0.1
    sm.start(angles=[10.0])
    t0 = 1.0
    sm.update_odom([0.0, 0.0, 0.0], t0)
    sm.update_tilt(10.0, t0)
    events = sm.tick(t0)
    # Primo tick: stable_since impostato, ma non ancora trascorso stable_duration.
    assert events == []
    assert sm.state == STATE_SETTLING
    t1 = t0 + 0.1
    sm.update_odom([0.0, 0.0, 0.0], t1)
    sm.update_tilt(10.0, t1)
    events = sm.tick(t1)
    assert events == [{'type': 'capture'}]
    assert sm.state == STATE_STABLE


def test_on_cloud_arrival_only_in_stable():
    sm = SweepStateMachine(make_config())
    sm.start(angles=[10.0])
    # In settling i cloud non sono contati.
    sm.update_odom([0.0, 0.0, 0.0], 1.0)
    sm.update_tilt(10.0, 1.0)
    sm.tick(1.0)
    assert sm.state == STATE_SETTLING
    sm.on_cloud_arrival(1.0)
    assert sm.frames_captured == 0
    assert sm.clouds_accumulated == 0
    # Ora in stable: i cloud sono contati.
    sm.update_odom([0.0, 0.0, 0.0], 1.1)
    sm.update_tilt(10.0, 1.1)
    sm.tick(1.1)
    assert sm.state == STATE_STABLE
    sm.on_cloud_arrival(1.1)
    assert sm.frames_captured == 1
    assert sm.clouds_accumulated == 1
    # Un cloud rifiutato non e' contato.
    sm.on_cloud_arrival(1.1, accepted=False)
    assert sm.frames_captured == 1
    assert sm.clouds_accumulated == 1


def test_advance_to_next_angle_emits_command_tilt():
    sm = SweepStateMachine(make_config(max_frames_per_angle=2))
    sm.start(angles=[10.0, 20.0])
    t0 = 1.0
    t = advance_past_angle(sm, t0, 10.0)
    assert sm.index == 1
    assert sm.state == STATE_SETTLING
    assert sm.current_target == 20.0
    assert sm.frames_captured == 0


def test_full_sweep_returns_to_zero_and_finishes():
    sm = SweepStateMachine(make_config(max_frames_per_angle=1))
    sm.start(angles=[10.0, 20.0])
    t = 1.0
    # Angolo 1: 10.0
    t = advance_past_angle(sm, t, 10.0)
    assert sm.current_target == 20.0
    # Angolo 2 (ultimo, non zero): innesca return_zero + command_tilt 0.0.
    t = advance_past_angle(sm, t, 20.0)
    assert sm.state == STATE_RETURNING
    assert sm.current_target == 0.0
    # In returning: il tilt deve tornare a 0 e stabilizzarsi.
    t += 0.1
    sm.update_odom([0.0, 0.0, 0.0], t)
    sm.update_tilt(0.0, t)
    events = sm.tick(t)
    assert events == []
    assert sm.state == STATE_RETURNING
    t += 0.1
    sm.update_odom([0.0, 0.0, 0.0], t)
    sm.update_tilt(0.0, t)
    events = sm.tick(t)
    assert len(events) == 1
    assert events[0]['type'] == 'finish'
    assert events[0]['success'] is True
    assert sm.state == STATE_FINISHED
    assert sm.active is False
    assert sm.current_target is None


def test_last_angle_zero_finishes_directly():
    sm = SweepStateMachine(make_config(max_frames_per_angle=1, return_to_zero=True))
    sm.start(angles=[10.0, 0.0])
    t = 1.0
    t = advance_past_angle(sm, t, 10.0)
    assert sm.current_target == 0.0
    # Ultimo angolo e' 0.0: finish diretto, nessun return_zero.
    t = advance_past_angle(sm, t, 0.0)
    assert sm.state == STATE_FINISHED
    assert sm.active is False


# ============================================================== current_target
def test_current_target_by_state():
    sm = SweepStateMachine(make_config())
    # idle
    assert sm.state == STATE_IDLE
    assert sm.current_target is None
    # settling
    sm.start(angles=[10.0, 20.0])
    assert sm.state == STATE_SETTLING
    assert sm.current_target == 10.0
    # stable
    t = drive_to_stable(sm, 1.0, 10.0)
    assert sm.state == STATE_STABLE
    assert sm.current_target == 10.0
    # returning
    t = advance_past_angle(sm, t, 10.0)
    t = advance_past_angle(sm, t, 20.0)
    assert sm.state == STATE_RETURNING
    assert sm.current_target == 0.0
    # finished
    t += 0.1
    sm.update_odom([0.0, 0.0, 0.0], t)
    sm.update_tilt(0.0, t)
    sm.tick(t)
    t += 0.1
    sm.update_odom([0.0, 0.0, 0.0], t)
    sm.update_tilt(0.0, t)
    sm.tick(t)
    assert sm.state == STATE_FINISHED
    assert sm.current_target is None
    # aborted
    sm2 = SweepStateMachine(make_config())
    sm2.start(angles=[10.0])
    sm2.cancel()
    assert sm2.state == STATE_ABORTED
    assert sm2.current_target is None


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-v']))
