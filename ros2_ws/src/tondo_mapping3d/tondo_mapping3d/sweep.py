"""Macchina a stati pura (senza ROS) per lo sweep automatico di tilt.

Tutto il tempo e' esplicito: i metodi ricevono ``now`` in secondi (float).
Gli eventi sono dict con chiave ``type`` e payload specifico:

- ``{'type': 'command_tilt', 'angle': float}``
- ``{'type': 'capture'}``
- ``{'type': 'return_zero'}``
- ``{'type': 'finish', 'success': bool, 'message': str}``
- ``{'type': 'abort', 'reason': str}``

Le transizioni sono deterministiche: gli stessi ingressi producono sempre
la stessa sequenza di eventi.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

__all__ = [
    'DEFAULT_ANGLES',
    'SweepConfig',
    'SweepStateMachine',
    'STATE_IDLE',
    'STATE_SETTLING',
    'STATE_STABLE',
    'STATE_RETURNING',
    'STATE_FINISHED',
    'STATE_ABORTED',
]

DEFAULT_ANGLES = [-20.0, -10.0, 0.0, 10.0, 20.0]

STATE_IDLE = 'idle'
STATE_SETTLING = 'settling'
STATE_STABLE = 'stable'
STATE_RETURNING = 'returning'
STATE_FINISHED = 'finished'
STATE_ABORTED = 'aborted'

# Motivi di abort considerati "sicuri": a fronte dell'abort viene emesso
# l'evento return_zero. L2 e teleop non lo sono: in L2 non si inviano
# comandi, in teleop l'operatore controlla il tilt.
_SAFE_ABORT_REASONS = {'feedback_timeout', 'odom_timeout', 'movement', 'cancelled'}


@dataclass
class SweepConfig:
    """Parametri temporali e di sicurezza dello sweep."""

    settle_timeout: float = 8.0
    stable_duration: float = 0.6
    tilt_tolerance_deg: float = 0.5
    feedback_timeout: float = 1.0
    max_frames_per_angle: int = 3
    odom_timeout: float = 2.0
    return_to_zero: bool = True
    movement_threshold_m: float = 0.05


def _position_distance(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(sum((float(x) - float(y)) ** 2 for x, y in zip(a, b)))


class SweepStateMachine:
    """Gestisce la sequenza di angoli, la stabilita' e la sicurezza.

    Un solo sweep e' attivo alla volta: ``start`` durante un sweep attivo
    viene ignorato. Gli eventi sono emessi da :meth:`tick`; i callback
    (``update_tilt``, ``update_odom``, ``teleop_enable``,
    ``on_cloud_arrival``, ``l2_event``) aggiornano solo lo stato interno.
    """

    def __init__(self, config: Optional[SweepConfig] = None) -> None:
        self._config = config if config is not None else SweepConfig()
        self._angles: List[float] = list(DEFAULT_ANGLES)
        self._index = 0
        self._state = STATE_IDLE
        self._active = False
        self._frames_captured = 0
        self._clouds_accumulated = 0
        self._last_tilt: Optional[float] = None
        self._last_feedback_time: Optional[float] = None
        self._stable_since: Optional[float] = None
        self._last_odom_time: Optional[float] = None
        self._start_odom_position: Optional[Sequence[float]] = None
        self._odom_position: Optional[Sequence[float]] = None
        self._teleop = False
        self._max_frames = self._config.max_frames_per_angle
        self._pending: List[Dict] = []

    # ------------------------------------------------------------- proprietà
    @property
    def angles(self) -> List[float]:
        return list(self._angles)

    @property
    def index(self) -> int:
        return self._index

    @property
    def state(self) -> str:
        return self._state

    @property
    def current_target(self) -> Optional[float]:
        if self._state in (STATE_IDLE, STATE_FINISHED, STATE_ABORTED):
            return None
        if self._state == STATE_RETURNING:
            return 0.0
        return self._angles[self._index]

    @property
    def frames_captured(self) -> int:
        return self._frames_captured

    @property
    def clouds_accumulated(self) -> int:
        return self._clouds_accumulated

    @property
    def active(self) -> bool:
        return self._active and self._state not in (STATE_FINISHED, STATE_ABORTED)

    @property
    def stable_since(self) -> Optional[float]:
        return self._stable_since

    @property
    def last_tilt(self) -> Optional[float]:
        return self._last_tilt

    # ------------------------------------------------------------- comandi
    def start(self, angles: Optional[Sequence[float]] = None,
              max_frames_per_angle: Optional[int] = None) -> List[Dict]:
        """Avvia uno sweep. Ignorato se ne e' gia' uno attivo."""
        if self.active:
            return []
        if angles is None:
            angles = DEFAULT_ANGLES
        angles = [float(a) for a in angles]
        if not angles:
            raise ValueError("angles non puo' essere vuoto")
        max_frames = (self._config.max_frames_per_angle
                      if max_frames_per_angle is None else int(max_frames_per_angle))
        if max_frames < 1:
            raise ValueError('max_frames_per_angle deve essere >= 1')

        self._angles = angles
        self._index = 0
        self._frames_captured = 0
        self._clouds_accumulated = 0
        self._last_tilt = None
        self._last_feedback_time = None
        self._stable_since = None
        self._start_odom_position = None
        self._odom_position = None
        self._teleop = False
        self._max_frames = max_frames
        self._active = True
        self._state = STATE_SETTLING
        self._pending = [{'type': 'command_tilt', 'angle': angles[0]}]
        return self._drain()

    def cancel(self) -> List[Dict]:
        """Annulla lo sweep attivo (abort sicuro: ritorna a zero)."""
        if not self.active:
            return []
        return self._abort('cancelled', safe=True)

    def l2_event(self) -> List[Dict]:
        """Segnala un evento L2: abort senza comandi di tilt."""
        if not self.active:
            return []
        return self._abort('l2', safe=False)

    # ------------------------------------------------------------- ingressi
    def update_tilt(self, angle_deg: float, now: float) -> None:
        """Feedback di tilt fresco dall'attuatore."""
        if not self.active:
            return
        self._last_tilt = float(angle_deg)
        self._last_feedback_time = float(now)

    def update_odom(self, position: Sequence[float], now: float,
                    present: bool = True) -> None:
        """Odometria: ``present=False`` indica assenza (timeout gestito in tick)."""
        if not self.active or not present:
            return
        if self._start_odom_position is None:
            self._start_odom_position = tuple(float(v) for v in position)
        self._odom_position = tuple(float(v) for v in position)
        self._last_odom_time = float(now)

    def teleop_enable(self, value: bool) -> None:
        """Abilitazione teleoperazione: allo scatto del tick abortisce."""
        self._teleop = bool(value)

    def on_cloud_arrival(self, now: float, accepted: bool = True) -> None:
        """Arrivo di una nuvola: conta i frame solo nello stato stable."""
        if not self.active or self._state != STATE_STABLE or not accepted:
            return
        self._frames_captured += 1
        self._clouds_accumulated += 1

    # ---------------------------------------------------------------- tick
    def tick(self, now: float) -> List[Dict]:
        """Avanza la macchina a stati e restituisce gli eventi emessi."""
        if not self.active or self._state in (STATE_FINISHED, STATE_ABORTED):
            return []
        now = float(now)

        if self._teleop:
            return self._abort('teleop_enabled', safe=False)
        if (self._last_odom_time is None
                or (now - self._last_odom_time) > self._config.odom_timeout):
            return self._abort('odom_timeout', safe=True)
        if (self._odom_position is not None
                and self._start_odom_position is not None
                and _position_distance(self._odom_position,
                                       self._start_odom_position)
                > self._config.movement_threshold_m):
            return self._abort('movement', safe=True)

        events: List[Dict] = []
        target = self.current_target
        if target is None:
            return events
        fresh = (self._last_feedback_time is not None
                 and (now - self._last_feedback_time) <= self._config.feedback_timeout)
        if not fresh:
            return self._abort('feedback_timeout', safe=True)

        if self._state == STATE_SETTLING:
            within = abs(self._last_tilt - target) <= self._config.tilt_tolerance_deg
            if within:
                if self._stable_since is None:
                    self._stable_since = now
                if (now - self._stable_since) >= self._config.stable_duration:
                    self._state = STATE_STABLE
                    self._stable_since = now
                    events.append({'type': 'capture'})
            else:
                self._stable_since = None
        elif self._state == STATE_STABLE:
            if abs(self._last_tilt - target) > self._config.tilt_tolerance_deg:
                self._state = STATE_SETTLING
                self._stable_since = None
            elif self._frames_captured >= self._max_frames:
                self._advance(now, events)
            else:
                events.append({'type': 'capture'})
        elif self._state == STATE_RETURNING:
            within = abs(self._last_tilt - 0.0) <= self._config.tilt_tolerance_deg
            if within:
                if self._stable_since is None:
                    self._stable_since = now
                if (now - self._stable_since) >= self._config.stable_duration:
                    self._state = STATE_FINISHED
                    self._active = False
                    events.append({
                        'type': 'finish',
                        'success': True,
                        'message': f'sweep completato: {self._clouds_accumulated} nuvole',
                    })
            else:
                self._stable_since = None

        events.extend(self._drain())
        return events

    # --------------------------------------------------------------- interni
    def _advance(self, now: float, events: List[Dict]) -> None:
        self._index += 1
        self._frames_captured = 0
        self._stable_since = None
        if self._index < len(self._angles):
            self._state = STATE_SETTLING
            self._pending.append(
                {'type': 'command_tilt', 'angle': self._angles[self._index]})
        elif self._config.return_to_zero and abs(self._angles[-1]) > 1e-9:
            self._state = STATE_RETURNING
            self._pending.append({'type': 'return_zero'})
            self._pending.append({'type': 'command_tilt', 'angle': 0.0})
        else:
            self._state = STATE_FINISHED
            self._active = False
            events.append({
                'type': 'finish',
                'success': True,
                'message': f'sweep completato: {self._clouds_accumulated} nuvole',
            })

    def _abort(self, reason: str, safe: bool) -> List[Dict]:
        self._state = STATE_ABORTED
        self._active = False
        self._stable_since = None
        events: List[Dict] = [{'type': 'abort', 'reason': reason}]
        if safe and self._config.return_to_zero and reason in _SAFE_ABORT_REASONS:
            events.append({'type': 'return_zero'})
        self._pending = []
        return events

    def _drain(self) -> List[Dict]:
        events = self._pending
        self._pending = []
        return events
