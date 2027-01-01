"""Pure protocol handling for the Tondo charger monitor.

This module has *no* ROS imports so it can be unit tested in isolation.

Wire format (NMEA-style, one line per frame, 20 Hz):

    $CHG,<seq>,<a0>,<a1>,<a2>*<XX>\n

    * ``seq``  -- monotonic sequence counter (unsigned integer)
    * ``a0``   -- charging current ADC reading (30-sample moving average, 2 decimals)
    * ``a1``   -- battery voltage ADC reading
    * ``a2``   -- charger voltage ADC reading
    * ``XX``   -- XOR of every byte between ``$`` and ``*`` (exclusive), two
      uppercase hex digits.

Identity line (plain, no checksum), sent at boot and in reply to a ``?`` byte:

    $ID,<name>,<version>\n
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Largest number of bytes we will accumulate for a single line before we treat
# the stream as malformed and reset the buffer.
MAX_LINE_LEN = 128

# The ADC is 10-bit, so every raw reading is in [0, 1023].
ADC_MIN = 0.0
ADC_MAX = 1023.0


class ProtocolError(ValueError):
    """Raised when a line cannot be parsed or fails validation."""


@dataclass(frozen=True)
class ChargerFrame:
    """A validated ``$CHG`` frame."""

    seq: int
    a0: float
    a1: float
    a2: float


@dataclass(frozen=True)
class IdFrame:
    """A validated ``$ID`` line."""

    name: str
    version: str


def compute_checksum(body: str) -> str:
    """Return the NMEA-style XOR checksum of *body* as two uppercase hex chars.

    *body* is the text between ``$`` and ``*`` (exclusive of both delimiters).
    """
    try:
        raw = body.encode('ascii')
    except UnicodeEncodeError as exc:
        raise ProtocolError('non-ASCII bytes in checksum body: %r' % body) from exc
    x = 0
    for byte in raw:
        x ^= byte
    return format(x, '02X')


def _parse_uint(field: str) -> int:
    try:
        value = int(field)
    except ValueError:
        raise ProtocolError('not an integer: %r' % field)
    if value < 0:
        raise ProtocolError('negative sequence: %r' % field)
    return value


def _parse_adc(field: str) -> float:
    try:
        value = float(field)
    except ValueError:
        raise ProtocolError('not a number: %r' % field)
    if math.isnan(value) or math.isinf(value):
        raise ProtocolError('non-finite value: %r' % field)
    if not (ADC_MIN <= value <= ADC_MAX):
        raise ProtocolError('value out of range 0..1023: %r' % field)
    return value


def _parse_chg(line: str) -> ChargerFrame:
    if '*' not in line:
        raise ProtocolError('missing checksum delimiter')
    body, _, checksum = line.partition('*')
    if not body.startswith('$CHG,'):
        raise ProtocolError('bad CHG prefix')
    payload = body[1:]  # strip leading '$'
    if len(checksum) != 2:
        raise ProtocolError('checksum must be exactly 2 hex chars')
    if not all(c in '0123456789ABCDEFabcdef' for c in checksum):
        raise ProtocolError('checksum is not hex: %r' % checksum)
    expected = compute_checksum(payload)
    if checksum.upper() != expected:
        raise ProtocolError('checksum mismatch: got %s expected %s' % (checksum, expected))
    fields = payload.split(',')
    if len(fields) != 5:
        raise ProtocolError('expected 5 fields, got %d' % len(fields))
    if fields[0] != 'CHG':
        raise ProtocolError('bad type field: %r' % fields[0])
    return ChargerFrame(
        seq=_parse_uint(fields[1]),
        a0=_parse_adc(fields[2]),
        a1=_parse_adc(fields[3]),
        a2=_parse_adc(fields[4]),
    )


def _parse_id(line: str) -> IdFrame:
    if not line.startswith('$ID,'):
        raise ProtocolError('bad ID prefix')
    fields = line[1:].split(',')
    if len(fields) != 3:
        raise ProtocolError('ID line must have 3 fields, got %d' % len(fields))
    if fields[0] != 'ID':
        raise ProtocolError('bad ID type field')
    if not fields[1] or not fields[2]:
        raise ProtocolError('empty ID name or version')
    return IdFrame(name=fields[1], version=fields[2])


def parse_line(line: str):
    """Parse one protocol line into a :class:`ChargerFrame` or :class:`IdFrame`.

    Raises :class:`ProtocolError` for anything malformed or out of range.
    """
    if not isinstance(line, str):
        raise ProtocolError('line must be str')
    line = line.strip()
    if not line:
        raise ProtocolError('empty line')
    if len(line) > MAX_LINE_LEN:
        raise ProtocolError('line too long')
    if line.startswith('$ID,'):
        return _parse_id(line)
    if line.startswith('$CHG,'):
        return _parse_chg(line)
    raise ProtocolError('unknown message type: %r' % line[:8])


class LineBuffer:
    """Accumulate a byte stream into newline-delimited lines.

    Handles both ``\\n`` and ``\\r\\n``. The buffer is bounded: if it grows past
    :data:`MAX_LINE_LEN` without seeing a newline, everything up to the next
    newline is discarded (treated as a corrupted / oversized stream) and
    line collection resumes with the following line.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self._discard = False

    def feed(self, data: bytes):
        """Feed raw bytes and return a list of complete lines (str)."""
        lines = []
        for byte in data:
            if byte == 0x0A:  # \n
                if not self._discard:
                    raw = bytes(self._buf).decode('ascii', errors='replace').strip()
                    if raw:
                        lines.append(raw)
                self._buf.clear()
                self._discard = False
            elif byte == 0x0D:  # \r -- ignore
                continue
            else:
                if self._discard:
                    continue
                self._buf.append(byte)
                if len(self._buf) > MAX_LINE_LEN:
                    # Oversized line: drop everything until the next newline.
                    self._discard = True
                    self._buf.clear()
        return lines


def adc_to_voltage(adc: float, vref: float, scale: float, offset: float) -> float:
    """Convert a raw ADC reading to volts using a configurable divider."""
    return adc / 1023.0 * vref * scale + offset


def adc_to_current(adc: float, vref: float, zero_v: float, v_per_a: float) -> float:
    """Convert a raw ACS712 ADC reading to amperes."""
    return (adc / 1023.0 * vref - zero_v) / v_per_a


def is_charging(charger_v: float, current_a: float,
                voltage_threshold: float, current_threshold: float) -> bool:
    """Charging when the charger voltage and current are both above threshold."""
    return charger_v >= voltage_threshold and current_a >= current_threshold


class ChargingDetector:
    """Stateful charging detector with hysteresis and debounce.

    Pure and thread-unsafe by design: the caller must serialize access.
    Feed one sample per valid frame with :meth:`update`; it returns the
    current published state (which may lag the raw candidate by up to
    ``debounce_s``).

    * ``source`` -- which measurement decides the state:
      ``"voltage"`` (charger voltage, default: shows whether the charger is
      connected even when the battery is full), ``"current"`` (A0) or
      ``"both"`` (both must agree).
    * Hysteresis: the state turns on at ``>= threshold`` and, once on, only
      turns off below ``threshold - hysteresis``.
    * Debounce: a new candidate state must persist continuously for
      ``debounce_s`` before the published state changes; if the candidate
      reverts in the meantime the pending change is cancelled.
    """

    SOURCES = ('voltage', 'current', 'both')

    def __init__(self, source: str = 'voltage',
                 voltage_threshold: float = 20.0,
                 current_threshold: float = 0.1,
                 hysteresis_v: float = 1.0,
                 hysteresis_a: float = 0.05,
                 debounce_s: float = 1.0):
        if source not in self.SOURCES:
            raise ValueError('charging_source must be one of %r, got %r'
                             % (self.SOURCES, source))
        if hysteresis_v < 0:
            raise ValueError('hysteresis_v must be >= 0, got %r' % hysteresis_v)
        if hysteresis_a < 0:
            raise ValueError('hysteresis_a must be >= 0, got %r' % hysteresis_a)
        if debounce_s < 0:
            raise ValueError('debounce_s must be >= 0, got %r' % debounce_s)
        self._source = source
        self._v_thresh = float(voltage_threshold)
        self._a_thresh = float(current_threshold)
        self._hyst_v = float(hysteresis_v)
        self._hyst_a = float(hysteresis_a)
        self._debounce_s = float(debounce_s)
        self._state = False
        self._pending = None
        self._pending_since = None

    @property
    def state(self) -> bool:
        """The currently published charging state."""
        return self._state

    def _raw_candidate(self, charger_v: float, current_a: float) -> bool:
        """Hysteresis band logic for the configured source."""
        if self._source in ('voltage', 'both'):
            v_on = charger_v >= self._v_thresh
            v_off = charger_v < self._v_thresh - self._hyst_v
            v_state = True if v_on else (False if v_off else self._state)
        else:
            v_state = self._state
        if self._source in ('current', 'both'):
            a_on = current_a >= self._a_thresh
            a_off = current_a < self._a_thresh - self._hyst_a
            a_state = True if a_on else (False if a_off else self._state)
        else:
            a_state = self._state
        if self._source == 'voltage':
            return v_state
        if self._source == 'current':
            return a_state
        return v_state and a_state

    def update(self, charger_v: float, current_a: float, now: float) -> bool:
        """Feed one valid sample at monotonic time *now*; return the state."""
        candidate = self._raw_candidate(charger_v, current_a)
        if candidate == self._state:
            # Candidate reverted (or never left): cancel any pending change.
            self._pending = None
            self._pending_since = None
            return self._state
        if self._pending != candidate:
            # New candidate: (re)start the debounce window.
            self._pending = candidate
            self._pending_since = now
        if now - self._pending_since >= self._debounce_s:
            self._state = candidate
            self._pending = None
            self._pending_since = None
        return self._state

    def reset(self) -> None:
        """Reset to the disconnected state (clears any pending change)."""
        self._state = False
        self._pending = None
        self._pending_since = None
