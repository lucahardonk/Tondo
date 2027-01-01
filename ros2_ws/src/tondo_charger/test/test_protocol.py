"""Unit tests for :mod:`tondo_charger.protocol`.

These tests import only the pure protocol module (no ROS), so they run without
a ROS environment.
"""

import math

import pytest

from tondo_charger.protocol import (
    ChargerFrame,
    ChargingDetector,
    IdFrame,
    LineBuffer,
    ProtocolError,
    adc_to_current,
    adc_to_voltage,
    compute_checksum,
    is_charging,
    parse_line,
)


def make_chg_line(seq, a0, a1, a2):
    """Build a valid ``$CHG`` line with a correct checksum."""
    body = 'CHG,%d,%.2f,%.2f,%.2f' % (seq, a0, a1, a2)
    return '$%s*%s' % (body, compute_checksum(body))


# --------------------------------------------------------------------- #
# Checksum
# --------------------------------------------------------------------- #

def test_compute_checksum_known():
    # Independently hand-verified XOR values.
    assert compute_checksum('A') == '41'
    assert compute_checksum('AB') == '03'
    assert compute_checksum('ABC') == '40'


def test_compute_checksum_is_two_uppercase_hex():
    cs = compute_checksum('CHG,1,512.00,724.00,700.00')
    assert len(cs) == 2
    assert cs == cs.upper()
    assert all(c in '0123456789ABCDEF' for c in cs)


# --------------------------------------------------------------------- #
# Parsing valid frames
# --------------------------------------------------------------------- #

def test_parse_valid_chg():
    line = make_chg_line(1, 512.00, 724.00, 700.00)
    frame = parse_line(line)
    assert isinstance(frame, ChargerFrame)
    assert frame.seq == 1
    assert frame.a0 == 512.0
    assert frame.a1 == 724.0
    assert frame.a2 == 700.0


def test_parse_chg_with_crlf():
    line = make_chg_line(7, 100.00, 200.00, 300.00)
    frame = parse_line(line + '\r\n')
    assert isinstance(frame, ChargerFrame)
    assert frame.seq == 7


def test_parse_id():
    frame = parse_line('$ID,tondo_charger_monitor,1.0.0')
    assert isinstance(frame, IdFrame)
    assert frame.name == 'tondo_charger_monitor'
    assert frame.version == '1.0.0'


# --------------------------------------------------------------------- #
# Parsing invalid frames
# --------------------------------------------------------------------- #

def test_parse_bad_checksum():
    line = make_chg_line(1, 512.00, 724.00, 700.00)
    body = line[1:line.index('*')]
    bad = '00' if compute_checksum(body) != '00' else 'FF'
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, bad))


def test_parse_checksum_wrong_length():
    line = make_chg_line(1, 512.00, 724.00, 700.00)
    body = line[1:line.index('*')]
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body) + 'F'))  # 3 chars
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)[:1]))    # 1 char


def test_parse_checksum_non_hex():
    line = make_chg_line(1, 512.00, 724.00, 700.00)
    body = line[1:line.index('*')]
    with pytest.raises(ProtocolError):
        parse_line('$%s*ZZ' % body)


def test_parse_missing_checksum():
    with pytest.raises(ProtocolError):
        parse_line('$CHG,1,512.00,724.00,700.00')


def test_parse_wrong_field_count():
    body = 'CHG,1,512.00,724.00'  # only 4 fields
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)))


def test_parse_out_of_range():
    # a0 = 1024 > 1023
    body = 'CHG,1,1024.00,724.00,700.00'
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)))
    # negative value
    body = 'CHG,1,-1.00,724.00,700.00'
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)))


def test_parse_nan_rejected():
    body = 'CHG,1,nan,724.00,700.00'
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)))


def test_parse_inf_rejected():
    body = 'CHG,1,inf,724.00,700.00'
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)))


def test_parse_non_numeric():
    body = 'CHG,1,abc,724.00,700.00'
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)))


def test_parse_unknown_type():
    with pytest.raises(ProtocolError):
        parse_line('$FOO,1,2,3,4*00')


def test_parse_empty_line():
    with pytest.raises(ProtocolError):
        parse_line('')
    with pytest.raises(ProtocolError):
        parse_line('   ')


def test_parse_oversized_line():
    # A line longer than MAX_LINE_LEN is rejected even with a valid checksum.
    body = 'CHG,1,512.00,724.00,700.00' + 'x' * 200
    with pytest.raises(ProtocolError):
        parse_line('$%s*%s' % (body, compute_checksum(body)))


def test_id_bad_field_count():
    with pytest.raises(ProtocolError):
        parse_line('$ID,tondo_charger_monitor')


# --------------------------------------------------------------------- #
# LineBuffer
# --------------------------------------------------------------------- #

def test_line_buffer_single_and_split():
    buf = LineBuffer()
    line = make_chg_line(1, 512.00, 724.00, 700.00)
    data = (line + '\n').encode('ascii')
    # Feed byte by byte to prove buffering across reads.
    got = []
    for b in data:
        got.extend(buf.feed(bytes([b])))
    assert got == [line]


def test_line_buffer_crlf_and_blank():
    buf = LineBuffer()
    line = make_chg_line(2, 10.00, 20.00, 30.00)
    out = buf.feed(('\r\n' + line + '\r\n').encode('ascii'))
    assert out == [line]


def test_line_buffer_oversized_resets():
    buf = LineBuffer()
    # Feed more than MAX_LINE_LEN without a newline; the oversized line is
    # discarded until the next newline.
    out = buf.feed(b'A' * 300)
    assert out == []
    line = make_chg_line(3, 1.00, 2.00, 3.00)
    # This valid line is still part of the unterminated oversized line, so it
    # is discarded together with its terminating newline.
    assert buf.feed((line + '\n').encode('ascii')) == []
    # A fresh line in a new buffer state is parsed normally.
    assert buf.feed((line + '\n').encode('ascii')) == [line]


# --------------------------------------------------------------------- #
# Conversion
# --------------------------------------------------------------------- #

def test_adc_to_voltage():
    # adc=1023, vref=5.0, scale=7.0, offset=0.0 -> 35.0 V (full scale)
    assert adc_to_voltage(1023.0, 5.0, 7.0, 0.0) == pytest.approx(35.0)
    # adc=0 -> offset only
    assert adc_to_voltage(0.0, 5.0, 7.0, 1.5) == pytest.approx(1.5)
    # offset applied
    assert adc_to_voltage(511.5, 5.0, 7.0, 2.0) == pytest.approx(511.5 / 1023.0 * 5.0 * 7.0 + 2.0)


def test_adc_to_current():
    # Zero current: adc such that adc/1023*5.0 == 2.5 -> adc = 511.5
    assert adc_to_current(511.5, 5.0, 2.5, 0.100) == pytest.approx(0.0)
    # Positive current: adc = 511.5 + 0.100*10/ (5.0/1023) ... direct check
    adc = 511.5 + (10.0 * 0.100) * 1023.0 / 5.0
    assert adc_to_current(adc, 5.0, 2.5, 0.100) == pytest.approx(10.0)
    # Negative current below zero
    assert adc_to_current(0.0, 5.0, 2.5, 0.100) == pytest.approx((0.0 - 2.5) / 0.100)


def test_is_charging():
    assert is_charging(24.0, 2.0, 20.0, 0.1) is True
    # voltage below threshold
    assert is_charging(19.9, 2.0, 20.0, 0.1) is False
    # current below threshold
    assert is_charging(24.0, 0.05, 20.0, 0.1) is False
    # both below
    assert is_charging(10.0, 0.0, 20.0, 0.1) is False
    # exactly at thresholds
    assert is_charging(20.0, 0.1, 20.0, 0.1) is True


def test_conversion_produces_finite_values():
    v = adc_to_voltage(724.0, 5.0, 7.0, 0.0)
    c = adc_to_current(512.0, 5.0, 2.5, 0.100)
    assert math.isfinite(v)
    assert math.isfinite(c)
