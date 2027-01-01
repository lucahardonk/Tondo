"""
Unit tests for the pure Yahboom IMU protocol parser.

All frames below are SYNTHETIC, built with the same build_frame() helper the
vendor protocol document describes. They are not recordings from hardware.
"""

import math
import struct

import pytest

from tondo_imu import protocol
from tondo_imu.protocol import FrameParser, ProtocolError


def raw_frame(accel=(0, 0, 16384), gyro=(0, 0, 0), mag=(0, 0, 0)):
    """Synthetic raw report from physical units (g, rad/s, microTesla)."""
    accel_ratio = 16.0 / 32767.0
    gyro_ratio = (2000.0 / 32767.0) * (math.pi / 180.0)
    mag_ratio = 800.0 / 32767.0
    values = [int(round(v / accel_ratio)) for v in accel]
    values += [int(round(v / gyro_ratio)) for v in gyro]
    values += [int(round(v / mag_ratio)) for v in mag]
    values = [max(-32768, min(32767, v)) for v in values]
    return protocol.build_frame(
        protocol.FUNC_REPORT_IMU_RAW, struct.pack('<9h', *values))


def quat_frame(w=1.0, x=0.0, y=0.0, z=0.0):
    return protocol.build_frame(
        protocol.FUNC_REPORT_IMU_QUAT, struct.pack('<4f', w, x, y, z))


def baro_frame(height=12.5, temperature=27.0, pressure=100325.0,
               reference=101325.0):
    return protocol.build_frame(
        protocol.FUNC_REPORT_BARO,
        struct.pack('<4f', height, temperature, pressure, reference))


def euler_frame(roll=0.1, pitch=-0.2, yaw=0.3):
    return protocol.build_frame(
        protocol.FUNC_REPORT_IMU_EULER, struct.pack('<3f', roll, pitch, yaw))


def test_build_frame_layout_and_checksum():
    frame = quat_frame()
    assert frame[0] == 0x7E
    assert frame[1] == 0x23
    assert frame[2] == len(frame)  # LEN = total frame length
    assert frame[3] == protocol.FUNC_REPORT_IMU_QUAT
    assert frame[-1] == sum(frame[:-1]) & 0xFF


def test_set_report_rate_command():
    cmd = protocol.set_report_rate(50)
    assert cmd == bytes([0x7E, 0x23, 0x07, 0x60, 50, 0x5F,
                         (0x7E + 0x23 + 0x07 + 0x60 + 50 + 0x5F) & 0xFF])
    # Clamped to the documented 10..100 Hz range.
    assert protocol.set_report_rate(1)[4] == 10
    assert protocol.set_report_rate(500)[4] == 100


def test_request_version_command():
    assert protocol.request_version() == bytes(
        [0x7E, 0x23, 0x07, 0x80, 0x01, 0x00, 0x29])


def test_parse_raw_si_conversions():
    parser = FrameParser()
    frames = parser.feed(raw_frame(
        accel=(0.0, 0.0, 1.0), gyro=(0.0, 0.0, 1.0), mag=(800.0, 0.0, 0.0)))
    assert len(frames) == 1
    func, data = frames[0]
    assert func == protocol.FUNC_REPORT_IMU_RAW
    sample = protocol.convert_frame(func, data)
    assert sample['type'] == 'raw'
    # Accel: 1 g -> 9.80665 m/s^2 after node conversion.
    assert sample['accel_g'][2] == pytest.approx(1.0, abs=1e-3)
    # Gyro: 1 rad/s.
    assert sample['gyro_rads'][2] == pytest.approx(1.0, abs=1e-3)
    # Mag: full-scale 800 uT saturates the int16 range; check scaling instead.
    assert sample['mag_ut'][0] == pytest.approx(800.0, abs=1.0)
    assert sample['mag_ut'][0] <= 800.0


def test_parse_negative_raw_values():
    parser = FrameParser()
    frames = parser.feed(raw_frame(accel=(0.0, 0.0, -1.0)))
    sample = protocol.convert_frame(*frames[0])
    assert sample['accel_g'][2] == pytest.approx(-1.0, abs=1e-3)


def test_parse_quaternion_component_order():
    # Module order is w, x, y, z (little-endian float32).
    parser = FrameParser()
    frames = parser.feed(quat_frame(w=0.5, x=0.5, y=-0.5, z=0.5))
    sample = protocol.convert_frame(*frames[0])
    assert sample['type'] == 'quat'
    assert (sample['w'], sample['x'], sample['y'], sample['z']) == (
        pytest.approx(0.5), pytest.approx(0.5),
        pytest.approx(-0.5), pytest.approx(0.5))


def test_parse_baro_pressure_pascal():
    parser = FrameParser()
    frames = parser.feed(baro_frame())
    sample = protocol.convert_frame(*frames[0])
    assert sample['type'] == 'baro'
    assert sample['pressure_pa'] == pytest.approx(100325.0, rel=1e-5)
    assert sample['height_m'] == pytest.approx(12.5, rel=1e-5)
    assert sample['temperature_c'] == pytest.approx(27.0, rel=1e-5)


def test_parse_euler_radians():
    parser = FrameParser()
    frames = parser.feed(euler_frame())
    sample = protocol.convert_frame(*frames[0])
    assert sample['roll'] == pytest.approx(0.1, abs=1e-6)
    assert sample['pitch'] == pytest.approx(-0.2, abs=1e-6)
    assert sample['yaw'] == pytest.approx(0.3, abs=1e-6)


def test_split_frame_across_reads():
    frame = quat_frame()
    parser = FrameParser()
    assert parser.feed(frame[:5]) == []
    assert parser.feed(frame[5:11]) == []
    frames = parser.feed(frame[11:])
    assert len(frames) == 1
    assert frames[0][0] == protocol.FUNC_REPORT_IMU_QUAT


def test_concatenated_frames():
    parser = FrameParser()
    stream = raw_frame() + quat_frame() + baro_frame() + euler_frame()
    frames = parser.feed(stream)
    funcs = [f for f, _ in frames]
    assert funcs == [protocol.FUNC_REPORT_IMU_RAW,
                     protocol.FUNC_REPORT_IMU_QUAT,
                     protocol.FUNC_REPORT_BARO,
                     protocol.FUNC_REPORT_IMU_EULER]


def test_byte_by_byte_feed():
    stream = raw_frame() + quat_frame()
    parser = FrameParser()
    frames = []
    for i in range(len(stream)):
        frames.extend(parser.feed(stream[i:i + 1]))
    assert len(frames) == 2


def test_checksum_error_is_rejected_and_resynchronized():
    good = quat_frame()
    bad = bytearray(raw_frame())
    bad[-1] ^= 0xFF  # corrupt checksum
    parser = FrameParser()
    frames = parser.feed(bytes(bad) + good)
    assert len(frames) == 1
    assert frames[0][0] == protocol.FUNC_REPORT_IMU_QUAT
    assert parser.invalid_frames == 1


def test_garbage_before_frame():
    parser = FrameParser()
    frames = parser.feed(b'\x00\x11\x22\x33' + quat_frame())
    assert len(frames) == 1
    assert frames[0][0] == protocol.FUNC_REPORT_IMU_QUAT
    assert parser.resyncs >= 1


def test_garbage_with_fake_header():
    # 0x7E not followed by 0x23 must not swallow the real frame.
    parser = FrameParser()
    frames = parser.feed(b'\x7E\x99\x7E\x23\x05\x01' + quat_frame())
    assert len(frames) == 1
    assert frames[0][0] == protocol.FUNC_REPORT_IMU_QUAT


def test_implausible_length_resynchronizes():
    parser = FrameParser()
    garbage = bytes([0x7E, 0x23, 0xFF, 0x01, 0x02])
    frames = parser.feed(garbage + quat_frame())
    assert len(frames) == 1
    assert frames[0][0] == protocol.FUNC_REPORT_IMU_QUAT
    assert parser.invalid_frames >= 1


def test_header_inside_garbage_resync():
    # 0x7E 0x7E 0x23 ... : the second 0x7E starts a valid header.
    parser = FrameParser()
    frames = parser.feed(b'\x7E' + quat_frame())
    assert len(frames) == 1


def test_wrong_data_length_raises():
    with pytest.raises(ProtocolError):
        protocol.convert_frame(protocol.FUNC_REPORT_IMU_RAW, b'\x00' * 5)


def test_unknown_function_word_ignored():
    parser = FrameParser()
    frame = protocol.build_frame(0x55, b'\x01\x02\x03')
    frames = parser.feed(frame)
    assert len(frames) == 1
    assert protocol.convert_frame(*frames[0]) is None


def test_version_and_status_frames():
    parser = FrameParser()
    frames = parser.feed(protocol.build_frame(
        protocol.FUNC_VERSION, bytes([1, 2, 3])))
    sample = protocol.convert_frame(*frames[0])
    assert sample == {'type': 'version', 'major': 1, 'minor': 2, 'patch': 3}
    frames = parser.feed(protocol.build_frame(
        protocol.FUNC_RETURN_STATE, bytes([0x70, 0x01])))
    sample = protocol.convert_frame(*frames[0])
    assert sample == {'type': 'status', 'func': 0x70, 'state': 1}
