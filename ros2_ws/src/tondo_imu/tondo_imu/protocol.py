"""
Pure protocol parsing/conversion for the Yahboom 10-axis IMU module.

No ROS imports: this module is unit-testable with plain pytest.

Frame format (vendor "Communication Protocol.xlsx", YbImuLib V1.0.0):

    0x7E 0x23 LEN FUNC DATA... CHECKSUM

- LEN is the TOTAL frame length in bytes (header included, checksum included).
- CHECKSUM = sum of every byte from Header1 up to (not including) the checksum
  byte, modulo 256.
- Multi-byte values are little-endian.

Report function words (module -> host):
    0x01 version
    0x04 raw accel/gyro/mag  (18 data bytes, 9 x int16)
    0x16 quaternion          (16 data bytes, 4 x float32, order w, x, y, z)
    0x26 euler               (12 data bytes, 3 x float32, radians)
    0x32 barometer           (16 data bytes, 4 x float32)
    0x81 return status

Host -> module commands:
    set_report_rate(rate): 7E 23 07 60 <rate 10..100> 5F <chk>
    request_version():     7E 23 07 80 01 00 <chk>

Scaling (from the vendor library):
    accel: int16 * 16/32767          -> g
    gyro:  int16 * (2000/32767) * pi/180 -> rad/s
    mag:   int16 * 800/32767         -> microTesla
"""

import struct

HEAD1 = 0x7E
HEAD2 = 0x23

FUNC_VERSION = 0x01
FUNC_REPORT_IMU_RAW = 0x04
FUNC_REPORT_IMU_QUAT = 0x16
FUNC_REPORT_IMU_EULER = 0x26
FUNC_REPORT_BARO = 0x32
FUNC_REPORT_RATE = 0x60
FUNC_ALGO_TYPE = 0x61
FUNC_CALIB_IMU = 0x70
FUNC_CALIB_MAG = 0x71
FUNC_CALIB_BARO = 0x72
FUNC_CALIB_TEMP = 0x73
FUNC_REQUEST_DATA = 0x80
FUNC_RETURN_STATE = 0x81
FUNC_RESET_FLASH = 0xA0

# Maximum payload we accept for a single frame (func + data + checksum).
MAX_FRAME_LEN = 64

# Data length per report function word (bytes after FUNC, before CHECKSUM).
DATA_LENGTHS = {
    FUNC_VERSION: 3,
    FUNC_REPORT_IMU_RAW: 18,
    FUNC_REPORT_IMU_QUAT: 16,
    FUNC_REPORT_IMU_EULER: 12,
    FUNC_REPORT_BARO: 16,
    FUNC_RETURN_STATE: 2,
}

STANDARD_GRAVITY = 9.80665  # m/s^2, REP-103
MICROTESLA_TO_TESLA = 1e-6


class ProtocolError(Exception):
    """Raised for malformed frames or invalid arguments."""


def build_frame(func, data=b''):
    """Build a frame: 0x7E 0x23 LEN FUNC DATA CHECKSUM."""
    if len(data) > MAX_FRAME_LEN - 5:
        raise ProtocolError('payload too large')
    length = 5 + len(data)  # head1, head2, len, func, checksum, + data
    frame = bytearray([HEAD1, HEAD2, length, func])
    frame += data
    frame.append(sum(frame) & 0xFF)
    return bytes(frame)


def set_report_rate(rate):
    """Command to set the module output rate (Hz, clamped to 10..100)."""
    rate = max(10, min(100, int(rate)))
    return build_frame(FUNC_REPORT_RATE, bytes([rate, 0x5F]))


def request_version():
    """Command to request the firmware version."""
    return build_frame(FUNC_REQUEST_DATA, bytes([FUNC_VERSION, 0x00]))


def _parse_raw(data):
    """Raw report -> dict with SI-ish vendor units."""
    values = struct.unpack('<9h', data)
    accel_ratio = 16.0 / 32767.0          # g
    gyro_ratio = (2000.0 / 32767.0) * (3.141592653589793 / 180.0)  # rad/s
    mag_ratio = 800.0 / 32767.0           # microTesla
    return {
        'accel_g': tuple(v * accel_ratio for v in values[0:3]),
        'gyro_rads': tuple(v * gyro_ratio for v in values[3:6]),
        'mag_ut': tuple(v * mag_ratio for v in values[6:9]),
    }


def _parse_quat(data):
    """Quaternion report -> (w, x, y, z) as sent by the module."""
    return struct.unpack('<4f', data)


def _parse_euler(data):
    """Euler report -> (roll, pitch, yaw) in radians."""
    return struct.unpack('<3f', data)


def _parse_baro(data):
    """Barometer report -> height[m], temperature[C], pressure[Pa], reference[Pa]."""
    return struct.unpack('<4f', data)


def convert_frame(func, data):
    """
    Convert a validated frame payload into a Python dict.

    Returns None for function words this driver does not publish.
    Raises ProtocolError if the data length does not match the function word.
    """
    expected = DATA_LENGTHS.get(func)
    if expected is not None and len(data) != expected:
        raise ProtocolError(
            'func 0x%02X: expected %d data bytes, got %d'
            % (func, expected, len(data)))

    if func == FUNC_REPORT_IMU_RAW:
        return {'type': 'raw', **_parse_raw(data)}
    if func == FUNC_REPORT_IMU_QUAT:
        w, x, y, z = _parse_quat(data)
        return {'type': 'quat', 'w': w, 'x': x, 'y': y, 'z': z}
    if func == FUNC_REPORT_IMU_EULER:
        roll, pitch, yaw = _parse_euler(data)
        return {'type': 'euler', 'roll': roll, 'pitch': pitch, 'yaw': yaw}
    if func == FUNC_REPORT_BARO:
        height, temperature, pressure, reference = _parse_baro(data)
        return {
            'type': 'baro',
            'height_m': height,
            'temperature_c': temperature,
            'pressure_pa': pressure,
            'pressure_reference_pa': reference,
        }
    if func == FUNC_VERSION:
        return {'type': 'version', 'major': data[0], 'minor': data[1],
                'patch': data[2]}
    if func == FUNC_RETURN_STATE:
        return {'type': 'status', 'func': data[0], 'state': data[1]}
    return None


class FrameParser:
    """
    Incremental byte-stream parser with resynchronization.

    Feed arbitrary chunks (partial frames, concatenated frames, garbage).
    Valid frames are returned as (func, data_bytes) tuples via ``feed``;
    invalid frames are counted and skipped.
    """

    def __init__(self):
        self._buffer = bytearray()
        self.invalid_frames = 0
        self.resyncs = 0

    def feed(self, chunk):
        """Feed bytes; return a list of (func, data) for each valid frame."""
        self._buffer += chunk
        frames = []
        while True:
            frame = self._next_frame()
            if frame is None:
                break
            func, data = frame
            frames.append((func, data))
        return frames

    def _next_frame(self):
        buf = self._buffer
        # Resynchronize on the 2-byte header.
        while True:
            try:
                idx = buf.index(HEAD1)
            except ValueError:
                if buf:
                    self.resyncs += 1
                buf.clear()
                return None
            if idx > 0:
                self.resyncs += 1
                del buf[:idx]
            if len(buf) < 2:
                return None
            if buf[1] != HEAD2:
                # 0x7E not followed by 0x23: drop one byte and retry,
                # so a payload 0x7E 0x7E 0x23 still resynchronizes.
                self.resyncs += 1
                del buf[0]
                continue
            break

        if len(buf) < 3:
            return None
        length = buf[2]
        if length < 5 or length > MAX_FRAME_LEN:
            # Impossible length: garbage. Drop the header and resync.
            self.invalid_frames += 1
            self.resyncs += 1
            del buf[:2]
            return self._next_frame()
        if len(buf) < length:
            return None  # partial frame, wait for more bytes

        frame = bytes(buf[:length])
        checksum = sum(frame[:-1]) & 0xFF
        if checksum != frame[-1]:
            self.invalid_frames += 1
            # Drop only the first header byte: the rest may contain a valid
            # header that we can resynchronize on.
            del buf[0]
            return self._next_frame()

        del buf[:length]
        return frame[3], frame[4:-1]
