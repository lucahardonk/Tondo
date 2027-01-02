"""Pure, ROS-independent collision detection for a differential-drive robot."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional


@dataclass(frozen=True)
class DetectorConfig:
    """Initial thresholds; tune from logged driving and docking data."""

    accel_threshold: float = 4.0  # m/s^2 above expected gravity/acceleration
    jerk_threshold: float = 35.0  # m/s^3
    gyro_threshold: float = 1.8  # rad/s, deviation from commanded yaw rate
    stall_min_command: float = 0.08  # m/s
    stall_command_ratio: float = 0.20
    stall_duration: float = 0.35  # s
    stale_timeout: float = 0.50  # s
    dock_min_reverse_speed: float = 0.04  # m/s
    dock_allow_duration: float = 1.5  # s
    event_cooldown: float = 0.60  # s
    gravity: float = 9.80665
    lateral_ratio: float = 1.5


@dataclass
class Event:
    timestamp: float
    direction: str
    intensity: float
    kind: str
    expected_dock: bool
    acceleration: float
    jerk: float
    gyro_delta: float
    commanded_speed: float
    wheel_speed: float


@dataclass
class Metrics:
    imu_samples: int = 0
    cmd_samples: int = 0
    odom_samples: int = 0
    events: int = 0
    expected_dock_events: int = 0
    unexpected_events: int = 0
    rejected_stale_samples: int = 0


class CollisionDetector:
    """Fuse asynchronous IMU, command and wheel-odometry samples.

    IMU acceleration includes gravity. A sample is compared with the expected
    gravity vector, not with zero. Commands and odometry are retained briefly
    so IMU samples can be evaluated without assuming synchronous callbacks.
    """

    def __init__(self, config: Optional[DetectorConfig] = None):
        self.config = config or DetectorConfig()
        self.metrics = Metrics()
        self._imu: Deque[tuple[float, tuple, tuple]] = deque()
        self._cmd: Deque[tuple[float, float, float]] = deque()
        self._odom: Deque[tuple[float, float, float]] = deque()
        self._last_event_time = -math.inf
        self._previous_command: Optional[tuple[float, float]] = None
        self._previous_odom: Optional[tuple[float, float]] = None
        self._stall_since: Optional[float] = None
        self._dock_contact_since: Optional[float] = None
        self.docking = False

    def set_docking(self, enabled: bool, timestamp: float) -> None:
        """Enable only for deliberate reverse docking contact."""
        self.docking = bool(enabled)
        self._dock_contact_since = None
        self._stall_since = None

    def update_command(self, timestamp: float, linear: float, angular: float) -> None:
        self.metrics.cmd_samples += 1
        self._previous_command = (linear, angular)
        self._cmd.append((timestamp, linear, angular))

    def update_odometry(
        self, timestamp: float, linear: float, angular: float
    ) -> None:
        self.metrics.odom_samples += 1
        self._previous_odom = (linear, angular)
        self._odom.append((timestamp, linear, angular))

    def update_imu(
        self,
        timestamp: float,
        acceleration: tuple[float, float, float],
        gyro: tuple[float, float, float],
    ) -> Optional[Event]:
        self.metrics.imu_samples += 1
        self._imu.append((timestamp, acceleration, gyro))
        command = self._nearest(self._cmd, timestamp)
        odometry = self._nearest(self._odom, timestamp)
        if command is None or odometry is None:
            return None
        if timestamp - max(command[0], odometry[0]) > self.config.stale_timeout:
            self.metrics.rejected_stale_samples += 1
            return None

        event = self._evaluate(timestamp, acceleration, gyro, command, odometry)
        self._trim()
        if event is not None:
            self.metrics.events += 1
            if event.expected_dock:
                self.metrics.expected_dock_events += 1
            else:
                self.metrics.unexpected_events += 1
            self._last_event_time = timestamp
        return event

    def _trim(self) -> None:
        cutoff = self._imu[-1][0] - max(
            self.config.stale_timeout * 2,
            self.config.dock_allow_duration * 2,
        )
        while len(self._imu) > 1 and self._imu[0][0] < cutoff:
            self._imu.popleft()
        while self._cmd and self._cmd[0][0] < cutoff:
            self._cmd.popleft()
        while self._odom and self._odom[0][0] < cutoff:
            self._odom.popleft()

    @staticmethod
    def _nearest(samples: Deque[tuple], timestamp: float) -> Optional[tuple]:
        if not samples:
            return None
        return min(samples, key=lambda sample: abs(sample[0] - timestamp))

    def _evaluate(
        self, timestamp: float, acceleration: tuple, gyro: tuple,
        command: tuple, odometry: tuple,
    ) -> Optional[Event]:
        previous_imu = self._imu[-2] if len(self._imu) > 1 else None
        dt = timestamp - previous_imu[0] if previous_imu else 0.0
        if dt <= 0.0 or dt > 0.5:
            return None

        ax, ay, az = acceleration
        gravity = self.config.gravity
        expected_az = gravity if abs(az) > gravity * 0.5 else -gravity
        residual_x = ax
        residual_y = ay
        residual_z = az - expected_az
        acceleration_magnitude = math.sqrt(
            residual_x ** 2 + residual_y ** 2 + residual_z ** 2
        )
        previous_acceleration = previous_imu[1] if previous_imu else acceleration
        jerk = math.sqrt(sum(
            (value - previous) ** 2
            for value, previous in zip(acceleration, previous_acceleration)
        )) / dt
        previous_gyro = previous_imu[2] if previous_imu else gyro
        gyro_delta = math.sqrt(sum(
            (value - previous) ** 2
            for value, previous in zip(gyro, previous_gyro)
        ))
        if self._previous_command is not None:
            gyro_delta = max(gyro_delta, abs(
                gyro[2] - self._previous_command[1]))
        if self._previous_odom is not None:
            gyro_delta = max(gyro_delta, abs(
                gyro[2] - self._previous_odom[1]))

        _, commanded_linear, commanded_angular = command
        _, wheel_linear, wheel_angular = odometry
        speed_error = abs(commanded_linear) - abs(wheel_linear)
        command_age = max(0.0, timestamp - command[0])
        moving_command = abs(commanded_linear) >= self.config.stall_min_command
        stalled = (
            moving_command and command_age <= self.config.stale_timeout
            and speed_error >= max(
                self.config.stall_min_command,
                abs(commanded_linear) * self.config.stall_command_ratio,
            )
        )
        if stalled:
            self._stall_since = self._stall_since or timestamp
        else:
            self._stall_since = None
        stall_detected = (
            self._stall_since is not None
            and timestamp - self._stall_since >= self.config.stall_duration
        )

        impact = (
            acceleration_magnitude >= self.config.accel_threshold
            or jerk >= self.config.jerk_threshold
            or gyro_delta >= self.config.gyro_threshold
        )
        if not impact and not stall_detected:
            return None
        if timestamp - self._last_event_time < self.config.event_cooldown:
            return None

        direction = self._direction(residual_x, residual_y, commanded_linear)
        intensity = max(
            acceleration_magnitude / self.config.accel_threshold,
            jerk / self.config.jerk_threshold,
            gyro_delta / self.config.gyro_threshold,
            abs(speed_error) / max(abs(commanded_linear), 0.1),
        )
        expected_dock = self._is_expected_dock_contact(
            timestamp, direction, commanded_linear, wheel_linear, stall_detected
        )
        kind = "stall" if stall_detected and not impact else "impact"
        return Event(
            timestamp=timestamp,
            direction=direction,
            intensity=round(intensity, 3),
            kind=kind,
            expected_dock=expected_dock,
            acceleration=round(acceleration_magnitude, 3),
            jerk=round(jerk, 3),
            gyro_delta=round(gyro_delta, 3),
            commanded_speed=round(commanded_linear, 3),
            wheel_speed=round(wheel_linear, 3),
        )

    def _direction(self, ax: float, ay: float, commanded_linear: float) -> str:
        if abs(ay) > abs(ax) * self.config.lateral_ratio:
            return "left" if ay > 0.0 else "right"
        if abs(ax) < 0.25 and commanded_linear < 0.0:
            return "back"
        return "front" if ax >= 0.0 or commanded_linear >= 0.0 else "back"

    def _is_expected_dock_contact(
        self, timestamp: float, direction: str, commanded_linear: float,
        wheel_linear: float, stall_detected: bool,
    ) -> bool:
        if not self.docking or direction != "back" or commanded_linear >= 0.0:
            return False
        if abs(commanded_linear) < self.config.dock_min_reverse_speed:
            return False
        if not (stall_detected or wheel_linear * commanded_linear >= 0.0):
            return False
        if self._dock_contact_since is None:
            self._dock_contact_since = timestamp
        return timestamp - self._dock_contact_since <= self.config.dock_allow_duration
