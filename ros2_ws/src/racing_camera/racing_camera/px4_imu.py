from collections import deque
from dataclasses import dataclass
import math
from typing import Sequence


RELATIVE_TIMESTAMP_INVALID = 2_147_483_647


@dataclass(frozen=True)
class SensorCombinedSample:
    timestamp_us: int
    gyro_rad: Sequence[float]
    accelerometer_m_s2: Sequence[float]
    accelerometer_timestamp_relative_us: int
    accelerometer_clipping: int
    gyro_clipping: int


@dataclass(frozen=True)
class ConvertedImu:
    stamp: tuple[int, int]
    angular_velocity: tuple[float, float, float]
    linear_acceleration: tuple[float, float, float]


class CenteredImuMovingAverage:
    """Flight-baseline odd-window FIR with a centre-sample timestamp."""

    def __init__(
        self,
        *,
        sample_count: int,
        max_sensor_skew_us: int = 2_000,
    ) -> None:
        if sample_count < 1 or sample_count > 9 or sample_count % 2 == 0:
            raise ValueError(
                "sample_count must be an odd integer from 1 to 9"
            )
        self._sample_count = sample_count
        self._max_sensor_skew_us = max_sensor_skew_us
        self._samples: deque[ConvertedImu] = deque(maxlen=sample_count)

    def add(self, sample: SensorCombinedSample) -> ConvertedImu | None:
        converted = convert_sensor_combined(
            sample,
            max_sensor_skew_us=self._max_sensor_skew_us,
        )
        self._samples.append(converted)
        if len(self._samples) < self._sample_count:
            return None

        centre = self._samples[self._sample_count // 2]
        scale = 1.0 / self._sample_count
        angular_velocity = tuple(
            sum(sample.angular_velocity[axis] for sample in self._samples)
            * scale
            for axis in range(3)
        )
        linear_acceleration = tuple(
            sum(sample.linear_acceleration[axis] for sample in self._samples)
            * scale
            for axis in range(3)
        )
        return ConvertedImu(
            stamp=centre.stamp,
            angular_velocity=angular_velocity,
            linear_acceleration=linear_acceleration,
        )


def frd_to_flu(values: Sequence[float]) -> tuple[float, float, float]:
    if len(values) != 3:
        raise ValueError("IMU vector must contain exactly three values")
    x, y, z = (float(value) for value in values)
    return x, -y, -z


def microseconds_to_ros_stamp(timestamp_us: int) -> tuple[int, int]:
    if timestamp_us <= 0:
        raise ValueError("PX4 timestamp must be positive")
    seconds, remaining_microseconds = divmod(int(timestamp_us), 1_000_000)
    return seconds, remaining_microseconds * 1_000


def convert_sensor_combined(
    sample: SensorCombinedSample,
    *,
    max_sensor_skew_us: int,
) -> ConvertedImu:
    if max_sensor_skew_us < 0:
        raise ValueError("maximum sensor skew must not be negative")
    if (
        sample.accelerometer_timestamp_relative_us
        == RELATIVE_TIMESTAMP_INVALID
    ):
        raise ValueError("accelerometer timestamp is invalid")
    if (
        abs(sample.accelerometer_timestamp_relative_us)
        > max_sensor_skew_us
    ):
        raise ValueError("accelerometer/gyro skew exceeds configured limit")
    if sample.accelerometer_clipping or sample.gyro_clipping:
        raise ValueError("IMU clipping detected")

    values = (*sample.gyro_rad, *sample.accelerometer_m_s2)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("IMU values must be finite")

    return ConvertedImu(
        stamp=microseconds_to_ros_stamp(sample.timestamp_us),
        angular_velocity=frd_to_flu(sample.gyro_rad),
        linear_acceleration=frd_to_flu(sample.accelerometer_m_s2),
    )
