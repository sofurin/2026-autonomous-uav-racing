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
