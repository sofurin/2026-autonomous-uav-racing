import math

import pytest

from racing_camera.px4_imu import (
    CenteredImuMovingAverage,
    SensorCombinedSample,
    convert_sensor_combined,
    frd_to_flu,
    microseconds_to_ros_stamp,
)


def _sample(**overrides) -> SensorCombinedSample:
    values = {
        "timestamp_us": 1_785_076_179_781_176,
        "gyro_rad": (1.0, 2.0, 3.0),
        "accelerometer_m_s2": (4.0, 5.0, 6.0),
        "accelerometer_timestamp_relative_us": 0,
        "accelerometer_clipping": 0,
        "gyro_clipping": 0,
    }
    values.update(overrides)
    return SensorCombinedSample(**values)


def test_frd_vectors_are_converted_to_ros_flu() -> None:
    assert frd_to_flu((1.0, 2.0, 3.0)) == (1.0, -2.0, -3.0)


def test_px4_microseconds_are_converted_without_losing_precision() -> None:
    seconds, nanoseconds = microseconds_to_ros_stamp(1_785_076_179_781_176)

    assert seconds == 1_785_076_179
    assert nanoseconds == 781_176_000


def test_valid_sensor_combined_sample_produces_flu_imu_values() -> None:
    converted = convert_sensor_combined(_sample(), max_sensor_skew_us=2_000)

    assert converted.stamp == (1_785_076_179, 781_176_000)
    assert converted.angular_velocity == (1.0, -2.0, -3.0)
    assert converted.linear_acceleration == (4.0, -5.0, -6.0)


def test_centered_moving_average_uses_middle_sample_timestamp() -> None:
    moving_average = CenteredImuMovingAverage(sample_count=3)

    assert moving_average.add(_sample(timestamp_us=1_000_000)) is None
    assert moving_average.add(
        _sample(
            timestamp_us=1_010_000,
            gyro_rad=(4.0, 5.0, 6.0),
            accelerometer_m_s2=(7.0, 8.0, 9.0),
        )
    ) is None
    converted = moving_average.add(
        _sample(
            timestamp_us=1_020_000,
            gyro_rad=(7.0, 8.0, 9.0),
            accelerometer_m_s2=(10.0, 11.0, 12.0),
        )
    )

    assert converted is not None
    assert converted.stamp == (1, 10_000_000)
    assert converted.angular_velocity == (4.0, -5.0, -6.0)
    assert converted.linear_acceleration == (7.0, -8.0, -9.0)


@pytest.mark.parametrize("sample_count", [0, 2, 10])
def test_centered_moving_average_requires_odd_window_from_one_to_nine(
    sample_count,
) -> None:
    with pytest.raises(ValueError, match="odd integer from 1 to 9"):
        CenteredImuMovingAverage(sample_count=sample_count)


@pytest.mark.parametrize(
    ("overrides", "error"),
    [
        ({"timestamp_us": 0}, "timestamp"),
        (
            {"accelerometer_timestamp_relative_us": 2_147_483_647},
            "accelerometer timestamp",
        ),
        ({"accelerometer_timestamp_relative_us": 2_001}, "skew"),
        ({"accelerometer_clipping": 1}, "clipping"),
        ({"gyro_clipping": 4}, "clipping"),
        ({"gyro_rad": (math.nan, 0.0, 0.0)}, "finite"),
    ],
)
def test_invalid_or_degraded_samples_are_rejected(overrides, error) -> None:
    with pytest.raises(ValueError, match=error):
        convert_sensor_combined(_sample(**overrides), max_sensor_skew_us=2_000)
