from pathlib import Path
import sys


CALIBRATION_SCRIPTS = Path("scripts/calibration")
sys.path.insert(0, str(CALIBRATION_SCRIPTS))
try:
    from bag_quality import conversion_topics, evaluate_metadata
finally:
    sys.path.pop(0)


def _metadata(duration_seconds: float, imu_count: int) -> dict:
    return {
        "rosbag2_bagfile_information": {
            "duration": {
                "nanoseconds": int(duration_seconds * 1_000_000_000)
            },
            "message_count": imu_count,
            "topics_with_message_count": [
                {
                    "topic_metadata": {
                        "name": "/px4/imu",
                        "type": "sensor_msgs/msg/Imu",
                    },
                    "message_count": imu_count,
                }
            ],
        }
    }


def test_five_minute_static_bag_is_valid_but_too_short_for_allan() -> None:
    report = evaluate_metadata(_metadata(299.806789068, 29_980), "allan")

    assert report["valid"] is True
    assert report["suitable"] is False
    assert report["topics"]["/px4/imu"]["rate_hz"] == 99.998
    assert "duration_below_10800_seconds" in report["problems"]


def test_three_hour_static_bag_is_suitable_for_allan() -> None:
    report = evaluate_metadata(_metadata(10_800.0, 1_080_000), "allan")

    assert report["valid"] is True
    assert report["suitable"] is True
    assert report["problems"] == []


def test_missing_required_topic_is_invalid() -> None:
    report = evaluate_metadata(_metadata(10_800.0, 1_080_000), "stereo")

    assert report["valid"] is False
    assert (
        "missing_topic:/camera/realsense2_camera/infra1/image_rect_raw"
    ) in (
        report["problems"]
    )


def test_conversion_only_keeps_standard_messages_needed_by_profile() -> None:
    assert conversion_topics("allan") == ("/px4/imu",)
    assert conversion_topics("stereo") == (
        "/camera/realsense2_camera/infra1/image_rect_raw",
        "/camera/realsense2_camera/infra2/image_rect_raw",
    )
    assert conversion_topics("imu-camera") == (
        "/px4/imu",
        "/camera/realsense2_camera/infra1/image_rect_raw",
        "/camera/realsense2_camera/infra2/image_rect_raw",
    )
