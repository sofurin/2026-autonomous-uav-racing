from pathlib import Path


SCRIPT = Path("scripts/record_vio_static_bag.sh")


def test_static_vio_recorder_enforces_disarmed_state_and_topic_contract() -> None:
    script = SCRIPT.read_text(encoding="utf-8")

    assert "/fmu/out/vehicle_status_v1" in script
    assert 'grep -q "^arming_state: 1$"' in script
    assert "/px4/imu" in script
    assert "/camera/realsense2_camera/infra1/image_rect_raw" in script
    assert "/camera/realsense2_camera/infra2/image_rect_raw" in script
    assert "/camera/realsense2_camera/infra1/camera_info" in script
    assert "/camera/realsense2_camera/infra2/camera_info" in script
    assert "/vio/imu" not in script
    assert "/camera/camera/" not in script
    assert "/fmu/out/timesync_status" in script
    assert "/fmu/in/" not in script


def test_static_vio_recorder_has_bounded_duration_and_graceful_shutdown() -> None:
    script = SCRIPT.read_text(encoding="utf-8")

    assert "duration_seconds" in script
    assert "--signal=INT" in script
    assert "metadata.yaml" in script
