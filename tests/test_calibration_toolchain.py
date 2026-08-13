from pathlib import Path


def test_allan_recorder_is_imu_only_and_defaults_to_three_hours() -> None:
    script = Path(
        "scripts/calibration/record_allan_imu_bag.sh"
    ).read_text(encoding="utf-8")

    assert 'duration_seconds="${1:-10800}"' in script
    assert "/px4/imu" in script
    assert "/vio/imu" not in script
    assert "/fmu/out/vehicle_status_v1" in script
    assert 'grep -q "^arming_state: 1$"' in script
    assert "image_rect_raw" not in script
    assert "/fmu/in/" not in script


def test_calibration_image_pins_official_kalibr_and_allan_sources() -> None:
    dockerfile = Path("docker/calibration/Dockerfile").read_text(
        encoding="utf-8"
    )

    assert "osrf/ros:noetic-desktop-full" in dockerfile
    assert "1f60227442d25e36365ef5f72cd80b9666d73467" in dockerfile
    assert "1d54b602ee7f2ba0427865d63afe4945d913ed24" in dockerfile
    build_script = Path("scripts/calibration/build_toolchain.sh").read_text(
        encoding="utf-8"
    )
    assert "https://codeload.github.com/ethz-asl/kalibr" in build_script
    assert "https://codeload.github.com/ori-drs/allan_variance_ros" in build_script
    assert "sha256sum --check --status" in build_script
    assert "libsuitesparse-dev" in dockerfile
    assert "python3-wxgtk4.0" in dockerfile

    entrypoint = Path("docker/calibration/entrypoint.sh").read_text(
        encoding="utf-8"
    )
    assert 'command_args=("$@")' in entrypoint
    assert "set --" in entrypoint
    assert 'exec "${command_args[@]}"' in entrypoint


def test_rosbag_converter_only_exports_profile_standard_topics() -> None:
    script = Path(
        "scripts/calibration/convert_ros2_to_ros1.sh"
    ).read_text(encoding="utf-8")

    assert "rosbags==0.11.3" in Path(
        "scripts/calibration/requirements.txt"
    ).read_text(encoding="utf-8")
    assert "rosbags-convert" in script
    assert "--include-topic" in script
    assert '"${source_bag}" --profile "${profile}"' in script
    assert "/fmu/out/timesync_status" not in script
    assert "bag_quality.py" in script


def test_bag_tool_setup_has_a_pinned_container_fallback() -> None:
    script = Path("scripts/calibration/setup_bag_tools.sh").read_text(
        encoding="utf-8"
    )

    assert "python3 -m venv" in script
    assert "virtualenv==21.7.0" in script
    assert "run inside the ROS2 container" in script


def test_dynamic_recorder_requires_physical_esc_power_confirmation() -> None:
    script = Path("scripts/calibration/record_target_bag.sh").read_text(
        encoding="utf-8"
    )

    assert "CALIBRATION_ESC_POWER_CONFIRMED_OFF" in script
    assert "/fmu/out/vehicle_status_v1" in script
    assert 'grep -q "^arming_state: 1$"' in script
    assert "/fmu/in/" not in script
    assert '[[ -z "${ROS_DOMAIN_ID:-}" ]]' in script
    assert "export ROS_DOMAIN_ID=0" in script
    assert "--kill-after=60s" in script
    assert "</dev/null" in script


def test_stereo_preflight_is_input_only_and_checks_both_cameras() -> None:
    script = Path(
        "scripts/calibration/preflight_stereo_capture.sh"
    ).read_text(encoding="utf-8")

    assert '[[ -z "${ROS_DOMAIN_ID:-}" ]]' in script
    assert "export ROS_DOMAIN_ID=0" in script
    assert 'grep -q "^arming_state: 1$"' in script
    assert "/camera/realsense2_camera/infra1/image_rect_raw" in script
    assert "/camera/realsense2_camera/infra2/image_rect_raw" in script
    assert "ros2 bag record" in script
    assert "/fmu/in/" not in script


def test_kalibr_wrappers_use_documented_commands_and_read_only_mounts() -> None:
    script = Path("scripts/calibration/run_kalibr.sh").read_text(
        encoding="utf-8"
    )

    assert "kalibr_calibrate_cameras" in script
    assert "kalibr_calibrate_imu_camera" in script
    assert "rosrun kalibr" in script
    assert '--cams "/data/${camchain_yaml}"' in script
    assert "--models pinhole-radtan pinhole-radtan" in script
    assert (
        "--topics /camera/realsense2_camera/infra1/image_rect_raw" in script
    )
    assert "/camera/realsense2_camera/infra2/image_rect_raw" in script
    assert "calibration_approved" not in script


def test_allan_runner_starts_and_waits_for_ros_master() -> None:
    script = Path("scripts/calibration/run_allan.sh").read_text(
        encoding="utf-8"
    )

    assert "roscore" in script
    assert "ROS_MASTER_URI=http://127.0.0.1:11311" in script
    assert "ROS_HOSTNAME=127.0.0.1" in script
    assert "rosparam list" in script
    assert "ROS master did not become ready" in script
    assert "trap" in script
    assert "allan_variance_valid.csv" in script
    assert "NF >= 7" in script
