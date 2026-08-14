from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path("ros2_ws/src/racing_camera")
sys.path.insert(0, str(PACKAGE_ROOT))
try:
    from racing_camera.vio_config import validate_openvins_config
finally:
    sys.path.pop(0)


def _write_valid_config(directory: Path) -> Path:
    estimator = directory / "estimator_config.yaml"
    estimator.write_text(
        '%YAML:1.0\n'
        'relative_config_imu: "kalibr_imu_chain.yaml"\n'
        'relative_config_imucam: "kalibr_imucam_chain.yaml"\n',
        encoding="utf-8",
    )
    (directory / "kalibr_imu_chain.yaml").write_text(
        '%YAML:1.0\n'
        'rostopic: "/px4/imu"\n',
        encoding="utf-8",
    )
    (directory / "kalibr_imucam_chain.yaml").write_text(
        '%YAML:1.0\n'
        'cam0:\n'
        '  rostopic: "/camera/realsense2_camera/infra1/image_rect_raw"\n'
        'cam1:\n'
        '  rostopic: "/camera/realsense2_camera/infra2/image_rect_raw"\n',
        encoding="utf-8",
    )
    return estimator


def test_reviewed_openvins_config_with_expected_topics_is_accepted(
    tmp_path: Path,
) -> None:
    estimator = _write_valid_config(tmp_path)

    assert validate_openvins_config(str(estimator), approved=True) == estimator


def test_openvins_config_requires_explicit_calibration_approval(
    tmp_path: Path,
) -> None:
    estimator = _write_valid_config(tmp_path)

    with pytest.raises(ValueError, match="approved"):
        validate_openvins_config(str(estimator), approved=False)


def test_openvins_config_requires_referenced_calibration_files(
    tmp_path: Path,
) -> None:
    estimator = _write_valid_config(tmp_path)
    (tmp_path / "kalibr_imucam_chain.yaml").unlink()

    with pytest.raises(ValueError, match="kalibr_imucam_chain.yaml"):
        validate_openvins_config(str(estimator), approved=True)


def test_openvins_config_rejects_topics_outside_the_hardware_contract(
    tmp_path: Path,
) -> None:
    estimator = _write_valid_config(tmp_path)
    (tmp_path / "kalibr_imu_chain.yaml").write_text(
        'rostopic: "/imu0"\n', encoding="utf-8"
    )

    with pytest.raises(ValueError, match="/px4/imu"):
        validate_openvins_config(str(estimator), approved=True)


def test_hardware_launch_keeps_vio_and_fusion_opt_in() -> None:
    hardware_launch = Path(
        "ros2_ws/src/racing_bringup/launch/hardware.launch.py"
    ).read_text(encoding="utf-8")

    assert 'DeclareLaunchArgument("start_vio_inputs", default_value="false")' in (
        hardware_launch
    )
    assert 'DeclareLaunchArgument("start_openvins", default_value="false")' in (
        hardware_launch
    )
    assert '"calibration_approved": calibration_approved' in hardware_launch
    assert '"start_camera": start_camera' in hardware_launch
    assert '"start_imu_bridge": start_imu_bridge' in hardware_launch
    assert '"start_rviz": start_rviz' in hardware_launch


def test_d435_launch_uses_stereo_infra_and_does_not_enable_px4_fusion() -> None:
    launch_file = Path(
        "ros2_ws/src/racing_camera/launch/d435_vio.launch.py"
    ).read_text(encoding="utf-8")

    assert '"enable_infra1": True' in launch_file
    assert '"enable_infra2": True' in launch_file
    assert '"enable_color": enable_color' in launch_file
    assert 'package="racing_camera"' in launch_file
    assert 'executable="px4_imu_bridge"' in launch_file
    assert '"input_topic": "fmu/out/sensor_combined"' in launch_file
    assert '"output_topic": "/px4/imu"' in launch_file
    assert "/fmu/in/" not in launch_file


def test_d435_launch_uses_the_verified_realsense_node_identity() -> None:
    launch_file = Path(
        "ros2_ws/src/racing_camera/launch/d435_vio.launch.py"
    ).read_text(encoding="utf-8")

    assert 'package="realsense2_camera"' in launch_file
    assert 'executable="realsense2_camera_node"' in launch_file
    assert 'namespace="camera"' in launch_file
    assert 'name="realsense2_camera"' in launch_file
    assert '"camera_name": "camera"' in launch_file


def test_hardware_launch_keeps_visual_odometry_bridge_opt_in() -> None:
    launch_file = Path(
        "ros2_ws/src/racing_bringup/launch/hardware.launch.py"
    ).read_text(encoding="utf-8")

    assert '"start_visual_odometry_bridge", default_value="false"' in launch_file
    assert 'package="racing_localization"' in launch_file
    assert 'executable="odom_bridge"' in launch_file
    assert '"odom_topic_in": "/ov_msckf/odomimu"' in launch_file
    assert '"pose_topic_in": "/ov_msckf/poseimu"' in launch_file
    assert '"forward_velocity": False' in launch_file


def test_visual_odometry_bridge_has_a_canonical_localization_package() -> None:
    package_root = Path("ros2_ws/src/racing_localization")
    package = (package_root / "package.xml").read_text(encoding="utf-8")
    cmake = (package_root / "CMakeLists.txt").read_text(encoding="utf-8")

    assert "<name>racing_localization</name>" in package
    assert "<depend>px4_ros2_cpp</depend>" in package
    assert "add_executable(odom_bridge src/odom_bridge.cpp)" in cmake
    assert "ament_target_dependencies(odom_bridge" in cmake


def test_repository_topic_contract_matches_verified_flight_topics() -> None:
    contract = Path(
        "ros2_ws/src/racing_camera/config/topic_contract.yaml"
    ).read_text(encoding="utf-8")

    assert "imu_topic: /px4/imu" in contract
    assert (
        "infra1_image_topic: "
        "/camera/realsense2_camera/infra1/image_rect_raw"
    ) in contract
    assert (
        "infra2_image_topic: "
        "/camera/realsense2_camera/infra2/image_rect_raw"
    ) in contract
    assert "/vio/imu" not in contract
    assert "/camera/camera/" not in contract


def test_low_hover_launch_uses_safe_stationary_mission_defaults() -> None:
    launch_file = Path(
        "ros2_ws/src/racing_bringup/launch/low_hover.launch.py"
    ).read_text(encoding="utf-8")

    assert '"start_vio_inputs": "true"' in launch_file
    assert '"start_camera": start_camera' in launch_file
    assert '"start_imu_bridge": start_imu_bridge' in launch_file
    assert '"start_rviz": start_rviz' in launch_file
    assert '"start_openvins": "true"' in launch_file
    assert '"calibration_approved": "true"' in launch_file
    assert '"start_visual_odometry_bridge": "true"' in launch_file
    assert '"start_offboard_controller": "true"' in launch_file
    assert '"allow_mission_start": "true"' in launch_file
    assert '"allow_arming_command": "false"' in launch_file
    assert '"auto_start": "false"' in launch_file
    assert '"takeoff_altitude_m": "0.5"' in launch_file
    assert '"forward_distance_m": "0.0"' in launch_file
    assert '"max_altitude_m": "1.0"' in launch_file
    assert '"max_horizontal_distance_m": "1.0"' in launch_file
    assert '"/root/docker_ws/calibration-work/"' in launch_file
    assert '"openvins-reviewed-20260804/estimator_config.yaml"' in launch_file


def test_low_hover_launch_owns_the_udp_xrce_agent_lifecycle() -> None:
    launch_file = Path(
        "ros2_ws/src/racing_bringup/launch/low_hover.launch.py"
    ).read_text(encoding="utf-8")

    assert 'DeclareLaunchArgument("start_xrce_agent", default_value="true")' in (
        launch_file
    )
    assert 'DeclareLaunchArgument("xrce_agent_port", default_value="8888")' in (
        launch_file
    )
    assert '"start_xrce_agent": start_xrce_agent' in launch_file
    assert '"xrce_transport": "udp4"' in launch_file
    assert '"xrce_agent_port": xrce_agent_port' in launch_file


def test_low_hover_rviz_is_available_but_disabled_by_default() -> None:
    low_hover_launch = Path(
        "ros2_ws/src/racing_bringup/launch/low_hover.launch.py"
    ).read_text(encoding="utf-8")
    d435_launch = Path(
        "ros2_ws/src/racing_camera/launch/d435_vio.launch.py"
    ).read_text(encoding="utf-8")

    assert 'DeclareLaunchArgument("start_rviz", default_value="false")' in (
        low_hover_launch
    )
    assert '"start_rviz": start_rviz' in low_hover_launch
    assert '"rviz_enable": LaunchConfiguration("start_rviz")' in d435_launch


def test_hardware_launch_respawns_agent_only_while_launch_is_running() -> None:
    launch_file = Path(
        "ros2_ws/src/racing_bringup/launch/hardware.launch.py"
    ).read_text(encoding="utf-8")

    assert "respawn=True" in launch_file
    assert "respawn_delay=2.0" in launch_file
