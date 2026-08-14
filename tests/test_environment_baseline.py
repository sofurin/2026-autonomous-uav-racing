from pathlib import Path
import re
import os
import subprocess
import sys

# Repository-level tests are invoked from the checkout root. Keeping the base
# relative avoids WSL drvfs path-encoding issues with Chinese host directories.
REPOSITORY_ROOT = Path(".")


def _read(relative_path: str) -> str:
    return (REPOSITORY_ROOT / relative_path).read_text(encoding="utf-8")


def test_external_dependencies_are_machine_readable_and_pinned() -> None:
    repositories = _read("dependencies.repos")

    expected_revisions = {
        "Micro-XRCE-DDS-Agent": "155cfaaf8b7abac2e85d4a62d3649b09ace0be55",
    }
    for repository, revision in expected_revisions.items():
        assert repository in repositories
        assert re.search(rf"version:\s*{revision}\b", repositories)


def test_container_image_has_a_pinned_nuc_stage() -> None:
    dockerfile = _read("docker/Dockerfile")

    assert (
        "FROM osrf/ros:humble-desktop@sha256:"
        "3d87cf339919a85cff7743ec9ba5e7ec81ccc26c9f722f1c7a6af5008dfdc128 AS base"
        in dockerfile
    )
    assert "FROM base AS nuc" in dockerfile
    assert "vcs import" in dockerfile
    assert "FROM base AS simulation" not in dockerfile
    assert "MicroXRCEAgent" in dockerfile
    assert "PX4-Autopilot" not in dockerfile
    assert "PX4_AUTOPILOT_DIR" not in dockerfile
    assert "/opt/px4_msgs" not in dockerfile
    assert "libceres-dev" in dockerfile
    assert "libopencv-contrib-dev" in dockerfile
    assert "USER racing" in dockerfile


def test_compose_nuc_profile_shares_the_project_and_keeps_bringup_manual() -> None:
    compose = _read("compose.yaml")

    assert "simulation:" not in compose
    assert "nuc:" in compose
    assert 'profiles: ["nuc"]' in compose
    assert "network_mode: host" in compose
    assert "./:/workspace/project" in compose
    assert 'command: ["sleep", "infinity"]' in compose
    assert "ros2 launch" not in compose
    assert "PX4_XRCE_TRANSPORT" not in compose
    assert "PX4_SERIAL_DEVICE" not in compose


def test_entrypoint_sources_ros_but_does_not_guess_a_project_overlay() -> None:
    entrypoint = _read("docker/entrypoint.sh")

    assert "source /opt/ros/humble/setup.bash" in entrypoint
    assert "/opt/px4_msgs" not in entrypoint
    assert "/workspace/project/install/setup.bash" not in entrypoint
    assert 'exec "$@"' in entrypoint


def test_example_environment_does_not_select_a_real_flight_controller() -> None:
    environment = _read(".env.example")

    assert "ROS_DOMAIN_ID=0" in environment
    assert "PX4_XRCE_TRANSPORT" not in environment
    assert "PX4_SERIAL_DEVICE" not in environment
    assert "/dev/ttyUSB0" not in environment
    assert "/dev/ttyACM0" not in environment


def test_hardware_launch_is_the_preserved_nuc_entrypoint() -> None:
    hardware_launch = _read("src/uav_bringup/launch/hardware.launch.py")

    assert 'DeclareLaunchArgument("start_xrce_agent", default_value="true")' in hardware_launch
    assert 'DeclareLaunchArgument("mission_profile", default_value="hover")' in hardware_launch
    assert 'DeclareLaunchArgument("auto_start", default_value="true")' in hardware_launch
    assert '"auto_start": LaunchConfiguration("auto_start")' in hardware_launch
    assert 'package="uav_controller", executable="imu_bridge"' in hardware_launch
    assert 'package="uav_controller", executable="odom_bridge"' in hardware_launch
    assert 'FindPackageShare("ov_msckf")' in hardware_launch


def test_x11_authorization_targets_the_matching_host_user_not_root() -> None:
    authorization = _read("scripts/authorize_gazebo_x11.sh")

    assert "xhost +SI:localuser:root" not in authorization
    assert 'container_uid="${RACING_UID:-$(id -u)}"' in authorization
    assert "xhost +SI:localuser:" in authorization


def test_environment_helper_rejects_unknown_profiles() -> None:
    helper = REPOSITORY_ROOT / "scripts" / "environment.sh"

    result = subprocess.run(
        ["bash", str(helper), "flight", "up"],
        check=False,
        capture_output=True,
        text=True,
    )

    assert result.returncode == 2
    assert "Expected nuc" in result.stderr


def test_environment_helper_starts_then_enters_the_selected_service(
    tmp_path: Path,
) -> None:
    helper = REPOSITORY_ROOT / "scripts" / "environment.sh"
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    docker_log = tmp_path / "docker.log"
    fake_docker = fake_bin / "docker"
    fake_docker.write_text(
        "#!/usr/bin/env bash\n"
        'printf "%s\\n" "$*" >>"$DOCKER_LOG"\n',
        encoding="utf-8",
    )
    fake_docker.chmod(0o755)

    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["DOCKER_LOG"] = str(docker_log)
    result = subprocess.run(
        ["bash", str(helper), "nuc", "shell"],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert docker_log.read_text(encoding="utf-8").splitlines() == [
        "compose --profile nuc up -d nuc",
        "compose --profile nuc exec nuc bash",
    ]


def test_workspace_helper_builds_the_isolated_nuc_profile_and_tests(
    tmp_path: Path,
) -> None:
    helper = (REPOSITORY_ROOT / "scripts" / "build_workspace.sh").resolve()
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    colcon_log = tmp_path / "colcon.log"
    fake_colcon = fake_bin / "colcon"
    fake_colcon.write_text(
        "#!/usr/bin/env bash\n"
        'printf "%s\\n" "$*" >>"$COLCON_LOG"\n'
        'printf "%s\\n" "$PWD" >>"$COLCON_CWD_LOG"\n'
        'if [[ " $* " == *" build "* ]]; then\n'
        '  arguments=("$@")\n'
        '  for ((index=0; index<${#arguments[@]}; index++)); do\n'
        '    if [[ "${arguments[$index]}" == "--install-base" ]]; then\n'
        '      install_base="${arguments[$((index + 1))]}"\n'
        '      mkdir -p "$install_base"\n'
        '      printf "# test setup\\n" >"$install_base/setup.bash"\n'
        '    fi\n'
        '  done\n'
        'fi\n',
        encoding="utf-8",
    )
    fake_colcon.chmod(0o755)
    fake_ros2 = fake_bin / "ros2"
    fake_ros2.write_text(
        "#!/usr/bin/env bash\n"
        'if [[ "$1" == "pkg" && "$2" == "prefix" ]]; then\n'
        '  printf "%s/%s\\n" "$FAKE_INSTALL_PREFIX" "$3"\n'
        'fi\n',
        encoding="utf-8",
    )
    fake_ros2.chmod(0o755)
    ros_setup = tmp_path / "ros_setup.bash"
    ros_setup.write_text(
        'if [ -n "$AMENT_TRACE_SETUP_FILES" ]; then :; fi\n'
        "export ROS_SETUP_SOURCED=1\n",
        encoding="utf-8",
    )
    source_root = tmp_path / "src"
    source_root.mkdir()
    stage = tmp_path / "stage"

    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["COLCON_LOG"] = str(colcon_log)
    colcon_cwd_log = tmp_path / "colcon-cwd.log"
    environment["COLCON_CWD_LOG"] = str(colcon_cwd_log)
    environment["ROS_SETUP"] = str(ros_setup)
    environment["ROS2_SOURCE_ROOT"] = str(source_root)
    environment["FAKE_INSTALL_PREFIX"] = str(stage / "install")
    outside_cwd = tmp_path / "outside"
    outside_cwd.mkdir()
    result = subprocess.run(
        ["bash", str(helper), "--test", "--stage", str(stage)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
        cwd=outside_cwd,
    )

    assert result.returncode == 0, result.stderr
    invocations = colcon_log.read_text(encoding="utf-8").splitlines()
    assert len(invocations) == 5
    assert " build " in f" {invocations[0]} "
    assert "--executor sequential" in invocations[0]
    assert "--packages-up-to uav_bringup" in invocations[0]
    assert "--symlink-install" not in invocations[0]
    assert "-DBUILD_TESTING=OFF" in invocations[0]
    assert " build " in f" {invocations[1]} "
    assert "--packages-select uav_perception uav_controller" in invocations[1]
    assert "-DBUILD_TESTING=ON" in invocations[1]
    assert " test " in f" {invocations[2]} "
    assert "--packages-select uav_perception uav_controller" in invocations[2]
    assert "px4_ros2_cpp" not in invocations[2]
    assert invocations[3].startswith("test-result ")
    assert invocations[3].endswith("/build/uav_perception --verbose")
    assert invocations[4].startswith("test-result ")
    assert invocations[4].endswith("/build/uav_controller --verbose")
    assert colcon_cwd_log.read_text(encoding="utf-8").splitlines() == [
        str(REPOSITORY_ROOT.resolve()),
        str(REPOSITORY_ROOT.resolve()),
        str(REPOSITORY_ROOT.resolve()),
        str(REPOSITORY_ROOT.resolve()),
        str(REPOSITORY_ROOT.resolve()),
    ]


def test_hardware_topic_check_is_read_only_and_verifies_both_directions(
    tmp_path: Path,
) -> None:
    helper = REPOSITORY_ROOT / "scripts" / "check_hardware_topics.sh"
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    ros_log = tmp_path / "ros.log"
    fake_ros2 = fake_bin / "ros2"
    fake_ros2.write_text(
        "#!/usr/bin/env bash\n"
        'printf "%s\\n" "$*" >>"$ROS_LOG"\n'
        'if [[ "$*" == "topic list" ]]; then\n'
        "  printf '%s\\n' "
        "'/fmu/out/vehicle_status_v1' "
        "'/fmu/out/vehicle_local_position_v1' "
        "'/fmu/out/vehicle_land_detected' "
        "'/fmu/in/offboard_control_mode' "
        "'/fmu/in/trajectory_setpoint' "
        "'/fmu/in/vehicle_command'\n"
        "fi\n",
        encoding="utf-8",
    )
    fake_ros2.chmod(0o755)

    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["ROS_LOG"] = str(ros_log)
    result = subprocess.run(
        ["bash", str(helper)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert ros_log.read_text(encoding="utf-8").splitlines() == [
        "topic list",
        "topic echo /fmu/out/vehicle_status_v1 --once",
        "topic echo /fmu/out/vehicle_local_position_v1 --once",
        "topic echo /fmu/out/vehicle_land_detected --once",
    ]
    assert "/fmu/in/vehicle_command" in result.stdout
