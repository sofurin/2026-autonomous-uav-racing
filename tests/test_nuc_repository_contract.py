from pathlib import Path

import yaml


REPOSITORY_ROOT = Path(".")
PX4_FIRMWARE_COMMIT = "d6f12ad1c4f70ad3230afd7d86e971421e02fef4"
PX4_MSGS_COMMIT = "86d8239e962f6939e05c3737784f60c02fa884db"
PX4_INTERFACE_COMMIT = "4a3370f084ac6f1ef001a4afa2b007845ffd0837"


def test_dependency_lock_uses_the_nuc_deployed_versions() -> None:
    import_manifest = yaml.safe_load(
        (REPOSITORY_ROOT / "dependencies.repos").read_text(encoding="utf-8")
    )["repositories"]
    lock = yaml.safe_load(
        (REPOSITORY_ROOT / "dependencies.lock.yaml").read_text(encoding="utf-8")
    )

    assert set(import_manifest) == {"Micro-XRCE-DDS-Agent"}
    assert lock["flight_controller"]["commit"] == PX4_FIRMWARE_COMMIT
    assert lock["flight_controller"]["version"] == "v1.17.0"
    assert lock["vendored"]["px4_msgs"]["commit"] == PX4_MSGS_COMMIT
    assert lock["vendored"]["px4_msgs"]["path"] == "src/px4_msgs"
    assert (
        lock["vendored"]["px4_ros2_cpp"]["commit"]
        == PX4_INTERFACE_COMMIT
    )
    assert (
        lock["vendored"]["px4_ros2_cpp"]["path"]
        == "src/px4-ros2-interface-lib/px4_ros2_cpp"
    )
    assert lock["vendored"]["open_vins"]["path"] == "src/open_vins"


def test_vendored_px4_packages_are_the_only_message_source() -> None:
    assert (REPOSITORY_ROOT / "src/px4_msgs/package.xml").is_file()
    assert (
        REPOSITORY_ROOT
        / "src/px4-ros2-interface-lib/px4_ros2_cpp/package.xml"
    ).is_file()

    dockerfile = (REPOSITORY_ROOT / "docker/Dockerfile").read_text(
        encoding="utf-8"
    )
    entrypoint = (REPOSITORY_ROOT / "docker/entrypoint.sh").read_text(
        encoding="utf-8"
    )
    build_script = (REPOSITORY_ROOT / "scripts/build_workspace.sh").read_text(
        encoding="utf-8"
    )
    combined = "\n".join((dockerfile, entrypoint, build_script))

    assert "/opt/px4_msgs" not in combined
    assert "/workspace/project/install/setup.bash" not in entrypoint
    assert "source /opt/ros/humble/setup.bash" in entrypoint
    assert "aed8488dcf71184231a7b3019a179268696b7ea1" not in combined
    assert "libceres-dev" in dockerfile
    assert "libopencv-contrib-dev" in dockerfile
    assert "python3-rosdep" in dockerfile
    assert "ARG BUILD_JOBS=1" in dockerfile
    assert '--parallel "$BUILD_JOBS"' in dockerfile
    assert 'parallel "$(nproc)"' not in dockerfile


def test_default_build_profile_is_isolated_and_nuc_authoritative() -> None:
    build_script = (REPOSITORY_ROOT / "scripts/build_workspace.sh").read_text(
        encoding="utf-8"
    )

    assert "--packages-up-to" in build_script
    assert "uav_bringup" in build_script
    assert "--executor" in build_script
    assert "sequential" in build_script
    assert 'CMAKE_BUILD_PARALLEL_LEVEL="${UAV_BUILD_JOBS:-1}"' in build_script
    assert 'MAKEFLAGS="-j${UAV_BUILD_JOBS:-1} -l${UAV_BUILD_JOBS:-1}"' in build_script
    assert 'CTEST_PARALLEL_LEVEL="${UAV_BUILD_JOBS:-1}"' in build_script
    assert "verify_nuc_baseline.py" in build_script
    assert "PX4_MSGS_SETUP" not in build_script
    assert "/home/zjutdeus/docker_ws/uav/install" not in build_script
    assert '--base-paths "$source_root"' in build_script
    assert "--symlink-install" not in build_script
    assert "donor" not in build_script


def test_nuc_authoritative_decision_supersedes_the_old_racing_first_adr() -> None:
    old_adr = (
        REPOSITORY_ROOT
        / "docs/decisions/ADR-003-canonical-source-and-legacy-runtime.md"
    ).read_text(encoding="utf-8")
    new_adr = (
        REPOSITORY_ROOT
        / "docs/decisions/ADR-004-nuc-authoritative-single-repository.md"
    ).read_text(encoding="utf-8")

    assert "Superseded by ADR-004" in old_adr
    assert "## Status\n\nAccepted" in new_adr
    assert "src/uav_bringup/launch/hardware.launch.py" in new_adr
    assert "archive/racing-donor-20260814" in new_adr
