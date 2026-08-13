from pathlib import Path
import os
import subprocess


SCRIPT = Path("scripts/capture_runtime_dependencies.sh")


def _fake_tools(tmp_path: Path) -> tuple[Path, Path]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    command_log = tmp_path / "commands.log"

    fake_ros2 = fake_bin / "ros2"
    fake_ros2.write_text(
        "#!/usr/bin/env bash\n"
        'printf "ros2 %s\\n" "$*" >>"$COMMAND_LOG"\n'
        '[[ "$1 $2" == "pkg prefix" ]] || exit 2\n'
        'printf "/opt/ros-packages/%s\\n" "$3"\n',
        encoding="utf-8",
    )
    fake_ros2.chmod(0o755)

    fake_git = fake_bin / "git"
    fake_git.write_text(
        "#!/usr/bin/env bash\n"
        'printf "git %s\\n" "$*" >>"$COMMAND_LOG"\n'
        'source_dir="$2"\n'
        'operation="$3 $4 $5"\n'
        'case "$operation" in\n'
        '  "remote get-url origin") printf "https://example.test/%s.git\\n" '
        '"$(basename "$source_dir")" ;;\n'
        '  "rev-parse HEAD ") printf "%040d\\n" 1 ;;\n'
        '  "status --porcelain ") ;;\n'
        '  *) exit 2 ;;\n'
        "esac\n",
        encoding="utf-8",
    )
    fake_git.chmod(0o755)
    return fake_bin, command_log


def test_capture_requires_explicit_source_directories(tmp_path: Path) -> None:
    fake_bin, command_log = _fake_tools(tmp_path)
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["COMMAND_LOG"] = str(command_log)
    environment.pop("OPENVINS_SOURCE_DIR", None)
    environment.pop("UAV_CONTROLLER_SOURCE_DIR", None)

    result = subprocess.run(
        ["bash", str(SCRIPT)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 2
    assert "OPENVINS_SOURCE_DIR" in result.stderr


def test_capture_reports_ros_prefix_repository_commit_and_clean_state(
    tmp_path: Path,
) -> None:
    fake_bin, command_log = _fake_tools(tmp_path)
    openvins = tmp_path / "open_vins"
    controller = tmp_path / "uav_controller"
    openvins.mkdir()
    controller.mkdir()
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["COMMAND_LOG"] = str(command_log)
    environment["OPENVINS_SOURCE_DIR"] = str(openvins)
    environment["UAV_CONTROLLER_SOURCE_DIR"] = str(controller)

    result = subprocess.run(
        ["bash", str(SCRIPT)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert "component: OpenVINS" in result.stdout
    assert "ros_package: ov_msckf" in result.stdout
    assert "component: uav_controller" in result.stdout
    assert "ros_package: uav_controller" in result.stdout
    assert "commit: 0000000000000000000000000000000000000001" in result.stdout
    assert "clean: true" in result.stdout
    assert "ros_prefix: /opt/ros-packages/ov_msckf" in result.stdout
    assert "ros_prefix: /opt/ros-packages/uav_controller" in result.stdout


def test_capture_rejects_a_dirty_runtime_dependency(tmp_path: Path) -> None:
    fake_bin, command_log = _fake_tools(tmp_path)
    openvins = tmp_path / "open_vins"
    controller = tmp_path / "uav_controller"
    openvins.mkdir()
    controller.mkdir()
    fake_git = fake_bin / "git"
    fake_git.write_text(
        fake_git.read_text(encoding="utf-8").replace(
            '"status --porcelain ") ;;',
            '"status --porcelain ") '
            '[[ "$source_dir" == *uav_controller ]] && printf " M local.cpp\\n" ;;',
        ),
        encoding="utf-8",
    )
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["COMMAND_LOG"] = str(command_log)
    environment["OPENVINS_SOURCE_DIR"] = str(openvins)
    environment["UAV_CONTROLLER_SOURCE_DIR"] = str(controller)

    result = subprocess.run(
        ["bash", str(SCRIPT)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 4
    assert "clean: false" in result.stdout
    assert "uav_controller source checkout is dirty" in result.stderr


def test_capture_redacts_credentials_embedded_in_remote_url(
    tmp_path: Path,
) -> None:
    fake_bin, command_log = _fake_tools(tmp_path)
    openvins = tmp_path / "open_vins"
    controller = tmp_path / "uav_controller"
    openvins.mkdir()
    controller.mkdir()
    fake_git = fake_bin / "git"
    fake_git.write_text(
        fake_git.read_text(encoding="utf-8").replace(
            'printf "https://example.test/%s.git\\n" '
            '"$(basename "$source_dir")"',
            'printf "https://secret-token@example.test/%s.git\\n" '
            '"$(basename "$source_dir")"',
        ),
        encoding="utf-8",
    )
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["COMMAND_LOG"] = str(command_log)
    environment["OPENVINS_SOURCE_DIR"] = str(openvins)
    environment["UAV_CONTROLLER_SOURCE_DIR"] = str(controller)

    result = subprocess.run(
        ["bash", str(SCRIPT)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert "secret-token" not in result.stdout
    assert "https://<redacted>@example.test/open_vins.git" in result.stdout
