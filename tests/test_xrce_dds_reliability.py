from pathlib import Path
import os
import subprocess


REPOSITORY_ROOT = Path(".")


def test_firewall_installer_prints_a_narrow_self_multicast_rule() -> None:
    installer = REPOSITORY_ROOT / "scripts" / "install_xrce_dds_firewall.sh"
    environment = os.environ.copy()
    environment["DDS_INTERFACE"] = "enp86s0"
    environment["DDS_LOCAL_ADDRESS"] = "10.41.10.1"

    result = subprocess.run(
        ["bash", str(installer), "print"],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == (
        "ufw allow in on enp86s0 proto udp "
        "from 10.41.10.1 to 239.255.0.1 port 7400:7500 "
        "comment 'ROS 2 DDS self multicast'"
    )
    assert "from any" not in result.stdout


def test_firewall_installer_rejects_an_invalid_interface() -> None:
    installer = REPOSITORY_ROOT / "scripts" / "install_xrce_dds_firewall.sh"
    environment = os.environ.copy()
    environment["DDS_INTERFACE"] = "enp86s0;reboot"

    result = subprocess.run(
        ["bash", str(installer), "print"],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 2
    assert "DDS_INTERFACE" in result.stderr


def _write_health_fakes(tmp_path: Path, topics: str) -> tuple[Path, Path]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    command_log = tmp_path / "commands.log"

    for name, body in {
        "systemctl": "exit 0\n",
        "ping": "exit 0\n",
        "docker": (
            'printf "docker %s\\n" "$*" >>"$COMMAND_LOG"\n'
            'case "$*" in\n'
            '  "inspect -f {{.State.Running}} ros2_humble_main") '
            'printf "true\\n" ;;\n'
            '  "exec ros2_humble_main pgrep -x MicroXRCEAgent") '
            'printf "59\\n" ;;\n'
            "  *) printf '%s\\n' \"$FAKE_DDS_TOPICS\" ;;\n"
            "esac\n"
        ),
    }.items():
        executable = fake_bin / name
        executable.write_text(
            "#!/usr/bin/env bash\n" + body,
            encoding="utf-8",
        )
        executable.chmod(0o755)

    return fake_bin, command_log


def test_health_check_requires_a_real_px4_topic(tmp_path: Path) -> None:
    checker = REPOSITORY_ROOT / "scripts" / "check_xrce_agent_health.sh"
    fake_bin, command_log = _write_health_fakes(
        tmp_path,
        "/fmu/out/vehicle_status_v1\n/fmu/out/sensor_combined",
    )
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["COMMAND_LOG"] = str(command_log)
    environment["FAKE_DDS_TOPICS"] = (
        "/fmu/out/vehicle_status_v1\n/fmu/out/sensor_combined"
    )

    result = subprocess.run(
        ["bash", str(checker)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert "XRCE-DDS health check passed" in result.stdout
    commands = command_log.read_text(encoding="utf-8")
    assert "pgrep -x MicroXRCEAgent" in commands
    assert "ros2 topic list --no-daemon" in commands


def test_health_check_fails_when_px4_topics_are_absent(tmp_path: Path) -> None:
    checker = REPOSITORY_ROOT / "scripts" / "check_xrce_agent_health.sh"
    fake_bin, command_log = _write_health_fakes(tmp_path, "/rosout")
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["COMMAND_LOG"] = str(command_log)
    environment["FAKE_DDS_TOPICS"] = "/rosout"

    result = subprocess.run(
        ["bash", str(checker)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode != 0
    assert "/fmu/out/vehicle_status_v1" in result.stderr


def test_service_installer_persists_firewall_and_health_tools() -> None:
    installer = (
        REPOSITORY_ROOT / "scripts" / "install_xrce_agent_service.sh"
    ).read_text(encoding="utf-8")

    assert "racing-xrce-dds-firewall" in installer
    assert "racing-xrce-health" in installer
    assert "/etc/racing/racing-ros-environment.sh" in installer
    assert "/usr/local/sbin/racing-xrce-dds-firewall install" in installer


def test_container_shell_defaults_do_not_override_explicit_ros_settings() -> None:
    environment = (
        REPOSITORY_ROOT / "systemd" / "racing-ros-environment.sh"
    ).read_text(encoding="utf-8")

    assert '[ -z "${ROS_DOMAIN_ID:-}" ]' in environment
    assert "export ROS_DOMAIN_ID=0" in environment
    assert '[ -z "${RMW_IMPLEMENTATION:-}" ]' in environment
    assert "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" in environment
