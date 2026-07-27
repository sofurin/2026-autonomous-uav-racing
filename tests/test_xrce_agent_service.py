from pathlib import Path
import os
import subprocess


REPOSITORY_ROOT = Path(".")


def _write_fake_docker(tmp_path: Path) -> tuple[Path, Path]:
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
    return fake_bin, docker_log


def test_xrce_service_runner_prepares_one_legacy_container_owner(
    tmp_path: Path,
) -> None:
    runner = REPOSITORY_ROOT / "scripts" / "racing_xrce_agent_service.sh"
    fake_bin, docker_log = _write_fake_docker(tmp_path)
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["DOCKER_LOG"] = str(docker_log)
    ros_environment = tmp_path / "racing-ros-environment.sh"
    ros_environment.write_text("export ROS_DOMAIN_ID=0\n", encoding="utf-8")
    environment["XRCE_ROS_ENVIRONMENT_FILE"] = str(ros_environment)

    result = subprocess.run(
        ["bash", str(runner), "prepare"],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert docker_log.read_text(encoding="utf-8").splitlines() == [
        "inspect ros2_humble_main",
        "start ros2_humble_main",
        (
            f"cp {ros_environment} "
            "ros2_humble_main:/etc/profile.d/racing-ros-environment.sh"
        ),
        "exec ros2_humble_main sh -c pkill -x MicroXRCEAgent || true",
    ]


def test_xrce_service_runner_executes_udp_agent_in_foreground(
    tmp_path: Path,
) -> None:
    runner = REPOSITORY_ROOT / "scripts" / "racing_xrce_agent_service.sh"
    fake_bin, docker_log = _write_fake_docker(tmp_path)
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["DOCKER_LOG"] = str(docker_log)
    environment["PX4_XRCE_UDP_PORT"] = "9999"

    result = subprocess.run(
        ["bash", str(runner), "run"],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert docker_log.read_text(encoding="utf-8").splitlines() == [
        "exec ros2_humble_main MicroXRCEAgent udp4 -p 9999",
    ]


def test_xrce_service_runner_rejects_invalid_configuration() -> None:
    runner = REPOSITORY_ROOT / "scripts" / "racing_xrce_agent_service.sh"
    environment = os.environ.copy()
    environment["PX4_XRCE_UDP_PORT"] = "0"

    result = subprocess.run(
        ["bash", str(runner), "run"],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 2
    assert "PX4_XRCE_UDP_PORT" in result.stderr


def test_systemd_unit_restarts_agent_and_owns_container_lifecycle() -> None:
    unit = (
        REPOSITORY_ROOT / "systemd" / "racing-xrce-agent.service"
    ).read_text(encoding="utf-8")

    assert "After=docker.service network-online.target" in unit
    assert "Requires=docker.service" in unit
    assert "ExecStartPre=/usr/local/sbin/racing-xrce-agent prepare" in unit
    assert "ExecStart=/usr/local/sbin/racing-xrce-agent run" in unit
    assert "ExecStop=/usr/local/sbin/racing-xrce-agent stop" in unit
    assert "Restart=always" in unit
    assert "WantedBy=multi-user.target" in unit


def test_installer_enables_service_without_overwriting_local_settings() -> None:
    installer = (
        REPOSITORY_ROOT / "scripts" / "install_xrce_agent_service.sh"
    ).read_text(encoding="utf-8")

    assert "install -m 0755" in installer
    assert "install -m 0644" in installer
    assert "if [[ ! -e /etc/default/racing-xrce-agent ]]" in installer
    assert "systemctl daemon-reload" in installer
    assert "systemctl enable --now racing-xrce-agent.service" in installer
