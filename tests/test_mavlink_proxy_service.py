from pathlib import Path
import os
import subprocess


REPOSITORY_ROOT = Path(".")


def _write_fake_socat(tmp_path: Path) -> tuple[Path, Path]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    socat_log = tmp_path / "socat.log"
    fake_socat = fake_bin / "socat"
    fake_socat.write_text(
        "#!/usr/bin/env bash\n"
        'printf "%s\\n" "$*" >>"$SOCAT_LOG"\n',
        encoding="utf-8",
    )
    fake_socat.chmod(0o755)
    return fake_bin, socat_log


def test_mavlink_proxy_runs_bidirectional_udp_bridge(tmp_path: Path) -> None:
    runner = REPOSITORY_ROOT / "scripts" / "racing_mavlink_proxy_service.sh"
    fake_bin, socat_log = _write_fake_socat(tmp_path)
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["SOCAT_LOG"] = str(socat_log)

    result = subprocess.run(
        ["bash", str(runner)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert socat_log.read_text(encoding="utf-8").splitlines() == [
        "-d -d UDP4-LISTEN:14550,reuseaddr,fork "
        "UDP4:10.41.10.2:14550"
    ]


def test_mavlink_proxy_accepts_site_specific_ports(tmp_path: Path) -> None:
    runner = REPOSITORY_ROOT / "scripts" / "racing_mavlink_proxy_service.sh"
    fake_bin, socat_log = _write_fake_socat(tmp_path)
    environment = os.environ.copy()
    environment["PATH"] = f"{fake_bin}:{environment['PATH']}"
    environment["SOCAT_LOG"] = str(socat_log)
    environment["MAVLINK_GCS_PORT"] = "14600"
    environment["PX4_MAVLINK_ADDRESS"] = "10.0.0.2"
    environment["PX4_MAVLINK_PORT"] = "14601"

    result = subprocess.run(
        ["bash", str(runner)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    assert socat_log.read_text(encoding="utf-8").splitlines() == [
        "-d -d UDP4-LISTEN:14600,reuseaddr,fork UDP4:10.0.0.2:14601"
    ]


def test_mavlink_proxy_rejects_invalid_configuration() -> None:
    runner = REPOSITORY_ROOT / "scripts" / "racing_mavlink_proxy_service.sh"
    environment = os.environ.copy()
    environment["MAVLINK_GCS_PORT"] = "0"

    result = subprocess.run(
        ["bash", str(runner)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 2
    assert "MAVLINK_GCS_PORT" in result.stderr


def test_mavlink_proxy_systemd_unit_is_restartable_and_opt_in() -> None:
    unit = (
        REPOSITORY_ROOT / "systemd" / "racing-mavlink-proxy.service"
    ).read_text(encoding="utf-8")

    assert "After=network-online.target" in unit
    assert "ExecStart=/usr/local/sbin/racing-mavlink-proxy" in unit
    assert "Restart=always" in unit
    assert "WantedBy=multi-user.target" in unit
