from __future__ import annotations

from pathlib import Path
import os
import socket
import subprocess
import sys
import time


REPOSITORY_ROOT = Path(".")
RUNNER = REPOSITORY_ROOT / "scripts" / "mavlink_udp_proxy.py"


def _unused_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


def _proxy_environment(proxy_port: int, px4_port: int) -> dict[str, str]:
    environment = os.environ.copy()
    environment.update(
        {
            "MAVLINK_GCS_BIND_ADDRESS": "127.0.0.1",
            "MAVLINK_GCS_PORT": str(proxy_port),
            "MAVLINK_GCS_ALLOWED_CIDR": "127.0.0.1/32",
            "MAVLINK_GCS_PEER_TIMEOUT": "1",
            "PX4_MAVLINK_ADDRESS": "127.0.0.1",
            "PX4_MAVLINK_PORT": str(px4_port),
        }
    )
    return environment


def _start_proxy(proxy_port: int, px4_port: int) -> subprocess.Popen[str]:
    process = subprocess.Popen(
        [sys.executable, str(RUNNER)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=_proxy_environment(proxy_port, px4_port),
    )
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if process.poll() is not None:
            _, stderr = process.communicate()
            raise AssertionError(f"proxy exited before becoming ready: {stderr}")
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.bind(("127.0.0.1", proxy_port))
        except OSError:
            return process
        time.sleep(0.01)
    process.terminate()
    process.wait(timeout=2)
    raise AssertionError("proxy did not bind its listener")


def _stop_proxy(process: subprocess.Popen[str]) -> None:
    process.terminate()
    try:
        process.wait(timeout=2)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=2)


def test_mavlink_proxy_is_single_process_and_bidirectional() -> None:
    proxy_port = _unused_udp_port()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as px4_socket:
        px4_socket.bind(("127.0.0.1", 0))
        px4_port = int(px4_socket.getsockname()[1])
        px4_socket.settimeout(2)
        process = _start_proxy(proxy_port, px4_port)

        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as gcs_socket:
                gcs_socket.bind(("127.0.0.1", 0))
                gcs_socket.settimeout(2)
                proxy_address = ("127.0.0.1", proxy_port)

                upstream_sources: set[tuple[str, int]] = set()
                for sequence in range(32):
                    packet = f"gcs-{sequence}".encode()
                    gcs_socket.sendto(packet, proxy_address)
                    received, source = px4_socket.recvfrom(256)
                    assert received == packet
                    upstream_sources.add(source)

                assert len(upstream_sources) == 1
                px4_socket.sendto(b"px4-reply", next(iter(upstream_sources)))
                assert gcs_socket.recvfrom(256)[0] == b"px4-reply"

                children_path = Path(
                    f"/proc/{process.pid}/task/{process.pid}/children"
                )
                if children_path.exists():
                    assert children_path.read_text(encoding="utf-8").strip() == ""
        finally:
            _stop_proxy(process)

        assert process.returncode == 0


def test_px4_telemetry_on_listener_is_not_reflected_back_to_px4() -> None:
    proxy_port = _unused_udp_port()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as px4_socket:
        px4_socket.bind(("127.0.0.1", 0))
        px4_port = int(px4_socket.getsockname()[1])
        px4_socket.settimeout(0.2)
        process = _start_proxy(proxy_port, px4_port)

        try:
            px4_socket.sendto(b"unsolicited-telemetry", ("127.0.0.1", proxy_port))
            try:
                reflected, _ = px4_socket.recvfrom(256)
            except TimeoutError:
                reflected = None
            assert reflected is None
        finally:
            _stop_proxy(process)


def test_first_gcs_peer_keeps_control_until_timeout() -> None:
    proxy_port = _unused_udp_port()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as px4_socket:
        px4_socket.bind(("127.0.0.1", 0))
        px4_port = int(px4_socket.getsockname()[1])
        px4_socket.settimeout(1)
        process = _start_proxy(proxy_port, px4_port)

        try:
            with (
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as first_gcs,
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as second_gcs,
            ):
                first_gcs.bind(("127.0.0.1", 0))
                second_gcs.bind(("127.0.0.1", 0))
                proxy_address = ("127.0.0.1", proxy_port)

                first_gcs.sendto(b"first-authority", proxy_address)
                assert px4_socket.recvfrom(256)[0] == b"first-authority"

                px4_socket.settimeout(0.2)
                second_gcs.sendto(b"blocked-takeover", proxy_address)
                try:
                    received, _ = px4_socket.recvfrom(256)
                except TimeoutError:
                    received = None
                assert received is None
        finally:
            _stop_proxy(process)


def test_second_proxy_instance_cannot_share_the_listener() -> None:
    proxy_port = _unused_udp_port()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as px4_socket:
        px4_socket.bind(("127.0.0.1", 0))
        px4_port = int(px4_socket.getsockname()[1])
        process = _start_proxy(proxy_port, px4_port)

        try:
            duplicate = subprocess.run(
                [sys.executable, str(RUNNER)],
                check=False,
                capture_output=True,
                text=True,
                env=_proxy_environment(proxy_port, px4_port),
                timeout=2,
            )
            assert duplicate.returncode == 1
            assert "Address already in use" in duplicate.stderr
        finally:
            _stop_proxy(process)


def test_mavlink_proxy_rejects_invalid_configuration() -> None:
    environment = os.environ.copy()
    environment["MAVLINK_GCS_PORT"] = "0"
    environment["MAVLINK_GCS_ALLOWED_CIDR"] = "127.0.0.1/32"

    result = subprocess.run(
        [sys.executable, str(RUNNER)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 2
    assert "MAVLINK_GCS_PORT" in result.stderr


def test_mavlink_proxy_requires_an_explicit_gcs_allowlist() -> None:
    environment = os.environ.copy()
    environment.pop("MAVLINK_GCS_ALLOWED_CIDR", None)

    result = subprocess.run(
        [sys.executable, str(RUNNER)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 2
    assert "MAVLINK_GCS_ALLOWED_CIDR must be set" in result.stderr


def test_check_config_validates_without_binding_the_listener() -> None:
    proxy_port = _unused_udp_port()
    px4_port = _unused_udp_port()
    result = subprocess.run(
        [sys.executable, str(RUNNER), "--check-config"],
        check=False,
        capture_output=True,
        text=True,
        env=_proxy_environment(proxy_port, px4_port),
    )

    assert result.returncode == 0, result.stderr
    assert "configuration valid" in result.stdout
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", proxy_port))


def test_mavlink_proxy_systemd_unit_is_bounded_and_opt_in() -> None:
    unit = (
        REPOSITORY_ROOT / "systemd" / "racing-mavlink-proxy.service"
    ).read_text(encoding="utf-8")
    installer = (
        REPOSITORY_ROOT / "scripts" / "install_mavlink_proxy_service.sh"
    ).read_text(encoding="utf-8")

    assert "ExecStart=/usr/local/sbin/racing-mavlink-proxy" in unit
    assert "Restart=on-failure" in unit
    assert "StartLimitIntervalSec=60" in unit
    assert "StartLimitBurst=5" in unit
    assert "TasksMax=" in unit
    assert "DynamicUser=yes" in unit
    assert "Restart=always" not in unit
    assert "enable --now" in installer
    assert "--enable-now" in installer
    assert "--check-config" in installer


def test_socat_fork_proxy_is_not_part_of_the_runtime() -> None:
    assert RUNNER.is_file()
    service_files = [
        RUNNER,
        REPOSITORY_ROOT / "systemd" / "racing-mavlink-proxy.service",
        REPOSITORY_ROOT / "scripts" / "install_mavlink_proxy_service.sh",
    ]
    combined = "\n".join(path.read_text(encoding="utf-8") for path in service_files)
    assert "UDP4-LISTEN" not in combined
    assert "reuseaddr,fork" not in combined
