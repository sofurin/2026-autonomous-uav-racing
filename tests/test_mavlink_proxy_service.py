from pathlib import Path
import importlib.util
import socket

import pytest


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
PROXY_PATH = REPOSITORY_ROOT / "scripts" / "racing_mavlink_proxy.py"


def _load_proxy_module():
    spec = importlib.util.spec_from_file_location("racing_mavlink_proxy", PROXY_PATH)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _free_udp_port() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    return port


def test_mavlink_proxy_relays_both_directions_and_tracks_latest_gcs() -> None:
    proxy_module = _load_proxy_module()
    gcs_port = _free_udp_port()
    px4_local_port = _free_udp_port()
    px4_port = _free_udp_port()
    config = proxy_module.ProxyConfig(
        gcs_bind_address="127.0.0.1",
        gcs_port=gcs_port,
        px4_bind_address="127.0.0.1",
        px4_local_port=px4_local_port,
        px4_address="127.0.0.1",
        px4_port=px4_port,
    )
    relay = proxy_module.MavlinkUdpRelay(config)
    px4 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    px4.bind(("127.0.0.1", px4_port))
    px4.settimeout(1)
    first_gcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    first_gcs.bind(("127.0.0.1", 0))
    first_gcs.settimeout(0.1)
    latest_gcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    latest_gcs.bind(("127.0.0.1", 0))
    latest_gcs.settimeout(1)

    try:
        first_gcs.sendto(b"first-heartbeat", ("127.0.0.1", gcs_port))
        relay.relay_once(timeout=1)
        assert px4.recvfrom(1024)[0] == b"first-heartbeat"

        latest_gcs.sendto(b"latest-heartbeat", ("127.0.0.1", gcs_port))
        relay.relay_once(timeout=1)
        assert px4.recvfrom(1024)[0] == b"latest-heartbeat"

        px4.sendto(b"px4-telemetry", ("127.0.0.1", px4_local_port))
        relay.relay_once(timeout=1)
        assert latest_gcs.recvfrom(1024)[0] == b"px4-telemetry"
        with pytest.raises(TimeoutError):
            first_gcs.recvfrom(1024)
    finally:
        relay.close()
        px4.close()
        first_gcs.close()
        latest_gcs.close()


def test_mavlink_proxy_resolves_wifi_interface_without_hardcoded_ip() -> None:
    proxy_module = _load_proxy_module()
    environment = {
        "MAVLINK_GCS_INTERFACE": "wlo1",
        "MAVLINK_GCS_PORT": "14600",
        "PX4_MAVLINK_BIND_ADDRESS": "10.41.10.1",
        "PX4_MAVLINK_LOCAL_PORT": "40560",
        "PX4_MAVLINK_ADDRESS": "10.41.10.2",
        "PX4_MAVLINK_PORT": "14601",
    }

    config = proxy_module.ProxyConfig.from_environment(
        environment,
        interface_address_resolver=lambda interface: (
            "10.184.1.126" if interface == "wlo1" else ""
        ),
    )

    assert config.gcs_bind_address == "10.184.1.126"
    assert config.gcs_port == 14600
    assert config.px4_bind_address == "10.41.10.1"
    assert config.px4_local_port == 40560
    assert config.px4_address == "10.41.10.2"
    assert config.px4_port == 14601


def test_mavlink_proxy_rejects_invalid_configuration() -> None:
    proxy_module = _load_proxy_module()

    with pytest.raises(ValueError, match="MAVLINK_GCS_PORT"):
        proxy_module.ProxyConfig.from_environment(
            {
                "MAVLINK_GCS_BIND_ADDRESS": "127.0.0.1",
                "MAVLINK_GCS_PORT": "0",
            }
        )


def test_mavlink_proxy_installer_and_systemd_contract() -> None:
    installer = (
        REPOSITORY_ROOT / "scripts" / "install_mavlink_proxy_service.sh"
    ).read_text(encoding="utf-8")
    unit = (
        REPOSITORY_ROOT / "systemd" / "racing-mavlink-proxy.service"
    ).read_text(encoding="utf-8")
    defaults = (
        REPOSITORY_ROOT / "systemd" / "racing-mavlink-proxy.default"
    ).read_text(encoding="utf-8")

    assert "racing_mavlink_proxy.py" in installer
    assert "After=network-online.target" in unit
    assert "ExecStart=/usr/local/sbin/racing-mavlink-proxy" in unit
    assert "Restart=always" in unit
    assert "WantedBy=multi-user.target" in unit
    assert "MAVLINK_GCS_INTERFACE=wlo1" in defaults
    assert "PX4_MAVLINK_BIND_ADDRESS=10.41.10.1" in defaults
    assert "PX4_MAVLINK_LOCAL_PORT=40560" in defaults
