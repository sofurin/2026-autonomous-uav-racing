#!/usr/bin/env python3
"""Bounded, single-process UDP relay between one GCS peer and PX4.

The previous forking socat service created a long-lived child for every
MAVLink datagram.  This relay keeps exactly two sockets in one
process: one listener for the ground station and one connected socket for PX4.
"""

from __future__ import annotations

from dataclasses import dataclass
import ipaddress
import math
import os
import selectors
import signal
import socket
import sys
import time


MAX_DATAGRAM_SIZE = 65_535


class ConfigurationError(ValueError):
    """Raised when an environment value cannot describe a safe proxy."""


def _parse_port(name: str, default: int) -> int:
    raw_value = os.environ.get(name, str(default))
    try:
        value = int(raw_value, 10)
    except ValueError as error:
        raise ConfigurationError(
            f"{name} must be an integer between 1 and 65535: {raw_value}"
        ) from error
    if not 1 <= value <= 65_535:
        raise ConfigurationError(
            f"{name} must be between 1 and 65535: {raw_value}"
        )
    return value


def _parse_positive_float(name: str, default: float) -> float:
    raw_value = os.environ.get(name, str(default))
    try:
        value = float(raw_value)
    except ValueError as error:
        raise ConfigurationError(f"{name} must be a positive number: {raw_value}") from error
    if not math.isfinite(value) or value <= 0:
        raise ConfigurationError(f"{name} must be a positive number: {raw_value}")
    return value


def _resolve_ipv4(name: str, value: str) -> str:
    try:
        addresses = socket.getaddrinfo(
            value,
            None,
            family=socket.AF_INET,
            type=socket.SOCK_DGRAM,
        )
    except socket.gaierror as error:
        raise ConfigurationError(f"{name} cannot be resolved: {value}") from error
    if not addresses:
        raise ConfigurationError(f"{name} cannot be resolved: {value}")
    return str(addresses[0][4][0])


@dataclass(frozen=True)
class ProxyConfiguration:
    gcs_bind_address: str
    gcs_port: int
    gcs_allowed_network: ipaddress.IPv4Network
    gcs_peer_timeout: float
    px4_address: str
    px4_port: int

    @classmethod
    def from_environment(cls) -> "ProxyConfiguration":
        gcs_bind_raw = os.environ.get("MAVLINK_GCS_BIND_ADDRESS", "0.0.0.0")
        px4_address_raw = os.environ.get("PX4_MAVLINK_ADDRESS", "10.41.10.2")
        allowed_cidr_raw = os.environ.get("MAVLINK_GCS_ALLOWED_CIDR", "").strip()
        if not allowed_cidr_raw:
            raise ConfigurationError(
                "MAVLINK_GCS_ALLOWED_CIDR must be set to the GCS IPv4 network"
            )
        try:
            allowed_network = ipaddress.ip_network(allowed_cidr_raw, strict=False)
        except ValueError as error:
            raise ConfigurationError(
                f"MAVLINK_GCS_ALLOWED_CIDR is invalid: {allowed_cidr_raw}"
            ) from error
        if not isinstance(allowed_network, ipaddress.IPv4Network):
            raise ConfigurationError("MAVLINK_GCS_ALLOWED_CIDR must be an IPv4 network")

        return cls(
            gcs_bind_address=_resolve_ipv4(
                "MAVLINK_GCS_BIND_ADDRESS", gcs_bind_raw
            ),
            gcs_port=_parse_port("MAVLINK_GCS_PORT", 14_550),
            gcs_allowed_network=allowed_network,
            gcs_peer_timeout=_parse_positive_float(
                "MAVLINK_GCS_PEER_TIMEOUT", 30.0
            ),
            px4_address=_resolve_ipv4("PX4_MAVLINK_ADDRESS", px4_address_raw),
            px4_port=_parse_port("PX4_MAVLINK_PORT", 14_550),
        )


class MavlinkUdpProxy:
    """Relay datagrams without subprocesses or per-datagram socket creation."""

    def __init__(self, configuration: ProxyConfiguration) -> None:
        self._configuration = configuration
        self._stopping = False
        self._gcs_peer: tuple[str, int] | None = None
        self._gcs_peer_last_seen = 0.0

    def stop(self, _signum: int | None = None, _frame: object | None = None) -> None:
        self._stopping = True

    def run(self) -> None:
        configuration = self._configuration
        px4_endpoint = (configuration.px4_address, configuration.px4_port)

        with (
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as gcs_socket,
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as px4_socket,
            selectors.DefaultSelector() as selector,
        ):
            # Deliberately do not set SO_REUSEADDR: a second service instance
            # must fail to bind instead of sharing flight-control datagrams.
            gcs_socket.bind(
                (configuration.gcs_bind_address, configuration.gcs_port)
            )
            px4_socket.connect(px4_endpoint)
            gcs_socket.setblocking(False)
            px4_socket.setblocking(False)
            selector.register(gcs_socket, selectors.EVENT_READ, "gcs")
            selector.register(px4_socket, selectors.EVENT_READ, "px4")

            print(
                "MAVLink proxy ready: "
                f"{configuration.gcs_bind_address}:{configuration.gcs_port} -> "
                f"{configuration.px4_address}:{configuration.px4_port}",
                file=sys.stderr,
                flush=True,
            )

            while not self._stopping:
                for key, _mask in selector.select(timeout=0.25):
                    if key.data == "gcs":
                        self._handle_gcs_datagram(gcs_socket, px4_socket)
                    else:
                        self._handle_px4_datagram(gcs_socket, px4_socket)

    def _handle_gcs_datagram(
        self,
        gcs_socket: socket.socket,
        px4_socket: socket.socket,
    ) -> None:
        packet, sender = gcs_socket.recvfrom(MAX_DATAGRAM_SIZE)
        sender_endpoint = (str(sender[0]), int(sender[1]))
        px4_endpoint = (
            self._configuration.px4_address,
            self._configuration.px4_port,
        )

        # Some PX4 configurations send unsolicited telemetry to the listener
        # port.  Never reflect it back to PX4; forward it only to an established
        # GCS peer.
        if sender_endpoint == px4_endpoint:
            if self._gcs_peer is not None:
                gcs_socket.sendto(packet, self._gcs_peer)
            return

        sender_address = ipaddress.ip_address(sender_endpoint[0])
        if sender_address not in self._configuration.gcs_allowed_network:
            return

        now = time.monotonic()
        if (
            self._gcs_peer is None
            or now - self._gcs_peer_last_seen
            > self._configuration.gcs_peer_timeout
        ):
            self._gcs_peer = sender_endpoint
        if sender_endpoint != self._gcs_peer:
            return

        self._gcs_peer_last_seen = now
        px4_socket.send(packet)

    def _handle_px4_datagram(
        self,
        gcs_socket: socket.socket,
        px4_socket: socket.socket,
    ) -> None:
        packet = px4_socket.recv(MAX_DATAGRAM_SIZE)
        if self._gcs_peer is not None:
            gcs_socket.sendto(packet, self._gcs_peer)


def main(arguments: list[str] | None = None) -> int:
    arguments = sys.argv[1:] if arguments is None else arguments
    if arguments not in ([], ["--check-config"]):
        print("Usage: mavlink_udp_proxy.py [--check-config]", file=sys.stderr)
        return 2
    try:
        configuration = ProxyConfiguration.from_environment()
    except ConfigurationError as error:
        print(error, file=sys.stderr)
        return 2

    if arguments == ["--check-config"]:
        print(
            "MAVLink proxy configuration valid: "
            f"{configuration.gcs_bind_address}:{configuration.gcs_port} -> "
            f"{configuration.px4_address}:{configuration.px4_port}"
        )
        return 0

    proxy = MavlinkUdpProxy(configuration)
    signal.signal(signal.SIGTERM, proxy.stop)
    signal.signal(signal.SIGINT, proxy.stop)
    try:
        proxy.run()
    except OSError as error:
        print(f"MAVLink proxy socket failure: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
