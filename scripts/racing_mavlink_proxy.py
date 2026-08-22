#!/usr/bin/env python3
"""Stateful UDP relay between QGroundControl and PX4."""

from collections.abc import Callable, Mapping
import fcntl
import ipaddress
import os
import select
import socket
import struct
import sys


SIOCGIFADDR = 0x8915
MAX_DATAGRAM_SIZE = 65535


def interface_ipv4_address(interface: str) -> str:
    if not interface or len(interface.encode("utf-8")) > 15:
        raise ValueError(f"MAVLINK_GCS_INTERFACE is invalid: {interface}")
    request = struct.pack("256s", interface.encode("utf-8"))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        response = fcntl.ioctl(probe.fileno(), SIOCGIFADDR, request)
    return socket.inet_ntoa(response[20:24])


def _port(environment: Mapping[str, str], name: str, default: int) -> int:
    raw_value = environment.get(name, str(default))
    try:
        value = int(raw_value)
    except ValueError as error:
        raise ValueError(f"{name} must be between 1 and 65535: {raw_value}") from error
    if not 1 <= value <= 65535:
        raise ValueError(f"{name} must be between 1 and 65535: {raw_value}")
    return value


def _ipv4(environment: Mapping[str, str], name: str, default: str) -> str:
    value = environment.get(name, default)
    try:
        return str(ipaddress.IPv4Address(value))
    except ipaddress.AddressValueError as error:
        raise ValueError(f"{name} is not a valid IPv4 address: {value}") from error


class ProxyConfig:
    def __init__(
        self,
        *,
        gcs_bind_address: str,
        gcs_port: int,
        px4_bind_address: str,
        px4_local_port: int,
        px4_address: str,
        px4_port: int,
    ) -> None:
        self.gcs_bind_address = gcs_bind_address
        self.gcs_port = gcs_port
        self.px4_bind_address = px4_bind_address
        self.px4_local_port = px4_local_port
        self.px4_address = px4_address
        self.px4_port = px4_port

    @classmethod
    def from_environment(
        cls,
        environment: Mapping[str, str],
        interface_address_resolver: Callable[[str], str] = interface_ipv4_address,
    ) -> "ProxyConfig":
        gcs_bind_address = environment.get("MAVLINK_GCS_BIND_ADDRESS", "")
        if gcs_bind_address:
            try:
                gcs_bind_address = str(ipaddress.IPv4Address(gcs_bind_address))
            except ipaddress.AddressValueError as error:
                raise ValueError(
                    "MAVLINK_GCS_BIND_ADDRESS is not a valid IPv4 address: "
                    f"{gcs_bind_address}"
                ) from error
        else:
            interface = environment.get("MAVLINK_GCS_INTERFACE", "wlo1")
            gcs_bind_address = interface_address_resolver(interface)

        return cls(
            gcs_bind_address=gcs_bind_address,
            gcs_port=_port(environment, "MAVLINK_GCS_PORT", 14550),
            px4_bind_address=_ipv4(
                environment, "PX4_MAVLINK_BIND_ADDRESS", "10.41.10.1"
            ),
            px4_local_port=_port(environment, "PX4_MAVLINK_LOCAL_PORT", 40560),
            px4_address=_ipv4(
                environment, "PX4_MAVLINK_ADDRESS", "10.41.10.2"
            ),
            px4_port=_port(environment, "PX4_MAVLINK_PORT", 14550),
        )


class MavlinkUdpRelay:
    def __init__(self, config: ProxyConfig) -> None:
        self._gcs_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._px4_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._latest_gcs: tuple[str, int] | None = None
        try:
            self._gcs_socket.bind((config.gcs_bind_address, config.gcs_port))
            self._px4_socket.bind(
                (config.px4_bind_address, config.px4_local_port)
            )
            self._px4_socket.connect((config.px4_address, config.px4_port))
        except BaseException:
            self.close()
            raise

    def relay_once(self, timeout: float | None = None) -> None:
        readable, _, _ = select.select(
            [self._gcs_socket, self._px4_socket], [], [], timeout
        )
        if self._gcs_socket in readable:
            payload, peer = self._gcs_socket.recvfrom(MAX_DATAGRAM_SIZE)
            if peer != self._latest_gcs:
                self._latest_gcs = peer
                print(f"QGroundControl peer: {peer[0]}:{peer[1]}", flush=True)
            self._px4_socket.send(payload)
        if self._px4_socket in readable:
            payload = self._px4_socket.recv(MAX_DATAGRAM_SIZE)
            if self._latest_gcs is not None:
                self._gcs_socket.sendto(payload, self._latest_gcs)

    def serve_forever(self) -> None:
        while True:
            self.relay_once()

    def close(self) -> None:
        self._gcs_socket.close()
        self._px4_socket.close()


def main() -> int:
    try:
        config = ProxyConfig.from_environment(os.environ)
        print(
            "MAVLink relay: "
            f"GCS {config.gcs_bind_address}:{config.gcs_port} <-> "
            f"{config.px4_bind_address}:{config.px4_local_port} -> "
            f"PX4 {config.px4_address}:{config.px4_port}",
            flush=True,
        )
        relay = MavlinkUdpRelay(config)
        try:
            relay.serve_forever()
        finally:
            relay.close()
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    except OSError as error:
        print(f"Unable to start MAVLink relay: {error}", file=sys.stderr)
        return 3
    except KeyboardInterrupt:
        return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
