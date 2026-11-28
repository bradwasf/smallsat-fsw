from __future__ import annotations

import socket
import time
from collections.abc import Iterator

from .codec import CodecError, Deframer, Packet, build_command, frame, parse_telemetry

DEFAULT_TLM_PORT = 5005
DEFAULT_CMD_PORT = 5006
DEFAULT_ACK_PORT = 5007


class TelemetryReceiver:
    def __init__(self, port: int = DEFAULT_TLM_PORT):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(("127.0.0.1", port))
        self.deframer = Deframer()
        self.raw = bytearray()
        self.decode_errors = 0

    def poll(self, timeout_s: float) -> Iterator[Packet]:
        deadline = time.monotonic() + timeout_s
        while True:
            remaining = deadline - time.monotonic()
            self.socket.settimeout(max(remaining, 0.001))
            try:
                data = self.socket.recv(65535)
            except TimeoutError:
                return
            self.raw += data
            for raw_packet in self.deframer.feed(data):
                try:
                    yield parse_telemetry(raw_packet)
                except CodecError:
                    self.decode_errors += 1
            if time.monotonic() >= deadline:
                return

    def close(self) -> None:
        self.socket.close()


class CommandSender:
    def __init__(self, port: int = DEFAULT_CMD_PORT):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.address = ("127.0.0.1", port)
        self.sequence = int(time.time() * 10) & 0x3FFF

    def send(self, name: str, **args) -> int:
        sequence = self.sequence
        self.socket.sendto(frame(build_command(name, sequence=sequence, **args)), self.address)
        self.sequence = (self.sequence + 1) & 0x3FFF
        return sequence

    def close(self) -> None:
        self.socket.close()
