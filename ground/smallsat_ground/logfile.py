from __future__ import annotations

from collections import defaultdict
from pathlib import Path

import numpy as np

from .codec import Packet, decode_stream


def read_packets(path: str | Path) -> list[Packet]:
    return list(decode_stream(Path(path).read_bytes()))


class Log:
    def __init__(self, packets: list[Packet]):
        self.packets = packets
        self._by_name: dict[str, list[Packet]] = defaultdict(list)
        for packet in packets:
            self._by_name[packet.name].append(packet)

    @classmethod
    def load(cls, path: str | Path) -> Log:
        return cls(read_packets(path))

    def count(self, name: str) -> int:
        return len(self._by_name.get(name, []))

    def of(self, name: str) -> list[Packet]:
        return self._by_name.get(name, [])

    def time(self, name: str) -> np.ndarray:
        return np.array([p.time_s for p in self.of(name)])

    def series(self, name: str, field: str) -> np.ndarray:
        return np.array([p.fields[field] for p in self.of(name)], dtype=float)

    def summary(self) -> dict[str, int]:
        return {name: len(packets) for name, packets in sorted(self._by_name.items())}
