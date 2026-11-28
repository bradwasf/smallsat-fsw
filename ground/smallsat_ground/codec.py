from __future__ import annotations

import math
import struct
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field
from typing import Any

from .dictionary_gen import DICTIONARY

PRIMARY_HEADER_SIZE = 6
TM_SECONDARY_SIZE = 6
TC_SECONDARY_SIZE = 2
CRC_SIZE = 2
SEVERITIES = ["DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"]

TELEMETRY_BY_APID = {p["apid"]: p for p in DICTIONARY["telemetry"]}
TELEMETRY_BY_NAME = {p["name"]: p for p in DICTIONARY["telemetry"]}
COMMANDS_BY_NAME = {c["name"]: c for c in DICTIONARY["commands"]}
COMMANDS_BY_OPCODE = {c["opcode"]: c for c in DICTIONARY["commands"]}
EVENTS_BY_ID = {e["id"]: e for e in DICTIONARY["events"]}
PARAMS_BY_NAME = {p["name"]: p for p in DICTIONARY["parameters"]}
PARAMS_BY_ID = {p["id"]: p for p in DICTIONARY["parameters"]}
ENUMS = DICTIONARY["enums"]
ENUM_NAMES = {name: {value: key for key, value in values.items()} for name, values in ENUMS.items()}


class CodecError(ValueError):
    pass


def _crc16_table() -> list[int]:
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
        table.append(crc & 0xFFFF)
    return table


_CRC16_TABLE = _crc16_table()


def crc16_ccitt(data: bytes, seed: int = 0xFFFF) -> int:
    crc = seed
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC16_TABLE[(crc >> 8) ^ byte]
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_index = 0
    code = 1
    for byte in data:
        if byte != 0:
            out.append(byte)
            code += 1
        if byte == 0 or code == 0xFF:
            out[code_index] = code
            code = 1
            code_index = len(out)
            out.append(0)
    out[code_index] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    index = 0
    while index < len(data):
        code = data[index]
        if code == 0:
            raise CodecError("zero byte inside a COBS frame")
        index += 1
        run = data[index : index + code - 1]
        if len(run) != code - 1 or 0 in run:
            raise CodecError("truncated or malformed COBS frame")
        out += run
        index += code - 1
        if code != 0xFF and index < len(data):
            out.append(0)
    return bytes(out)


class Deframer:
    def __init__(self) -> None:
        self._buffer = bytearray()
        self.frame_errors = 0

    def feed(self, data: bytes) -> Iterator[bytes]:
        self._buffer += data
        while True:
            end = self._buffer.find(0)
            if end < 0:
                return
            frame = bytes(self._buffer[:end])
            del self._buffer[: end + 1]
            if not frame:
                continue
            try:
                yield cobs_decode(frame)
            except CodecError:
                self.frame_errors += 1


def frame(packet: bytes) -> bytes:
    return cobs_encode(packet) + b"\x00"


@dataclass
class Packet:
    name: str
    apid: int
    sequence: int
    time_s: float
    fields: dict[str, Any] = field(default_factory=dict)

    def __getitem__(self, key: str) -> Any:
        return self.fields[key]


def _primary_header(packet_type: int, apid: int, sequence: int, data_length: int) -> bytes:
    word0 = (packet_type << 12) | (1 << 11) | (apid & 0x7FF)
    word1 = (3 << 14) | (sequence & 0x3FFF)
    return struct.pack(">HHH", word0, word1, data_length)


def parse_telemetry(packet: bytes) -> Packet:
    if len(packet) < PRIMARY_HEADER_SIZE + TM_SECONDARY_SIZE + CRC_SIZE:
        raise CodecError("packet too short")
    body, (crc,) = packet[:-CRC_SIZE], struct.unpack(">H", packet[-CRC_SIZE:])
    if crc16_ccitt(body) != crc:
        raise CodecError("CRC mismatch")
    word0, word1, data_length = struct.unpack(">HHH", packet[:PRIMARY_HEADER_SIZE])
    if word0 >> 13 != 0 or (word0 >> 12) & 1 != 0 or (word0 >> 11) & 1 != 1:
        raise CodecError("not a telemetry space packet")
    if data_length + 1 + PRIMARY_HEADER_SIZE != len(packet):
        raise CodecError("length field does not match packet size")
    apid = word0 & 0x7FF
    definition = TELEMETRY_BY_APID.get(apid)
    if definition is None:
        raise CodecError(f"unknown APID 0x{apid:03X}")
    seconds, fraction = struct.unpack(">IH", packet[PRIMARY_HEADER_SIZE : PRIMARY_HEADER_SIZE + TM_SECONDARY_SIZE])
    payload = body[PRIMARY_HEADER_SIZE + TM_SECONDARY_SIZE :]
    if len(payload) != definition["size"]:
        raise CodecError(f"{definition['name']}: payload is {len(payload)} bytes, dictionary says {definition['size']}")
    return Packet(
        name=definition["name"],
        apid=apid,
        sequence=word1 & 0x3FFF,
        time_s=seconds + fraction / 65536.0,
        fields=unpack_fields(definition, payload),
    )


def unpack_fields(definition: dict, payload: bytes) -> dict[str, Any]:
    values = struct.unpack(definition["struct"], payload)
    out: dict[str, Any] = {}
    index = 0
    for f in definition["fields"]:
        count = f["count"]
        out[f["name"]] = values[index] if count == 1 else list(values[index : index + count])
        index += count
    return out


def pack_fields(definition: dict, values: dict[str, Any]) -> bytes:
    flat: list[Any] = []
    unknown = set(values) - {f["name"] for f in definition["fields"]}
    if unknown:
        raise CodecError(f"{definition['name']}: unknown field(s) {sorted(unknown)}")
    for f in definition["fields"]:
        value = values.get(f["name"], 0)
        if f["count"] == 1:
            flat.append(value)
        else:
            elements = list(value) if isinstance(value, (list, tuple)) else [value]
            if len(elements) > f["count"]:
                raise CodecError(f"{definition['name']}.{f['name']}: too many elements")
            flat.extend(elements + [0] * (f["count"] - len(elements)))
    try:
        return struct.pack(definition["struct"], *flat)
    except struct.error as error:
        raise CodecError(f"{definition['name']}: {error}") from error


def build_telemetry(name: str, sequence: int, time_s: float, values: dict[str, Any]) -> bytes:
    definition = TELEMETRY_BY_NAME[name]
    payload = pack_fields(definition, values)
    seconds = int(time_s)
    fraction = int((time_s - seconds) * 65536) & 0xFFFF
    data_length = TM_SECONDARY_SIZE + len(payload) + CRC_SIZE - 1
    body = _primary_header(0, definition["apid"], sequence, data_length) + struct.pack(">IH", seconds, fraction) + payload
    return body + struct.pack(">H", crc16_ccitt(body))


def resolve_value(value: Any) -> Any:
    if not isinstance(value, str):
        return value
    scope, _, name = value.partition(".")
    if scope == "param" and name in PARAMS_BY_NAME:
        return PARAMS_BY_NAME[name]["id"]
    if scope in ENUMS and name in ENUMS[scope]:
        return ENUMS[scope][name]
    try:
        return int(value, 0)
    except ValueError:
        return float(value)


def check_ranges(definition: dict, values: dict[str, Any]) -> None:
    for f in definition["fields"]:
        elements = values.get(f["name"], 0)
        for element in elements if isinstance(elements, (list, tuple)) else [elements]:
            if isinstance(element, float) and not math.isfinite(element):
                raise CodecError(f"{definition['name']}.{f['name']}: not finite")
            if f["min"] is not None and element < f["min"]:
                raise CodecError(f"{definition['name']}.{f['name']}={element} below minimum {f['min']}")
            if f["max"] is not None and element > f["max"]:
                raise CodecError(f"{definition['name']}.{f['name']}={element} above maximum {f['max']}")


def build_command(name: str, sequence: int = 0, check: bool = True, **args: Any) -> bytes:
    definition = COMMANDS_BY_NAME.get(name)
    if definition is None:
        raise CodecError(f"unknown command {name}")
    values = {
        key: [resolve_value(v) for v in value] if isinstance(value, (list, tuple)) else resolve_value(value)
        for key, value in args.items()
    }
    if check:
        check_ranges(definition, values)
    payload = pack_fields(definition, values)
    data_length = TC_SECONDARY_SIZE + len(payload) + CRC_SIZE - 1
    body = (
        _primary_header(1, DICTIONARY["command_apid"], sequence, data_length)
        + struct.pack(">H", definition["opcode"])
        + payload
    )
    return body + struct.pack(">H", crc16_ccitt(body))


def enum_name(enum: str, value: int) -> str:
    return ENUM_NAMES.get(enum, {}).get(value, f"?{value}")


def bit_names(enum: str, word: int) -> list[str]:
    return [name for name, bit in ENUMS[enum].items() if word >> bit & 1]


def render_event(fields: dict[str, Any]) -> tuple[str, str, str]:
    definition = EVENTS_BY_ID.get(fields["event_id"])
    severity = SEVERITIES[fields["severity"]] if fields["severity"] < len(SEVERITIES) else "?"
    if definition is None:
        return severity, f"EVENT_0x{fields['event_id']:04X}", f"args {fields['args']}"
    args: list[Any] = []
    for name, raw in zip(definition["args"], fields["args"], strict=False):
        if definition["arg_types"].get(name) == "f32":
            args.append(struct.unpack(">f", struct.pack(">I", raw))[0])
        elif name in definition["arg_enums"]:
            args.append(_EnumValue(raw, enum_name(definition["arg_enums"][name], raw)))
        else:
            args.append(raw)
    try:
        text = definition["format"].format(*args)
    except (IndexError, ValueError):
        text = f"{definition['format']} {args}"
    return severity, definition["name"], text


class _EnumValue(int):
    def __new__(cls, value: int, name: str) -> _EnumValue:
        instance = super().__new__(cls, value)
        instance._name = name
        return instance

    def __format__(self, spec: str) -> str:
        return self._name if spec == "" else int(self).__format__(spec)


def decode_stream(data: bytes | Iterable[bytes]) -> Iterator[Packet]:
    deframer = Deframer()
    chunks = [data] if isinstance(data, (bytes, bytearray)) else data
    for chunk in chunks:
        for raw in deframer.feed(chunk):
            try:
                yield parse_telemetry(raw)
            except CodecError:
                continue
