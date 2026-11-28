import os
import struct
import subprocess
from pathlib import Path

import pytest

from smallsat_ground import codec
from smallsat_ground.dictionary_gen import DICTIONARY

TOOL = os.environ.get("XLANG_TOOL") or str(Path(__file__).resolve().parents[2] / "build/release/tests/xlang_tool")
pytestmark = pytest.mark.skipif(not Path(TOOL).exists(), reason="xlang_tool not built (set XLANG_TOOL)")

MASK64 = (1 << 64) - 1
INT_BITS = {"u8": 8, "u16": 16, "u32": 32, "u64": 64, "i8": 8, "i16": 16, "i32": 32, "i64": 64}


def pattern(index: int) -> int:
    z = (index + 0x9E3779B97F4A7C15) & MASK64
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK64
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK64
    return z ^ (z >> 31)


def expected_value(field_type: str, bits: int):
    if field_type in ("f32", "f64"):
        return ((bits >> 40) - (1 << 23)) / 8.0
    width = INT_BITS[field_type]
    value = bits & ((1 << width) - 1)
    if field_type.startswith("i") and value >= 1 << (width - 1):
        value -= 1 << width
    return value


def test_cpp_encodes_python_decodes(tmp_path):
    out = tmp_path / "telemetry.bin"
    subprocess.run([TOOL, "telemetry", str(out)], check=True)
    packets = list(codec.decode_stream(out.read_bytes()))
    assert [p.name for p in packets] == [d["name"] for d in DICTIONARY["telemetry"]], "every packet decodes, in order"

    for sequence, packet in enumerate(packets):
        definition = codec.TELEMETRY_BY_NAME[packet.name]
        assert packet.sequence == sequence
        assert packet.time_s == pytest.approx(sequence + 1.25, abs=1 / 65536)
        counter = definition["apid"] << 16
        for f in definition["fields"]:
            expected = []
            for _ in range(f["count"]):
                expected.append(expected_value(f["type"], pattern(counter)))
                counter += 1
            actual = packet[f["name"]]
            assert (actual if f["count"] > 1 else [actual]) == expected, f"{packet.name}.{f['name']}"


def in_range_value(f: dict, index: int):
    low = f["min"] if f["min"] is not None else (-100.0 if f["type"] in ("f32", "f64") or f["type"][0] == "i" else 0)
    high = f["max"] if f["max"] is not None else (100.0 if f["type"] in ("f32", "f64") else (1 << (INT_BITS[f["type"]] - 1)) - 1)
    fraction = ((index * 37 + 11) % 97) / 96.0
    value = low + (high - low) * fraction
    if f["type"] == "f32":
        return struct.unpack(">f", struct.pack(">f", value))[0]
    if f["type"] == "f64":
        return value
    return int(value)


def format_like_cpp(f: dict, value) -> str:
    if f["type"] == "f32":
        return "f%08x" % struct.unpack(">I", struct.pack(">f", value))[0]
    if f["type"] == "f64":
        return "d%016x" % struct.unpack(">Q", struct.pack(">d", value))[0]
    return str(value)


def test_python_encodes_cpp_validates_and_decodes(tmp_path):
    stream = bytearray()
    expected_lines = []
    for sequence, definition in enumerate(DICTIONARY["commands"]):
        args = {}
        printed = []
        index = sequence * 100
        for f in definition["fields"]:
            if definition["name"] == "SEQ_APPEND" and f["name"] == "opcode":
                elements = [codec.COMMANDS_BY_NAME["NOOP"]["opcode"]]
            else:
                elements = [in_range_value(f, index + k) for k in range(f["count"])]
            index += f["count"]
            args[f["name"]] = elements if f["count"] > 1 else elements[0]
            printed.append(f"{f['name']}=" + ",".join(format_like_cpp(f, e) for e in elements))
        stream += codec.frame(codec.build_command(definition["name"], sequence=sequence, **args))
        expected_lines.append(" ".join([f"reason=0 opcode={definition['opcode']} seq={sequence}"] + printed))

    corrupted = bytearray(codec.build_command("NOOP", sequence=77))
    corrupted[7] ^= 0x01
    stream += codec.frame(bytes(corrupted))
    expected_lines.append(f"reason={codec.ENUMS['AckReason']['CRC_MISMATCH']} opcode=65535 seq=0")
    stream += codec.frame(codec.build_telemetry("CMD_ACK", 1, 0.0, {}))
    expected_lines.append(f"reason={codec.ENUMS['AckReason']['BAD_HEADER']} opcode=65535 seq=0")

    path = tmp_path / "commands.bin"
    path.write_bytes(stream)
    result = subprocess.run([TOOL, "commands", str(path)], check=True, capture_output=True, text=True)
    lines = result.stdout.strip().splitlines()
    assert lines[-1] == "frame_errors=0"
    assert lines[:-1] == expected_lines
