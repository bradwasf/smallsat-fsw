import random
import struct
import zlib
from pathlib import Path

import pytest

from smallsat_ground import codec
from smallsat_ground.dictionary_gen import DICTIONARY, DICTIONARY_CRC

REPO = Path(__file__).resolve().parents[2]


def test_crc16_check_value():
    assert codec.crc16_ccitt(b"123456789") == 0x29B1
    assert codec.crc16_ccitt(b"") == 0xFFFF


@pytest.mark.parametrize(
    "raw, encoded",
    [
        (b"\x00", b"\x01\x01"),
        (b"\x00\x00", b"\x01\x01\x01"),
        (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"),
        (b"\x11\x22\x33\x44", b"\x05\x11\x22\x33\x44"),
        (b"", b"\x01"),
    ],
)
def test_cobs_known_vectors(raw, encoded):
    assert codec.cobs_encode(raw) == encoded
    assert codec.cobs_decode(encoded) == raw


def test_cobs_round_trip_all_lengths():
    rng = random.Random(1)
    for length in list(range(0, 300)) + [507, 508, 509, 1000]:
        for zero_fraction in (0.0, 0.05, 1.0):
            raw = bytes(0 if rng.random() < zero_fraction else rng.randrange(1, 256) for _ in range(length))
            encoded = codec.cobs_encode(raw)
            assert 0 not in encoded
            assert codec.cobs_decode(encoded) == raw


@pytest.mark.parametrize("bad", [b"\x05\x11\x22", b"\x02\x00", b"\x00"])
def test_cobs_decode_rejects_malformed(bad):
    with pytest.raises(codec.CodecError):
        codec.cobs_decode(bad)


def test_deframer_handles_split_frames_garbage_and_resync():
    deframer = codec.Deframer()
    good = codec.frame(b"\x11\x22\x00\x33")
    out = list(deframer.feed(good[:2]))
    out += list(deframer.feed(good[2:] + b"\x00\x00" + b"\x09\x01\x00" + codec.frame(b"\x7f")))
    assert out == [b"\x11\x22\x00\x33", b"\x7f"]
    assert deframer.frame_errors == 1


def test_telemetry_round_trip_for_every_packet():
    rng = random.Random(7)
    for definition in DICTIONARY["telemetry"]:
        values = {}
        for f in definition["fields"]:
            if f["type"].startswith("f"):
                make = lambda: struct.unpack(">f", struct.pack(">f", rng.uniform(-1e3, 1e3)))[0]  # noqa: E731
                if f["type"] == "f64":
                    make = lambda: rng.uniform(-1e9, 1e9)  # noqa: E731
            else:
                bits = {"8": 8, "16": 16, "32": 32, "64": 64}[f["type"][1:]]
                low = -(1 << (bits - 1)) if f["type"].startswith("i") else 0
                high = (1 << (bits - 1)) - 1 if f["type"].startswith("i") else (1 << bits) - 1
                make = lambda low=low, high=high: rng.randint(low, high)  # noqa: E731
            values[f["name"]] = make() if f["count"] == 1 else [make() for _ in range(f["count"])]
        raw = codec.build_telemetry(definition["name"], sequence=5, time_s=1234.5, values=values)
        packet = codec.parse_telemetry(raw)
        assert packet.name == definition["name"]
        assert packet.sequence == 5
        assert packet.time_s == 1234.5
        assert packet.fields == values


def test_parse_rejects_every_single_bit_error():
    raw = codec.build_telemetry("CMD_ACK", 1, 2.0, {"opcode": 2, "sequence": 3, "stage": 0, "reason": 0})
    for bit in range(len(raw) * 8):
        corrupted = bytearray(raw)
        corrupted[bit // 8] ^= 1 << (bit % 8)
        with pytest.raises(codec.CodecError):
            codec.parse_telemetry(bytes(corrupted))


def test_command_packet_layout():
    raw = codec.build_command("SET_MODE", sequence=0x1234, mode="Mode.SUN_SAFE")
    assert raw[:6] == bytes([0x18, 0xC0, 0xD2, 0x34, 0x00, 0x04])
    assert raw[6:8] == b"\x00\x02"
    assert raw[8] == 2
    assert struct.unpack(">H", raw[-2:])[0] == codec.crc16_ccitt(raw[:-2])
    assert len(raw) == 6 + 2 + 1 + 2


def test_command_value_resolution_and_checks():
    raw = codec.build_command("PARAM_SET", param_id="param.bdot_gain", value=1.5e5)
    assert struct.unpack(">Hd", raw[8:18]) == (codec.PARAMS_BY_NAME["bdot_gain"]["id"], 1.5e5)
    raw = codec.build_command("SET_TARGET_INERTIAL", q=["1", "0", "0", "0"])
    assert struct.unpack(">4f", raw[8:24]) == (1.0, 0.0, 0.0, 0.0)

    with pytest.raises(codec.CodecError):
        codec.build_command("SET_MODE", mode=9)
    with pytest.raises(codec.CodecError):
        codec.build_command("NO_SUCH_COMMAND")
    with pytest.raises(codec.CodecError):
        codec.build_command("SET_MODE", wrong_name=1)
    with pytest.raises(codec.CodecError):
        codec.build_command("SET_TARGET_INERTIAL", q=[float("nan"), 0, 0, 0])
    assert codec.build_command("SET_MODE", check=False, mode=9)[8] == 9


def test_event_rendering_uses_dictionary_text_and_enums():
    severity, name, text = codec.render_event({"event_id": 0x0002, "severity": 1, "time_us": 0, "args": [1, 2, 1, 0]})
    assert (severity, name) == ("INFO", "MODE_CHANGE")
    assert text == "Mode DETUMBLE -> SUN_SAFE (reason AUTONOMOUS)"

    value = struct.unpack(">I", struct.pack(">f", 42.5))[0]
    _, _, text = codec.render_event({"event_id": 0x0030, "severity": 2, "time_us": 0, "args": [8, 5, value, 0]})
    assert text == "Monitor WHEEL_0_RESIDUAL tripped (fault WHEEL_0_FAULT, value 42.5)"

    _, _, text = codec.render_event({"event_id": 0x0010, "severity": 2, "time_us": 0, "args": [0x7EEE, 5, 0, 0]})
    assert text == "Command 0x7EEE rejected: UNKNOWN_OPCODE"

    severity, name, _ = codec.render_event({"event_id": 0x7777, "severity": 9, "time_us": 0, "args": [0, 0, 0, 0]})
    assert name == "EVENT_0x7777" and severity == "?"


def test_bit_names():
    assert codec.bit_names("FaultId", 0b101) == ["GYRO_A_FAULT", "GYRO_BOTH_FAILED"]
    assert codec.bit_names("FaultId", 0) == []


def test_generated_module_matches_the_dictionary_file():
    source = (REPO / "dictionary" / "smallsat.yaml").read_bytes()
    assert zlib.crc32(source) & 0xFFFFFFFF == DICTIONARY_CRC, "run the build (or tools/dictgen/generate.py) to regenerate"


def test_every_format_string_renders():
    for event in DICTIONARY["events"]:
        _, name, text = codec.render_event({"event_id": event["id"], "severity": 1, "time_us": 0, "args": [1, 2, 3, 4]})
        assert name == event["name"]
        assert "{" not in text, f"{name}: unrendered placeholder in '{text}'"
