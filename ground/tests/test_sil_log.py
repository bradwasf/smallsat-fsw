import json
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest

from smallsat_ground import codec
from smallsat_ground.dashboard import Dashboard
from smallsat_ground.dictionary_gen import DICTIONARY_CRC
from smallsat_ground.logfile import Log

REPO = Path(__file__).resolve().parents[2]
SIL_RUN = os.environ.get("SIL_RUN") or str(REPO / "build/release/apps/sil_run")
SCENARIOS = Path(os.environ.get("SCENARIO_DIR") or REPO / "scenarios")
pytestmark = pytest.mark.skipif(not Path(SIL_RUN).exists(), reason="sil_run not built (set SIL_RUN)")


@pytest.fixture(scope="module")
def rejection_run(tmp_path_factory):
    directory = tmp_path_factory.mktemp("sil")
    log_path, result_path = directory / "run.tlm", directory / "run.json"
    subprocess.run(
        [SIL_RUN, str(SCENARIOS / "08_command_rejection.scn"), "--quiet", "--record", str(log_path), "--out", str(result_path)],
        check=True,
    )
    return log_path, json.loads(result_path.read_text())


def test_every_downlinked_byte_decodes(rejection_run):
    log_path, result = rejection_run
    data = log_path.read_bytes()
    deframer = codec.Deframer()
    packets = [codec.parse_telemetry(raw) for raw in deframer.feed(data)]
    assert deframer.frame_errors == 0
    flight = [p for p in packets if p.name != "SIM_TRUTH"]
    assert len(flight) == result["telemetry_packets"]
    truth = [p for p in packets if p.name == "SIM_TRUTH"]
    assert len(truth) == pytest.approx(result["duration_s"], abs=2)


def test_dictionary_crc_reported_by_flight_software_matches_the_ground(rejection_run):
    log = Log.load(rejection_run[0])
    assert log.count("HK_SYSTEM") > 50
    assert set(log.series("HK_SYSTEM", "dict_crc").astype(int)) == {DICTIONARY_CRC}


def test_acknowledgements_tell_the_story_of_the_scenario(rejection_run):
    log = Log.load(rejection_run[0])
    acks = [
        (codec.enum_name("AckStage", p["stage"]), codec.enum_name("AckReason", p["reason"])) for p in log.of("CMD_ACK")
    ]
    assert acks == [
        ("ACCEPTED", "OK"), ("COMPLETED", "OK"),
        ("REJECTED", "CRC_MISMATCH"),
        ("REJECTED", "UNKNOWN_APID"),
        ("REJECTED", "UNKNOWN_OPCODE"),
        ("REJECTED", "BAD_LENGTH"),
        ("REJECTED", "ARG_OUT_OF_RANGE"),
        ("REJECTED", "ARG_OUT_OF_RANGE"),
        ("REJECTED", "WRONG_MODE"),
        ("ACCEPTED", "OK"), ("FAILED", "EXEC_FAILED"),
        ("ACCEPTED", "OK"), ("FAILED", "ARG_OUT_OF_RANGE"),
        ("ACCEPTED", "OK"), ("COMPLETED", "OK"),
    ]
    rejected_events = [p for p in log.of("EVENT") if codec.render_event(p.fields)[1] == "CMD_REJECTED"]
    assert len(rejected_events) == 7
    hk = log.of("HK_SYSTEM")[-1]
    assert (hk["cmd_accepted"], hk["cmd_rejected"], hk["cmd_completed"], hk["cmd_failed"]) == (4, 7, 2, 2)


def test_sequence_counts_are_gapless_per_apid(rejection_run):
    log = Log.load(rejection_run[0])
    for name in ("HK_SYSTEM", "ADCS_STATE", "ADCS_ACT", "EVENT", "CMD_ACK"):
        sequence = np.array([p.sequence for p in log.of(name)])
        assert sequence[0] == 0
        assert np.all(np.diff(sequence) == 1), f"{name}: lost or reordered packets"


def test_dashboard_renders_and_exports_from_a_log(rejection_run, tmp_path):
    dashboard = Dashboard()
    for packet in Log.load(rejection_run[0]).packets:
        dashboard.update(packet)
    svg = tmp_path / "dashboard.svg"
    dashboard.export_svg(str(svg))
    text = svg.read_text()
    for expected in ("DETUMBLE", "MATCH", "CMD_REJECTED", "no&#160;faults&#160;latched", "rejected&#160;7"):
        assert expected in text, expected
