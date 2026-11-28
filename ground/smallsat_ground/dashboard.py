from __future__ import annotations

import io
import math
from collections import deque
from typing import Any

from rich import box
from rich.console import Console, Group
from rich.layout import Layout
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

from .codec import DICTIONARY, ENUMS, Packet, bit_names, enum_name, render_event
from .dictionary_gen import DICTIONARY_CRC

MODE_STYLE = {
    "BOOT": "bold white on grey37",
    "DETUMBLE": "bold black on yellow",
    "SUN_SAFE": "bold black on cyan",
    "NOMINAL_POINTING": "bold white on green",
    "SAFE": "bold white on red",
}
SEVERITY_STYLE = {"DEBUG": "dim", "INFO": "white", "WARNING": "yellow", "ERROR": "red", "CRITICAL": "bold white on red"}
TASK_NAMES = list(ENUMS["TaskId"])
RAD_TO_DEG = 180.0 / math.pi
RPS_TO_RPM = 60.0 / (2.0 * math.pi)
WHEEL_MAX_RPM = 6000.0


def _bar(value: float, full_scale: float, width: int = 16) -> Text:
    half = width // 2
    filled = min(half, int(round(abs(value) / full_scale * half)))
    cells = [" "] * width
    for i in range(filled):
        cells[half + i if value >= 0 else half - 1 - i] = "█"
    text = Text("".join(cells[:half]), style="blue")
    text.append("│", style="dim")
    text.append("".join(cells[half:]), style="blue")
    return text


def _fmt(value: Any, spec: str, fallback: str = "—") -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return fallback
    return format(value, spec)


class Dashboard:
    def __init__(self, title: str = "smallsat-fsw", max_events: int = 12):
        self.title = title
        self.latest: dict[str, Packet] = {}
        self.events: deque[tuple[float, str, str, str]] = deque(maxlen=max_events)
        self.acks: deque[tuple[float, str, str, str]] = deque(maxlen=5)
        self.packet_count = 0
        self.byte_count = 0
        self.frame_errors = 0

    def update(self, packet: Packet) -> None:
        self.packet_count += 1
        if packet.name == "EVENT":
            severity, name, text = render_event(packet.fields)
            self.events.append((packet.fields["time_us"] * 1e-6, severity, name, text))
        elif packet.name == "CMD_ACK":
            opcode = packet["opcode"]
            command = next((c["name"] for c in DICTIONARY["commands"] if c["opcode"] == opcode), f"0x{opcode:04X}")
            self.acks.append(
                (packet.time_s, command, enum_name("AckStage", packet["stage"]), enum_name("AckReason", packet["reason"]))
            )
        else:
            self.latest[packet.name] = packet


    def _header(self) -> Panel:
        hk = self.latest.get("HK_SYSTEM")
        mode = enum_name("Mode", hk["mode"]) if hk else "NO TELEMETRY"
        line = Text()
        line.append(f" {mode} ", style=MODE_STYLE.get(mode, "bold"))
        if hk:
            line.append(f"   MET {hk.time_s:9.1f} s", style="bold")
            line.append(f"   boot #{hk['boot_count']} ({enum_name('ResetCause', hk['reset_cause'])})")
            match = hk["dict_crc"] == DICTIONARY_CRC
            line.append("   dictionary ")
            line.append("MATCH" if match else "MISMATCH", style="green" if match else "bold red")
            line.append(f" 0x{hk['dict_crc']:08X}", style="dim")
        line.append(f"   rx {self.packet_count} pkts", style="dim")
        if self.frame_errors:
            line.append(f"  {self.frame_errors} frame errors", style="red")
        return Panel(line, title=f"[bold]{self.title}[/bold]", box=box.ROUNDED)

    def _attitude(self) -> Panel:
        state = self.latest.get("ADCS_STATE")
        truth = self.latest.get("SIM_TRUTH")
        table = Table.grid(padding=(0, 2))
        table.add_column(style="dim")
        table.add_column(justify="right")
        table.add_column(style="dim")
        if state:
            rate = [r * RAD_TO_DEG for r in state["rate_rps"]]
            flags = bit_names("AdcsFlag", state["flags"])
            table.add_row("attitude error (on board)", _fmt(state["att_err_deg"], "8.4f"), "deg")
            table.add_row("body rate x / y / z", " ".join(f"{r:+7.3f}" for r in rate), "deg/s")
            table.add_row("body rate magnitude", f"{math.sqrt(sum(r * r for r in rate)):8.4f}", "deg/s")
            table.add_row("sun angle (+X to sun)", _fmt(state["sun_angle_deg"], "8.2f", "eclipse"), "deg")
            sigma = max(state["att_sigma_deg"])
            table.add_row("MEKF 1-sigma (worst axis)", f"{sigma * 3600:8.1f}", "arcsec")
            bias = [b * RAD_TO_DEG * 3600 for b in state["gyro_bias_rps"]]
            table.add_row("gyro bias estimate", " ".join(f"{b:+7.1f}" for b in bias), "deg/h")
            table.add_row("gyro in use", "AB"[state["gyro_selected"] & 1], "")
            shown = {
                "ESTIMATOR_CONVERGED": "MEKF",
                "STAR_TRACKER_VALID": "ST",
                "SUN_VALID": "SUN",
                "MAG_VALID": "MAG",
                "GYRO_VALID": "GYRO",
                "MOMENTUM_DUMP_ACTIVE": "DUMP",
                "WHEEL_TORQUE_SATURATED": "SAT",
            }
            status = Text()
            for flag, label in shown.items():
                status.append(f" {label} ", style="black on green" if flag in flags else "dim")
                status.append(" ")
            table.add_row("status", status, "")
        if truth:
            table.add_row("", "", "")
            table.add_row("true pointing error [sim]", _fmt(truth["point_err_deg"], "8.4f"), "deg")
            table.add_row("true estimation error [sim]", _fmt(truth["est_err_deg"], "8.4f"), "deg")
            table.add_row("eclipse [sim]", "yes" if truth["in_eclipse"] else "no", "")
        if not state and not truth:
            table.add_row("waiting for ADCS_STATE", "", "")
        return Panel(table, title="Attitude", box=box.ROUNDED)

    def _actuators(self) -> Panel:
        act = self.latest.get("ADCS_ACT")
        state = self.latest.get("ADCS_STATE")
        table = Table(box=None, padding=(0, 1), show_header=True, header_style="dim")
        table.add_column("wheel")
        table.add_column("speed [rpm]", justify="right")
        table.add_column(f"±{WHEEL_MAX_RPM / 4:.0f} rpm", justify="center")
        table.add_column("torque [mN·m]", justify="right")
        table.add_column("")
        if act:
            mask = state["wheel_enabled_mask"] if state else 0x0F
            for i in range(4):
                rpm = act["wheel_speed_rps"][i] * RPS_TO_RPM
                enabled = mask >> i & 1
                table.add_row(
                    f"RW{i}",
                    f"{rpm:+8.0f}",
                    _bar(rpm, WHEEL_MAX_RPM / 4),
                    f"{act['wheel_torque_cmd_nm'][i] * 1e3:+7.3f}",
                    Text("in use", style="green") if enabled else Text("EXCLUDED", style="bold red"),
                )
            momentum = math.sqrt(sum(h * h for h in act["wheel_momentum_nms"])) * 1e3
            dipole = " ".join(f"{m:+6.3f}" for m in act["mtq_dipole_am2"])
            footer = Text(f"net wheel momentum {momentum:6.3f} mN·m·s    torquer dipole {dipole} A·m²", style="dim")
            return Panel(Group(table, footer), title="Actuators", box=box.ROUNDED)
        return Panel("waiting for ADCS_ACT", title="Actuators", box=box.ROUNDED)

    def _faults(self) -> Panel:
        hk = self.latest.get("HK_SYSTEM")
        if not hk:
            return Panel("waiting for HK_SYSTEM", title="Faults", box=box.ROUNDED)
        latched = bit_names("FaultId", hk["faults_latched"])
        active = set(bit_names("FaultId", hk["faults_active"]))
        if not latched:
            body: Any = Text("no faults latched", style="green")
        else:
            body = Text()
            for name in latched:
                body.append("● ", style="red" if name in active else "yellow")
                body.append(name)
                body.append("  active\n" if name in active else "  latched\n", style="dim")
        return Panel(body, title="Faults (FDIR)", box=box.ROUNDED)

    def _commands(self) -> Panel:
        hk = self.latest.get("HK_SYSTEM")
        lines = Text()
        if hk:
            lines.append(
                f"accepted {hk['cmd_accepted']}  rejected {hk['cmd_rejected']}  "
                f"completed {hk['cmd_completed']}  failed {hk['cmd_failed']}\n"
            )
            lines.append(
                f"sequence {enum_name('SeqState', hk['seq_state'])} {hk['seq_next']}/{hk['seq_count']}   "
                f"downlink {hk['tlm_packets_sent']} pkts, {hk['tlm_packets_deferred']} deferred\n",
                style="dim",
            )
        for time_s, command, stage, reason in self.acks:
            style = "green" if stage in ("ACCEPTED", "COMPLETED") else "red"
            lines.append(f"{time_s:9.1f}  {command:<20} ")
            lines.append(f"{stage}", style=style)
            lines.append(f" {reason}\n" if reason != "OK" else "\n", style="dim")
        return Panel(lines, title="Commands", box=box.ROUNDED)

    def _scheduler(self) -> Panel:
        stats = self.latest.get("SCHED_STATS")
        hk = self.latest.get("HK_SYSTEM")
        table = Table(box=None, padding=(0, 1), header_style="dim")
        table.add_column("task")
        table.add_column("mean [µs]", justify="right")
        table.add_column("max [µs]", justify="right")
        table.add_column("overruns", justify="right")
        if stats:
            for i, name in enumerate(TASK_NAMES):
                overruns = stats["overruns"][i]
                table.add_row(
                    name.lower(),
                    f"{stats['exec_mean_ns'][i] / 1e3:8.2f}",
                    f"{stats['exec_max_ns'][i] / 1e3:8.2f}",
                    Text(str(overruns), style="red" if overruns else "dim"),
                )
            margin = 100.0 * (1.0 - stats["frame_max_ns"] / 10e6)
            footer = Text(
                f"frame mean {stats['frame_mean_ns'] / 1e3:.2f} µs  max {stats['frame_max_ns'] / 1e3:.2f} µs  "
                f"margin at 100 Hz {margin:.2f} %",
                style="dim",
            )
            if hk:
                footer.append(f"\nframe overruns {hk['frame_overruns']}  ticks skipped {hk['ticks_skipped']}")
            return Panel(Group(table, footer), title="Scheduler", box=box.ROUNDED)
        return Panel("waiting for SCHED_STATS", title="Scheduler", box=box.ROUNDED)

    def _events(self) -> Panel:
        table = Table.grid(padding=(0, 1))
        table.add_column(justify="right", style="dim")
        table.add_column()
        table.add_column()
        for time_s, severity, name, text in self.events:
            table.add_row(f"{time_s:9.2f}", Text(f"{severity:<8}", style=SEVERITY_STYLE.get(severity, "")), f"{name}: {text}")
        if not self.events:
            table.add_row("", "", "no events yet")
        return Panel(table, title="Event log", box=box.ROUNDED)

    def render(self) -> Layout:
        layout = Layout()
        layout.split_column(
            Layout(self._header(), size=3),
            Layout(name="upper", size=16),
            Layout(name="middle", size=8),
            Layout(self._events(), name="events"),
        )
        layout["upper"].split_row(Layout(self._attitude()), Layout(self._scheduler()))
        layout["middle"].split_row(
            Layout(self._actuators(), ratio=3), Layout(self._faults(), ratio=1), Layout(self._commands(), ratio=2)
        )
        return layout

    def export_svg(self, path: str, width: int = 150, height: int = 43) -> None:
        console = Console(record=True, width=width, height=height, file=io.StringIO(), force_terminal=True)
        console.print(self.render())
        console.save_svg(path, title=f"{self.title} — ground monitor")
