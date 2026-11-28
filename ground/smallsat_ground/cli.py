from __future__ import annotations

import argparse
import signal
import sys
import time
from pathlib import Path

from rich.console import Console
from rich.live import Live

from . import link
from .codec import (
    COMMANDS_BY_NAME,
    PARAMS_BY_ID,
    CodecError,
    Deframer,
    decode_stream,
    enum_name,
    parse_telemetry,
    render_event,
)
from .dashboard import Dashboard


def _parse_args(pairs: list[str]) -> dict:
    out = {}
    for pair in pairs:
        key, separator, value = pair.partition("=")
        if not separator:
            raise SystemExit(f"expected name=value, got '{pair}'")
        out[key] = value.split(",") if "," in value else value
    return out


def _interrupt(*_: object) -> None:
    raise KeyboardInterrupt


def cmd_monitor(args: argparse.Namespace) -> int:
    dashboard = Dashboard()
    console = Console()
    signal.signal(signal.SIGTERM, _interrupt)
    if args.replay:
        packets = list(decode_stream(Path(args.replay).read_bytes()))
        if not packets:
            raise SystemExit(f"no telemetry in {args.replay}")
        start = packets[0].time_s
        stop_at = start + args.duration if args.duration else float("inf")
        with Live(dashboard.render(), console=console, screen=not args.no_screen, refresh_per_second=8) as live:
            wall_start = time.monotonic()
            for packet in packets:
                if packet.time_s > stop_at:
                    break
                if args.speed > 0:
                    delay = (packet.time_s - start) / args.speed - (time.monotonic() - wall_start)
                    if delay > 0:
                        time.sleep(delay)
                        live.update(dashboard.render())
                dashboard.update(packet)
            live.update(dashboard.render())
    else:
        receiver = link.TelemetryReceiver(args.port)
        deadline = time.monotonic() + args.duration if args.duration else float("inf")
        try:
            with Live(dashboard.render(), console=console, screen=not args.no_screen, refresh_per_second=8) as live:
                while time.monotonic() < deadline:
                    for packet in receiver.poll(0.2):
                        dashboard.update(packet)
                    dashboard.frame_errors = receiver.deframer.frame_errors + receiver.decode_errors
                    live.update(dashboard.render())
        except KeyboardInterrupt:
            pass
        finally:
            receiver.close()
    if args.export_svg:
        dashboard.export_svg(args.export_svg)
        console.print(f"dashboard written to {args.export_svg}")
    return 0


def cmd_send(args: argparse.Namespace) -> int:
    console = Console()
    if args.command not in COMMANDS_BY_NAME:
        console.print(f"[red]unknown command {args.command}[/red]; known: {', '.join(sorted(COMMANDS_BY_NAME))}")
        return 2
    receiver = None if args.no_wait else link.TelemetryReceiver(args.ack_port)
    sender = link.CommandSender(args.port)
    try:
        sequence = sender.send(args.command, **_parse_args(args.args))
    except CodecError as error:
        console.print(f"[red]not sent:[/red] {error}")
        return 2
    console.print(f"sent {args.command} (sequence {sequence})")
    if receiver is None:
        return 0

    opcode = COMMANDS_BY_NAME[args.command]["opcode"]
    deadline = time.monotonic() + args.timeout
    status = 1
    try:
        while time.monotonic() < deadline:
            for packet in receiver.poll(0.1):
                if packet.name != "CMD_ACK" or packet["sequence"] != sequence:
                    continue
                if packet["opcode"] not in (opcode, 0xFFFF):
                    continue
                stage = enum_name("AckStage", packet["stage"])
                reason = enum_name("AckReason", packet["reason"])
                good = stage in ("ACCEPTED", "COMPLETED")
                console.print(f"  [{'green' if good else 'red'}]{stage}[/] {'' if reason == 'OK' else reason}")
                if stage == "COMPLETED":
                    for reply in receiver.poll(0.4) if args.command == "PARAM_GET" else ():
                        if reply.name == "PARAM_VALUE":
                            name = PARAMS_BY_ID.get(reply["param_id"], {}).get("name", reply["param_id"])
                            console.print(f"  {name} = {reply['value']:g}")
                    return 0
                if not good:
                    return 1
        console.print("[yellow]  no final acknowledgement before the timeout[/yellow]")
    finally:
        receiver.close()
        sender.close()
    return status


def cmd_record(args: argparse.Namespace) -> int:
    receiver = link.TelemetryReceiver(args.port)
    deadline = time.monotonic() + args.duration
    count = 0
    try:
        while time.monotonic() < deadline:
            count += sum(1 for _ in receiver.poll(0.2))
    except KeyboardInterrupt:
        pass
    Path(args.out).write_bytes(bytes(receiver.raw))
    print(f"recorded {count} packets ({len(receiver.raw)} bytes) to {args.out}")
    return 0


def cmd_decode(args: argparse.Namespace) -> int:
    deframer = Deframer()
    shown = 0
    errors = 0
    for raw in deframer.feed(Path(args.log).read_bytes()):
        try:
            packet = parse_telemetry(raw)
        except CodecError:
            errors += 1
            continue
        if args.packet and packet.name != args.packet:
            continue
        if packet.name == "EVENT":
            severity, name, text = render_event(packet.fields)
            print(f"{packet.time_s:12.3f} EVENT {severity} {name}: {text}")
        else:
            print(f"{packet.time_s:12.3f} {packet.name} {packet.fields}")
        shown += 1
        if args.limit and shown >= args.limit:
            break
    print(f"# {shown} packets shown, {errors + deframer.frame_errors} undecodable frames", file=sys.stderr)
    return 0


def cmd_plot(args: argparse.Namespace) -> int:
    from . import plots

    for path in plots.plot_all(Path(args.dir), Path(args.out)):
        print(f"wrote {path}")
    return 0


def cmd_report(args: argparse.Namespace) -> int:
    from . import report

    text = report.build(Path(args.dir), Path(args.build) if args.build else None)
    Path(args.out).write_text(text)
    print(f"wrote {args.out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="smallsat-ground",
        description="smallsat-ground: monitor, command, record and plot telemetry of the smallsat flight software.",
    )
    sub = parser.add_subparsers(dest="subcommand", required=True)

    monitor = sub.add_parser("monitor", help="live terminal dashboard")
    monitor.add_argument("--port", type=int, default=link.DEFAULT_TLM_PORT, help="UDP telemetry port")
    monitor.add_argument("--replay", help="replay a telemetry log instead of listening")
    monitor.add_argument("--speed", type=float, default=0.0, help="replay speed (0 = as fast as possible)")
    monitor.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds")
    monitor.add_argument("--export-svg", help="write the final dashboard as an SVG image")
    monitor.add_argument("--no-screen", action="store_true", help="do not switch to the alternate screen")
    monitor.set_defaults(handler=cmd_monitor)

    send = sub.add_parser("send", help="send a command and track its acknowledgements")
    send.add_argument("command", help="command name, e.g. SET_MODE")
    send.add_argument("args", nargs="*", help="arguments as name=value (Enum.NAME and param.<name> are resolved)")
    send.add_argument("--port", type=int, default=link.DEFAULT_CMD_PORT, help="UDP command port")
    send.add_argument("--ack-port", type=int, default=link.DEFAULT_ACK_PORT, help="UDP port to listen on for CMD_ACK")
    send.add_argument("--timeout", type=float, default=3.0)
    send.add_argument("--no-wait", action="store_true", help="do not wait for acknowledgements")
    send.set_defaults(handler=cmd_send)

    record = sub.add_parser("record", help="record live telemetry to a log file")
    record.add_argument("--port", type=int, default=link.DEFAULT_TLM_PORT)
    record.add_argument("--out", required=True)
    record.add_argument("--duration", type=float, default=60.0)
    record.set_defaults(handler=cmd_record)

    decode = sub.add_parser("decode", help="print the packets in a telemetry log")
    decode.add_argument("log")
    decode.add_argument("--packet", help="only this packet name")
    decode.add_argument("--limit", type=int, default=0)
    decode.set_defaults(handler=cmd_decode)

    plot = sub.add_parser("plot", help="regenerate the README figures from SIL telemetry logs")
    plot.add_argument("--dir", default="build/release/sil", help="directory with the .tlm files written by ctest")
    plot.add_argument("--out", default="docs/img")
    plot.set_defaults(handler=cmd_plot)

    report = sub.add_parser("report", help="regenerate docs/results.md from SIL results")
    report.add_argument("--dir", default="build/release/sil")
    report.add_argument("--out", default="docs/results.md")
    report.add_argument("--build", default="build/release", help="build directory (for the footprint section)")
    report.set_defaults(handler=cmd_report)

    args = parser.parse_args(argv)
    return args.handler(args)


if __name__ == "__main__":
    sys.exit(main())
