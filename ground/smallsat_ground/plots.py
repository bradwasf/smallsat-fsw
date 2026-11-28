from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .codec import enum_name, render_event  # noqa: E402
from .logfile import Log  # noqa: E402

SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]
SURFACE = "#fcfcfb"
TEXT = "#0b0b0b"
TEXT_SECONDARY = "#52514e"
MUTED = "#898781"
GRID = "#e1e0d9"
AXIS = "#c3c2b7"
SHADE = "#ecebe6"
CRITICAL = "#d03b3b"
RAD_TO_DEG = 180.0 / np.pi
ORBIT_PERIOD_S = 5677.0

plt.rcParams.update(
    {
        "figure.facecolor": SURFACE,
        "axes.facecolor": SURFACE,
        "savefig.facecolor": SURFACE,
        "axes.edgecolor": AXIS,
        "axes.labelcolor": TEXT_SECONDARY,
        "axes.titlecolor": TEXT,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.labelsize": 9,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": GRID,
        "grid.linewidth": 0.6,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "xtick.labelcolor": TEXT_SECONDARY,
        "ytick.labelcolor": TEXT_SECONDARY,
        "xtick.labelsize": 8.5,
        "ytick.labelsize": 8.5,
        "lines.linewidth": 2.0,
        "lines.solid_capstyle": "round",
        "legend.frameon": False,
        "legend.fontsize": 8.5,
        "legend.labelcolor": TEXT_SECONDARY,
        "font.family": "sans-serif",
        "font.sans-serif": ["Helvetica Neue", "Helvetica", "Arial", "DejaVu Sans"],
        "figure.dpi": 110,
        "savefig.dpi": 160,
    }
)


def _shade_eclipse(ax, log: Log, scale: float = 1.0, label: bool = True) -> None:
    t = log.time("SIM_TRUTH") * scale
    if t.size == 0:
        return
    eclipse = log.series("SIM_TRUTH", "in_eclipse") > 0.5
    edges = np.flatnonzero(np.diff(eclipse.astype(int)))
    starts = [0] if eclipse[0] else []
    starts += [i + 1 for i in edges if not eclipse[i]]
    ends = [i + 1 for i in edges if eclipse[i]] + ([eclipse.size - 1] if eclipse[-1] else [])
    for n, (a, b) in enumerate(zip(starts, ends, strict=False)):
        ax.axvspan(t[a], t[min(b, t.size - 1)], color=SHADE, lw=0, label="eclipse" if label and n == 0 else None)


def _mode_changes(log: Log) -> list[tuple[float, str]]:
    out = []
    for packet in log.of("EVENT"):
        severity, name, _ = render_event(packet.fields)
        if name == "MODE_CHANGE":
            out.append((packet.fields["time_us"] * 1e-6, enum_name("Mode", packet.fields["args"][1])))
    return out


def _mark_events(ax, events: list[tuple[float, str]], scale: float = 1.0, y: float = 0.03) -> None:
    for time_s, label in events:
        ax.axvline(time_s * scale, color=MUTED, lw=0.8)
        ax.text(time_s * scale, y, f" {label}", transform=ax.get_xaxis_transform(), fontsize=8, color=TEXT_SECONDARY,
                va="bottom", ha="left")


def _finish(fig, path: Path, source: str) -> Path:
    fig.text(0.995, 0.005, source, ha="right", va="bottom", fontsize=7, color=MUTED)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)
    return path


def plot_detumble(log: Log, out: Path) -> Path:
    t = log.time("SIM_TRUTH") / 60.0
    rate = np.linalg.norm(log.series("SIM_TRUTH", "rate_true_rps"), axis=1) * RAD_TO_DEG
    ta = log.time("ADCS_ACT") / 60.0
    dipole = log.series("ADCS_ACT", "mtq_dipole_am2")

    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(9, 5.6), sharex=True, height_ratios=[3, 1.4])
    ax.plot(t, rate, color=SERIES[0])
    ax.set_yscale("log")
    ax.set_ylabel("body rate magnitude [deg/s]")
    ax.set_title("Detumble from a 10 deg/s tip-off (B-dot, magnetorquers only)")
    ax.axhline(0.5, color=AXIS, lw=1.0)
    ax.text(t[-1], 0.5, "0.5 deg/s requirement ", ha="right", va="bottom", fontsize=8, color=TEXT_SECONDARY)
    hold = 300.0 / 60.0
    below = rate < 0.5
    first = None
    for i in np.flatnonzero(below & ~np.roll(below, 1)):
        j = np.searchsorted(t, t[i] + hold)
        if j < rate.size and below[i:j].all():
            first = i
            break
    if first is not None:
        ax.plot([t[first]], [rate[first]], "o", color=SERIES[0], ms=6, mec=SURFACE, mew=1.5)
        ax.annotate(
            f"below 0.5 deg/s at {t[first]:.0f} min ({t[first] * 60 / ORBIT_PERIOD_S:.2f} orbits)",
            (t[first], rate[first]), xytext=(-8, -16), textcoords="offset points", fontsize=8.5, color=TEXT, ha="right",
        )
    sun_safe = [ts for ts, mode in _mode_changes(log) if mode == "SUN_SAFE"]
    if sun_safe:
        ax.text(sun_safe[0] / 60.0 + 4, 1.15, "slew to the sun at the 1 deg/s rate limit", fontsize=8.5,
                color=TEXT_SECONDARY, va="bottom")
    _mark_events(ax, _mode_changes(log), scale=1 / 60.0)

    for axis, name, color in zip(range(3), "xyz", SERIES, strict=False):
        ax2.plot(ta, dipole[:, axis], color=color, lw=1.2, label=f"m{name}")
    ax2.set_ylabel("dipole [A·m²]")
    ax2.set_xlabel("time since separation [min]")
    ax2.legend(ncols=3, loc="upper right")
    ax2.set_title("Magnetorquer commands", fontsize=9.5)
    fig.tight_layout()
    return _finish(fig, out, "decoded from 01_detumble.tlm by smallsat-ground")


def plot_sun_acquisition(log: Log, out: Path) -> Path:
    t = log.time("SIM_TRUTH") / 60.0
    angle = log.series("SIM_TRUTH", "sun_angle_deg")
    fig, ax = plt.subplots(figsize=(9, 3.6))
    _shade_eclipse(ax, log, 1 / 60.0)
    ax.plot(t, angle, color=SERIES[0], label="true angle between +X (array normal) and the sun")
    ax.set_ylabel("sun angle [deg]")
    ax.set_xlabel("time [min]")
    ax.set_ylim(bottom=0)
    ax.set_title("Sun acquisition and hold in SUN_SAFE (coarse sun sensors + gyro + wheels)")
    _mark_events(ax, _mode_changes(log), scale=1 / 60.0)
    ax.legend(loc="upper right")
    fig.tight_layout()
    return _finish(fig, out, "decoded from 02_sun_acquisition.tlm by smallsat-ground")


def plot_pointing(log: Log, out: Path, start_s: float = 3500.0) -> Path:
    t = log.time("SIM_TRUTH")
    keep = t >= start_s
    hours = t[keep] / 3600.0
    point = log.series("SIM_TRUTH", "point_err_deg")[keep] * 3600.0
    est = log.series("SIM_TRUTH", "est_err_deg")[keep] * 3600.0

    truth_only = Log([p for p in log.packets if p.name == "SIM_TRUTH" and p.time_s >= start_s])
    fig, axes = plt.subplots(2, 1, figsize=(9, 5.4), sharex=True)
    for ax, values, color, title in (
        (axes[0], point, SERIES[0], "True pointing error (attitude vs nadir reference)"),
        (axes[1], est, SERIES[1], "True MEKF estimation error (attitude vs estimate)"),
    ):
        _shade_eclipse(ax, truth_only, 1 / 3600.0)
        ax.plot(hours, values, color=color, lw=0.9)
        p9973 = float(np.percentile(values, 99.73))
        ax.axhline(p9973, color=TEXT_SECONDARY, lw=1.0)
        ax.set_ylabel("error [arcsec]")
        ax.set_ylim(bottom=0)
        ax.set_title(f"{title}: 99.73 % of samples below {p9973:.0f} arcsec ({p9973 / 3600:.4f} deg)")
    axes[0].legend(loc="upper left", framealpha=0.9, frameon=True, edgecolor="none", facecolor=SURFACE)
    axes[1].set_xlabel("time [h]")
    fig.tight_layout()
    return _finish(fig, out, "decoded from 03_nominal_pointing.tlm by smallsat-ground")


def plot_momentum(log_dump: Log, log_no_dump: Log, out: Path) -> Path:
    fig, ax = plt.subplots(figsize=(9, 4.0))
    for log, color, label in ((log_no_dump, SERIES[1], "dumping disabled"), (log_dump, SERIES[0], "dumping enabled")):
        t = log.time("SIM_TRUTH") / ORBIT_PERIOD_S
        momentum = np.linalg.norm(log.series("SIM_TRUTH", "wheel_momentum_nms"), axis=1) * 1e3
        ax.plot(t, momentum, color=color, lw=1.4, label=label)
        ax.text(t[-1], momentum[-1], f" {label}", color=TEXT_SECONDARY, fontsize=8.5, va="center")
    ax.set_xlim(0, 11.6)
    ax.set_ylim(bottom=0)
    ax.set_xlabel("time [orbits]")
    ax.set_ylabel("net wheel momentum [mN·m·s]")
    ax.set_title("Wheel momentum over 10 orbits of nadir pointing, with and without magnetic dumping")
    ax.legend(loc="upper left")
    fig.tight_layout()
    return _finish(fig, out, "decoded from 04_momentum_management.tlm and 04b_momentum_no_dumping.tlm by smallsat-ground")


def plot_wheel_seizure(log: Log, out: Path, fault_s: float = 4000.0) -> Path:
    window = (fault_s - 30.0, fault_s + 180.0)
    t = log.time("SIM_TRUTH")
    keep = (t >= window[0]) & (t <= window[1])
    rel = t[keep] - fault_s
    point = log.series("SIM_TRUTH", "point_err_deg")[keep]
    speeds = log.series("SIM_TRUTH", "wheel_speed_rps")[keep] * 60.0 / (2 * np.pi)

    events = []
    for packet in log.of("EVENT"):
        time_s = packet.fields["time_us"] * 1e-6
        if window[0] <= time_s <= window[1]:
            _, name, text = render_event(packet.fields)
            events.append((time_s - fault_s, name, text))

    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(9, 5.8), sharex=True)
    ax.plot(rel, point, color=SERIES[0])
    ax.set_yscale("log")
    ax.set_ylabel("true pointing error [deg]")
    ax.set_title("Wheel 2 seizes at t = 0: detection, three-wheel reconfiguration, recovery")
    peak = int(np.argmax(point))
    ax.annotate(f"peak {point[peak]:.1f} deg", (rel[peak], point[peak]), xytext=(10, -2), textcoords="offset points",
                fontsize=8.5, color=TEXT, va="center")
    above = np.flatnonzero(point >= 0.1)
    if above.size and above[-1] + 1 < point.size:
        i = above[-1] + 1
        ax.plot([rel[i]], [point[i]], "o", color=SERIES[0], ms=6, mec=SURFACE, mew=1.5)
        ax.annotate(f"below 0.1 deg for good at +{rel[i]:.0f} s", (rel[i], point[i]), xytext=(8, 10),
                    textcoords="offset points", fontsize=8.5, color=TEXT)
    ax.axhline(0.1, color=AXIS, lw=1.0)
    detected = [e for e in events if e[1] == "WHEEL_DISABLED"]
    for axis in (ax, ax2):
        axis.axvline(0.0, color=CRITICAL, lw=1.0)
        if detected:
            axis.axvline(detected[0][0], color=MUTED, lw=0.8)
    ax.text(0.0, 0.03, " wheel 2 seizes", transform=ax.get_xaxis_transform(), fontsize=8.5, color=CRITICAL, va="bottom")
    if detected:
        ax.text(detected[0][0], 0.13, f" FDIR excludes wheel 2 at +{detected[0][0]:.1f} s",
                transform=ax.get_xaxis_transform(), fontsize=8.5, color=TEXT_SECONDARY, va="bottom")

    for wheel in range(4):
        ax2.plot(rel, speeds[:, wheel], color=SERIES[wheel], lw=1.6, label=f"wheel {wheel}")
    ax2.set_ylabel("wheel speed [rpm]")
    ax2.set_xlabel("time since fault [s]")
    ax2.set_title("Wheel speeds: the seized rotor stops, the other three absorb its momentum", fontsize=9.5)
    ax2.legend(ncols=4, loc="upper right")
    ax2.set_xlim(window[0] - fault_s, window[1] - fault_s + 4)
    fig.tight_layout()
    return _finish(fig, out, "decoded from 06_wheel_seizure.tlm by smallsat-ground")


def plot_gyro_failover(log: Log, out: Path) -> Path:
    faults = [(3000.0, "dropout"), (5000.0, "stuck-at"), (7000.0, "noise burst")]
    fig, axes = plt.subplots(1, 3, figsize=(9, 3.4), sharey=True)
    t = log.time("SIM_TRUTH")
    point = log.series("SIM_TRUTH", "point_err_deg") * 3600.0
    ts = log.time("ADCS_STATE")
    selected = log.series("ADCS_STATE", "gyro_selected")
    top = 0.0
    for ax, (fault_s, label) in zip(axes, faults, strict=False):
        keep = (t >= fault_s - 10) & (t <= fault_s + 40)
        ax.plot(t[keep] - fault_s, point[keep], color=SERIES[0])
        ax.axvline(0.0, color=CRITICAL, lw=1.0)
        switched = ts[(ts >= fault_s) & (selected > 0.5)]
        delay = switched[0] - fault_s if switched.size else float("nan")
        ax.set_title(f"Gyro A {label} at t = 0\ngyro B selected within {delay:.1f} s", fontsize=9.5)
        ax.set_xlabel("time since fault [s]")
        top = max(top, float(point[keep].max()))
    axes[0].set_ylim(0, top * 1.08)
    axes[0].set_ylabel("true pointing error [arcsec]")
    fig.suptitle("Gyro failures in NOMINAL_POINTING: failover to the redundant unit, mode unchanged", x=0.01,
                 ha="left", fontsize=11, fontweight="bold", color=TEXT)
    fig.tight_layout()
    return _finish(fig, out, "decoded from 05_gyro_failover.tlm by smallsat-ground")


def plot_all(log_dir: Path, out_dir: Path) -> list[Path]:
    made = [
        plot_detumble(Log.load(log_dir / "01_detumble.tlm"), out_dir / "detumble.png"),
        plot_sun_acquisition(Log.load(log_dir / "02_sun_acquisition.tlm"), out_dir / "sun_acquisition.png"),
        plot_pointing(Log.load(log_dir / "03_nominal_pointing.tlm"), out_dir / "pointing.png"),
        plot_momentum(
            Log.load(log_dir / "04_momentum_management.tlm"),
            Log.load(log_dir / "04b_momentum_no_dumping.tlm"),
            out_dir / "momentum.png",
        ),
        plot_gyro_failover(Log.load(log_dir / "05_gyro_failover.tlm"), out_dir / "gyro_failover.png"),
        plot_wheel_seizure(Log.load(log_dir / "06_wheel_seizure.tlm"), out_dir / "wheel_seizure.png"),
    ]
    return made

