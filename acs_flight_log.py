"""Download a LOG1, LOG2 or LOG3 flight over USART2 and write a CSV and PNG.

    python3 acs_flight_log.py analyze COM12 flight.csv    download, verify, write CSV + PNG
    python3 acs_flight_log.py download COM12 flight.bin   save the raw serial dump only
    python3 acs_flight_log.py parse flight.bin flight.csv decode and verify a saved dump
    python3 acs_flight_log.py plot flight.csv [out.png]   plot an existing CSV
"""

import argparse
import csv
import math
from pathlib import Path
import re
import struct
import sys
import tempfile
import time
import zlib

# Plotting needs matplotlib, numpy and pandas; download and parse work without them.
try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    import pandas as pd
except ImportError as error:
    PLOT_IMPORT_ERROR = error
else:
    PLOT_IMPORT_ERROR = None


SECTOR_SIZE = 4096
LOG_START = 0x1000
LOG_SECTORS = (32 * 1024 * 1024 - LOG_START) // SECTOR_SIZE
HEADER = struct.Struct("<4s5I")
CRC = struct.Struct("<I")
FIELDS = (
    "timestamp_ms", "yaw", "pitch", "roll", "ax", "ay", "az", "pressure",
    "altitude", "velocity", "acceleration", "flight_state", "phase",
)

STATES = ("STANDBY", "LAUNCH", "MECO", "ACTUATE", "RETRACT", "DESCENT", "DEPLOYMENT", "LANDED")
LOG3_FIELDS = (*FIELDS[:11], "enc0_deg", "enc1_deg", "enc2_deg", "fin_cmd_deg", *FIELDS[11:])
FORMATS = {
    b"LOG1": (struct.Struct("<I10fI"), 80, FIELDS),
    b"LOG2": (struct.Struct("<I13fI"), 67, (*FIELDS[:4], "gx", "gy", "gz", *FIELDS[4:])),
    b"LOG3": (struct.Struct("<I14fI"), 63, LOG3_FIELDS),
}



def receive_dump(port, output):
    port.reset_input_buffer()
    port.write(b"LOG DUMP\n")
    banner = b"\r\nLOG DUMP 1\r\n"
    refused = b"\r\nLOG DUMP REFUSED\r\n"
    tail = b""
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        tail = (tail + port.read(1))[-len(refused):]
        if tail.endswith(refused):
            raise ValueError("board refused LOG DUMP; check LOG STATUS on the ground")
        if tail.endswith(banner):
            break
    else:
        raise ValueError("timed out waiting for LOG DUMP response")

    sectors = 0
    while True:
        tag = port.read(1)
        if tag == b"E":
            return sectors
        if tag == b"X":
            raise ValueError("board reported a flash read error")
        if tag != b"D" or sectors == LOG_SECTORS:
            raise ValueError(f"invalid or missing frame tag after {sectors} sectors")
        data = port.read(SECTOR_SIZE)
        if len(data) != SECTOR_SIZE:
            raise ValueError(f"serial timeout in sector {sectors}")
        output.write(data)
        sectors += 1


def parse_dump(source, output):
    """Write the valid prefix to CSV and return (records, dropped).

    A missing or invalid footer raises ValueError after writing that prefix.
    """
    writer = csv.writer(output)
    sequence = ground_records = total_records = 0
    expected_ground = None
    seen_flight = False
    log_magic = None

    while sector := source.read(SECTOR_SIZE):
        if len(sector) != SECTOR_SIZE:
            raise ValueError(f"truncated sector {sequence}")
        if sector == b"\xff" * SECTOR_SIZE:
            break
        magic, kind, flight_id, index, count, info = HEADER.unpack_from(sector)
        if sequence == 0 and magic in FORMATS:
            log_magic = magic
            record_format, max_records, fields = FORMATS[magic]
            writer.writerow(fields)
        if magic != log_magic or flight_id != LOG_START or index != sequence:
            raise ValueError(f"invalid header or sequence in sector {sequence}")
        if kind not in (1, 2, 3, 4) or (sequence == 0) != (kind == 1):
            raise ValueError(f"unexpected block type in sector {sequence}")

        data_block = kind in (2, 3)
        if data_block and not 1 <= count <= max_records:
            raise ValueError(f"invalid record count in sector {sequence}")
        payload_end = HEADER.size + (count * record_format.size if data_block else 0)
        expected_crc, = CRC.unpack_from(sector, payload_end)
        if zlib.crc32(sector[:payload_end]) != expected_crc:
            raise ValueError(f"CRC mismatch in sector {sequence}")

        if kind == 1:
            if count != 0 or info > 3000:
                raise ValueError("invalid prelaunch record count")
            expected_ground = info
        elif kind == 4:
            if count != total_records or ground_records != expected_ground:
                raise ValueError("footer record count does not match the log")
            return total_records, info
        else:
            if kind == 2:
                if seen_flight or ground_records + count > expected_ground:
                    raise ValueError(f"unexpected ground records in sector {sequence}")
                ground_records += count
            else:
                if ground_records != expected_ground:
                    raise ValueError("flight data starts before all ground records")
                seen_flight = True
            phase = "ground" if kind == 2 else "flight"
            records = list(record_format.iter_unpack(sector[HEADER.size:payload_end]))
            if any(row[-1] >= len(STATES) for row in records):
                raise ValueError(f"invalid flight state in sector {sequence}")
            for *values, state in records:
                writer.writerow((*values, STATES[state], phase))
            total_records += count
        sequence += 1

    raise ValueError(f"no valid completion footer; recovered {total_records} records")


def run_dump_command(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    download = commands.add_parser("download", help="save the raw serial dump")
    download.add_argument("port", help="serial port, e.g. COM12")
    download.add_argument("output", type=Path, help="new .bin output file")
    download.add_argument("--baud", type=int, choices=(1000000, 500000), default=1000000)
    parse = commands.add_parser("parse", help="decode and verify a saved dump")
    parse.add_argument("input", type=Path)
    parse.add_argument("output", type=Path, help="new .csv output file")
    args = parser.parse_args(argv)

    try:
        if args.command == "download":
            try:
                import serial
            except ImportError:
                parser.error("download requires pyserial (python -m pip install pyserial)")
            with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=2) as port:
                with args.output.open("xb") as output:
                    sectors = receive_dump(port, output)
            print(f"Saved {sectors} sectors to {args.output}. Run parse to verify the log.")
        else:
            with args.input.open("rb") as source, args.output.open(
                "x", encoding="utf-8", newline=""
            ) as output:
                count, dropped = parse_dump(source, output)
            print(f"Verified {count} records. Firmware reports {dropped} dropped.")
    except (OSError, ValueError) as error:
        print(f"{error}. Any output already written was preserved.", file=sys.stderr)
        return 1
    return 0


# ---- Plotting (formerly plot_flight.py) ----

SURFACE, INK, INK2, MUTED = "#fcfcfb", "#0b0b0b", "#52514e", "#898781"
GRID, AXIS, BAND = "#e1e0d9", "#c3c2b7", "#f0efec"
S1, S2, S3 = "#2a78d6", "#eb6834", "#1baf7a"
# (key, title, height ratio). Optional panels are added only when the CSV has their columns.
PANEL_ALT = ("alt", "Altitude (ft, filtered)", 2.0)
PANEL_VEL = ("vel", "Vertical velocity (ft/s, filtered)", 1.5)
PANEL_ACC = ("acc", "Vertical acceleration (g, filtered)", 1.3)
PANEL_FIN = ("fin", "Fin angle (deg): command vs. encoders", 1.6)
PANEL_BODY = ("body", "Body acceleration (m/s²)", 1.5)
PANEL_ATT = ("att", "Attitude (deg)", 1.5)
PANEL_GYRO = ("gyro", "Body angular velocity (rad/s)", 1.5)
PANEL_P = ("p", "Barometric pressure (kPa)", 1.1)
INCHES_PER_RATIO = 1.68  # keeps the original 15 in tall figure for the six base panels

GYRO_COLUMNS = (("gx", S1), ("gy", S2), ("gz", S3))
ENCODER_COLUMNS = (("enc0_deg", S1), ("enc1_deg", S2), ("enc2_deg", S3))
FIN_CMD_COLUMN = "fin_cmd_deg"
# Raw encoder reading (0-360) when each fin is at 0 deg. Calibrate on the bench.
ENCODER_ZERO_DEG = (0.0, 0.0, 0.0)
# Encoder degrees per fin degree: 1.0 if the encoder sits on the fin shaft,
# the servo gear ratio if it sits on the servo output.
ENCODER_PER_FIN_DEG = 1.0
FIN_ZOOM_PAD_S = 0.5  # time shown either side of ACTUATE in the fin inset

BOOST_WINDOW_S = 5  # the boost peak is searched for before this time
LANDING_HEIGHT_FT = 50  # the landing spike is searched for this close to the ground


def break_at_wraps(values):
    """Break the line at +/-180 degree wraps so it doesn't draw vertical streaks."""
    v = values.to_numpy(dtype=float).copy()
    v[np.r_[False, np.abs(np.diff(v)) > 180]] = np.nan
    return v


def last_finite(values):
    """Last non-NaN value, or NaN if there is none (encoders log NaN when stale)."""
    finite = values[np.isfinite(values)]
    return finite.iloc[-1] if len(finite) else np.nan


def encoder_fin_angle(raw, zero):
    """Map a 0-360 encoder reading to a signed fin angle, so 0 deg doesn't wrap to 359."""
    return ((raw - zero + 180.0) % 360.0 - 180.0) / ENCODER_PER_FIN_DEG


def end_labels(ax, items, min_sep=0.11):
    """Label series at the right edge, nudged apart so they never collide."""
    items = [(name, y, c) for name, y, c in items if np.isfinite(y)]
    if not items:
        return
    lo, hi = ax.get_ylim()
    rows = sorted(((y - lo) / (hi - lo), name, c) for name, y, c in items)
    pos = [r[0] for r in rows]
    for i in range(1, len(pos)):
        pos[i] = max(pos[i], pos[i - 1] + min_sep)
    overflow = pos[-1] - 0.97
    if overflow > 0:
        pos = [p - overflow for p in pos]
    for p, (_, name, c) in zip(pos, rows):
        ax.annotate("", xy=(1.022, p), xytext=(1.006, p), xycoords="axes fraction",
                    arrowprops=dict(arrowstyle="-", color=c, lw=2.5))
        ax.text(1.028, p, name, transform=ax.transAxes, va="center", color=INK2, fontsize=9.5)


def callout(ax, x, y, text, dx, dy, ha="left"):
    ax.annotate(text, xy=(x, y), xytext=(dx, dy), textcoords="offset points", ha=ha,
                va="center", fontsize=9.5, color=INK,
                arrowprops=dict(arrowstyle="-", color=MUTED, lw=0.8, shrinkA=2, shrinkB=2))
    ax.plot([x], [y], "o", ms=6, color=S1, mec=SURFACE, mew=1.5, zorder=5)


def plot_fins(a, d):
    """Commanded fin angle as a dashed step trace over the three measured fin angles.

    Stale encoder samples are NaN in the log, so they show up as gaps in the lines.
    """
    labels = []
    for n, ((c, col), zero) in enumerate(zip(ENCODER_COLUMNS, ENCODER_ZERO_DEG)):
        angle = encoder_fin_angle(d[c], zero)
        a.plot(d.t, angle, color=col, lw=1.2, alpha=0.95)
        labels.append((f"fin {n}", last_finite(angle), col))
    a.plot(d.t, d[FIN_CMD_COLUMN], color=INK, lw=1.6, ls="--", drawstyle="steps-post", zorder=4)
    labels.append(("cmd", last_finite(d[FIN_CMD_COLUMN]), INK))
    if not any(d[c].notna().any() for c, _ in ENCODER_COLUMNS):
        a.text(0.5, 0.5, "No valid encoder readings in this log", transform=a.transAxes,
               ha="center", va="center", color=MUTED, fontsize=10)
    end_labels(a, labels)

    # ACTUATE is short next to the whole flight, so zoom in on it to show servo response.
    actuate = d.loc[d.flight_state == "ACTUATE", "t"]
    if actuate.empty:
        return
    t0, t1 = actuate.iloc[0] - FIN_ZOOM_PAD_S, actuate.iloc[-1] + FIN_ZOOM_PAD_S
    z = d[(d.t >= t0) & (d.t <= t1)]
    inset = a.inset_axes([0.5, 0.2, 0.36, 0.75])
    for (c, col), zero in zip(ENCODER_COLUMNS, ENCODER_ZERO_DEG):
        inset.plot(z.t, encoder_fin_angle(z[c], zero), color=col, lw=1.2, alpha=0.95)
    inset.plot(z.t, z[FIN_CMD_COLUMN], color=INK, lw=1.4, ls="--", drawstyle="steps-post", zorder=4)
    inset.set_xlim(t0, t1)
    inset.set_facecolor(SURFACE)
    inset.grid(color=GRID, lw=0.6)
    inset.tick_params(length=0, labelsize=8)
    for side in inset.spines.values():
        side.set_color(AXIS)
    inset.set_title("ACTUATE, zoomed", fontsize=9, color=INK2, loc="left", pad=3)
    a.indicate_inset_zoom(inset, edgecolor=MUTED)


def plot_flight(d, title, output, *, exclusive=False):
    launch = d.loc[d.flight_state == "LAUNCH", "timestamp_ms"]
    if launch.empty:
        raise ValueError("log never reaches LAUNCH, so it has no T=0 to plot against")
    d = d.assign(t=(d.timestamp_ms - launch.iloc[0]) / 1000.0)

    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Inter", "Noto Sans", "Liberation Sans", "DejaVu Sans"],
        "font.size": 10,
        "axes.edgecolor": AXIS,
        "axes.labelcolor": INK2,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.facecolor": SURFACE,
        "figure.facecolor": SURFACE,
    })
    has_gyro = all(name in d.columns for name, _ in GYRO_COLUMNS)
    has_fins = FIN_CMD_COLUMN in d.columns and all(name in d.columns for name, _ in ENCODER_COLUMNS)
    panels = [PANEL_ALT, PANEL_VEL, PANEL_ACC]
    if has_fins:
        panels.append(PANEL_FIN)
    panels += [PANEL_BODY, PANEL_ATT]
    if has_gyro:
        panels.append(PANEL_GYRO)
    panels.append(PANEL_P)
    ratios = [p[2] for p in panels]
    fig, axes = plt.subplots(len(panels), 1, sharex=True, figsize=(12, INCHES_PER_RATIO * sum(ratios)),
                             gridspec_kw={"height_ratios": ratios, "hspace": 0.26})
    ax = {key: a for (key, _, _), a in zip(panels, axes)}

    # Flight-state spans, shaded alternately on every panel.
    spans = d.groupby((d.flight_state != d.flight_state.shift()).cumsum()).agg(
        state=("flight_state", "first"), t0=("t", "first"), t1=("t", "last"))
    xmin, xmax = d.t.min(), d.t.max()
    for a, (_, panel_title, _) in zip(axes, panels):
        for i, s in enumerate(spans.itertuples()):
            if i % 2:
                a.axvspan(s.t0, s.t1, color=BAND, lw=0, zorder=0)
            if i:
                a.axvline(s.t0, color=AXIS, lw=0.8, zorder=1)
        a.set_title(panel_title, loc="left", fontsize=11, color=INK, fontweight="bold", pad=6)
        a.grid(axis="y", color=GRID, lw=0.7, zorder=1)
        a.set_axisbelow(True)
        a.tick_params(length=0)
        for side in ("top", "right", "left"):
            a.spines[side].set_visible(False)
        a.set_xlim(xmin, xmax)

    ax["alt"].plot(d.t, d.altitude, color=S1, lw=2, label="Filtered")
    valid_pressure = np.isfinite(d.pressure) & (d.pressure > 0)
    reference = d.loc[valid_pressure & np.isfinite(d.altitude)].head(1)
    if not reference.empty:
        p0 = reference.pressure.iloc[0]
        offset = reference.altitude.iloc[0]
        baro = offset + 44330.0 * 3.28084 * (1 - (d.pressure.where(valid_pressure) / p0) ** 0.190295)
        ax["alt"].plot(d.t, baro, color=S2, lw=1.2, ls="--", label="From pressure")
        ax["alt"].legend(loc="upper left", frameon=False)
    # Headroom so the apogee callout clears the state names above the panel.
    lo, hi = ax["alt"].get_ylim()
    ax["alt"].set_ylim(top=hi + 0.078 * (hi - lo))
    ax["vel"].plot(d.t, d.velocity, color=S1, lw=1.6)
    ax["acc"].plot(d.t, d.acceleration, color=S1, lw=1.1)
    ax["p"].plot(d.t, d.pressure, color=S1, lw=1.6)

    line_groups = [
        ("body", (("ax", S1), ("ay", S2), ("az", S3)), lambda c: d[c], 0.9),
        ("att", (("yaw", S1), ("pitch", S2), ("roll", S3)), lambda c: break_at_wraps(d[c]), 1.1),
    ]
    if has_gyro:
        line_groups.append(("gyro", GYRO_COLUMNS, lambda c: d[c], 1.1))
    for key, cols, values, lw in line_groups:
        for c, col in cols:
            ax[key].plot(d.t, values(c), color=col, lw=lw, alpha=0.95)
        end_labels(ax[key], [(c, last_finite(d[c]), col) for c, col in cols])
    ax["att"].set_yticks([-180, -90, 0, 90, 180])

    if has_fins:
        plot_fins(ax["fin"], d)

    # Selective direct labels: the handful of values people read this chart for.
    i = d.altitude.idxmax()
    callout(ax["alt"], d.t[i], d.altitude[i], f"Apogee {d.altitude[i]:,.0f} ft at T+{d.t[i]:.1f} s", 16, 2)
    i = d.velocity.idxmax()
    callout(ax["vel"], d.t[i], d.velocity[i], f"Peak {d.velocity[i]:.0f} ft/s at T+{d.t[i]:.1f} s", 16, -2)
    i = d.velocity.idxmin()
    callout(ax["vel"], d.t[i], d.velocity[i], f"Descent peak −{abs(d.velocity[i]):.0f} ft/s", 0, 26, ha="center")
    i = d[d.t < BOOST_WINDOW_S].acceleration.idxmax()
    callout(ax["acc"], d.t[i], d.acceleration[i], f"Boost {d.acceleration[i]:.1f} g", -14, 0, ha="right")
    if (d.flight_state == "LANDED").any():  # otherwise the log has no touchdown to label
        landing = d[d.flight_state.isin(("DEPLOYMENT", "LANDED"))
                    & (d.altitude < d.altitude.iloc[-1] + LANDING_HEIGHT_FT)]
        i = landing.acceleration.idxmax()
        callout(ax["acc"], d.t[i], d.acceleration[i], f"Landing spike {d.acceleration[i]:.1f} g", -14, 0, ha="right")

    # State names in a strip above the first panel, with launch as T=0.
    for s in spans.itertuples():
        if s.t1 - s.t0 < 1:  # too short to centre a name in, e.g. the final LANDED sample
            x, ha = s.t0 + 0.4, "left"
        else:
            x, ha = (s.t0 + s.t1) / 2, "center"
        ax["alt"].text(x, 1.17, s.state, transform=ax["alt"].get_xaxis_transform(), ha=ha,
                       va="bottom", fontsize=9, color=INK2, fontweight="bold")

    ax["p"].set_xlabel("Time since launch detection (s)", color=INK2)
    ax["p"].set_xticks(np.arange(math.ceil(xmin / 10) * 10, xmax, 10))
    fig.text(0.07, 0.968, title, ha="left", va="center", fontsize=16, fontweight="bold", color=INK)
    fig.subplots_adjust(left=0.07, right=0.93, top=0.91, bottom=0.05)
    try:
        if exclusive:
            with output.open("xb") as image:
                fig.savefig(image, format="png", dpi=170)
        else:
            fig.savefig(output, dpi=170)
    finally:
        plt.close(fig)


def default_title(path):
    match = re.fullmatch(r"flight[ _-]?(\d+)", path.stem, re.IGNORECASE)
    return f"Flight {match[1]} telemetry" if match else f"{path.stem} telemetry"


def plot_main(argv):
    if PLOT_IMPORT_ERROR:
        print(f"{PLOT_IMPORT_ERROR}. Install dependencies with python -m pip install matplotlib pandas", file=sys.stderr)
        return 1
    parser = argparse.ArgumentParser(prog="acs_flight_log.py plot",
                                     description="Plot a decoded flight CSV as time-aligned panels.")
    parser.add_argument("input", type=Path, help="CSV written by flight_log.py parse")
    parser.add_argument("output", type=Path, nargs="?",
                        help="image to write, replacing any existing file (default: input name with .png)")
    parser.add_argument("--title", help="chart title (default: based on the input name)")
    args = parser.parse_args(argv)

    output = args.output or args.input.with_suffix(".png")
    try:
        plot_flight(pd.read_csv(args.input), args.title or default_title(args.input), output)
    except (OSError, ValueError) as error:
        print(f"{error}.", file=sys.stderr)
        return 1
    print(f"Wrote {output}")
    return 0


def main():
    argv = sys.argv[1:]
    if argv and argv[0] in ("download", "parse"):
        return run_dump_command(argv)
    if argv and argv[0] == "plot":
        return plot_main(argv[1:])
    if argv and argv[0] == "analyze":
        argv = argv[1:]

    parser = argparse.ArgumentParser(prog="acs_flight_log.py analyze", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", help="serial port, e.g. COM14")
    parser.add_argument("output", type=Path, help="new CSV path; the PNG uses the same stem")
    parser.add_argument("--baud", type=int, choices=(1000000, 500000), default=1000000)
    parser.add_argument("--title", help="chart title (default: based on the CSV name)")
    args = parser.parse_args(argv)
    if args.output.suffix.lower() != ".csv":
        parser.error("output must have a .csv extension")

    try:
        if PLOT_IMPORT_ERROR:
            raise PLOT_IMPORT_ERROR
        import serial
    except ImportError as error:
        parser.error(f"{error}. Install dependencies with python -m pip install pyserial matplotlib pandas")

    image = args.output.with_suffix(".png")
    try:
        for path in (args.output, image):
            if path.exists() or path.is_symlink():
                raise FileExistsError(f"{path} already exists")
        with tempfile.TemporaryFile() as dump:
            with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=2) as port:
                receive_dump(port, dump)
            dump.seek(0)
            with args.output.open("x", encoding="utf-8", newline="") as output:
                count, dropped = parse_dump(dump, output)
        print(f"Wrote {args.output}. Verified {count} records, with {dropped} dropped by firmware.")
        plot_flight(pd.read_csv(args.output), args.title or default_title(args.output), image, exclusive=True)
        print(f"Wrote {image}")
    except (OSError, ValueError) as error:
        print(f"{error}. Any output already written was preserved.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())