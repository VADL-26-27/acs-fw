"""Plot a decoded flight CSV (from flight_log.py parse) as time-aligned panels."""

import argparse
import math
from pathlib import Path
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


SURFACE, INK, INK2, MUTED = "#fcfcfb", "#0b0b0b", "#52514e", "#898781"
GRID, AXIS, BAND = "#e1e0d9", "#c3c2b7", "#f0efec"
S1, S2, S3 = "#2a78d6", "#eb6834", "#1baf7a"
PANELS = (
    ("Altitude (ft, filtered)", 2.0),
    ("Vertical velocity (ft/s, filtered)", 1.5),
    ("Vertical acceleration (g, filtered)", 1.3),
    ("Body acceleration (m/s²)", 1.5),
    ("Attitude (deg)", 1.5),
    ("Barometric pressure (kPa)", 1.1),
)
BOOST_WINDOW_S = 5  # the boost peak is searched for before this time
LANDING_HEIGHT_FT = 50  # the landing spike is searched for this close to the ground
ACS_PERIOD_MS = 50.0
METERS_TO_FEET = 3.28084

ACS_MODES = (
    "MPC",
    "MPC_UNREACHABLE",
    "SKIP_STOWED",
    "BAD_INPUT",
    "SOLVE_FAIL",
    "FAULT",
)

ACS_PANELS = (
    ("Control loop period (ms)", 1.3),
    ("Predicted apogee (ft)", 2.0),
    ("Fin deflection (deg)", 1.5),
    ("Optimization cost", 1.3),
    ("Solver iterations", 1.1),
    ("Solver damping", 1.3),
    ("Controller mode", 1.5),
    ("Controller health", 1.3),
)

def break_at_wraps(values):
    """Break the line at +/-180 degree wraps so it doesn't draw vertical streaks."""
    v = values.to_numpy(dtype=float).copy()
    v[np.r_[False, np.abs(np.diff(v)) > 180]] = np.nan
    return v


def end_labels(ax, items, min_sep=0.11):
    """Label series at the right edge, nudged apart so they never collide."""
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
    gyro_columns = (("gx", S1), ("gy", S2), ("gz", S3))
    has_gyro = all(name in d.columns for name, _ in gyro_columns)
    panels = PANELS
    if has_gyro:
        panels = (*PANELS[:-1], ("Body angular velocity (rad/s)", 1.5), PANELS[-1])
    fig, axes = plt.subplots(len(panels), 1, sharex=True, figsize=(12, 17 if has_gyro else 15),
                             gridspec_kw={"height_ratios": [p[1] for p in panels], "hspace": 0.26})

    # Flight-state spans, shaded alternately on every panel.
    spans = d.groupby((d.flight_state != d.flight_state.shift()).cumsum()).agg(
        state=("flight_state", "first"), t0=("t", "first"), t1=("t", "last"))
    xmin, xmax = d.t.min(), d.t.max()
    for ax, (panel_title, _) in zip(axes, panels):
        for i, s in enumerate(spans.itertuples()):
            if i % 2:
                ax.axvspan(s.t0, s.t1, color=BAND, lw=0, zorder=0)
            if i:
                ax.axvline(s.t0, color=AXIS, lw=0.8, zorder=1)
        ax.set_title(panel_title, loc="left", fontsize=11, color=INK, fontweight="bold", pad=6)
        ax.grid(axis="y", color=GRID, lw=0.7, zorder=1)
        ax.set_axisbelow(True)
        ax.tick_params(length=0)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.set_xlim(xmin, xmax)

    ax_alt, ax_vel, ax_acc, ax_body, ax_att = axes[:5]
    ax_p = axes[-1]
    ax_alt.plot(d.t, d.altitude, color=S1, lw=2, label="Filtered")
    valid_pressure = np.isfinite(d.pressure) & (d.pressure > 0)
    reference = d.loc[valid_pressure & np.isfinite(d.altitude)].head(1)
    if not reference.empty:
        p0 = reference.pressure.iloc[0]
        offset = reference.altitude.iloc[0]
        baro = offset + 44330.0 * 3.28084 * (1 - (d.pressure.where(valid_pressure) / p0) ** 0.190295)
        ax_alt.plot(d.t, baro, color=S2, lw=1.2, ls="--", label="From pressure")
        ax_alt.legend(loc="upper left", frameon=False)
    # Headroom so the apogee callout clears the state names above the panel.
    lo, hi = ax_alt.get_ylim()
    ax_alt.set_ylim(top=hi + 0.078 * (hi - lo))
    ax_vel.plot(d.t, d.velocity, color=S1, lw=1.6)
    ax_acc.plot(d.t, d.acceleration, color=S1, lw=1.1)
    ax_p.plot(d.t, d.pressure, color=S1, lw=1.6)
    for c, col in (("ax", S1), ("ay", S2), ("az", S3)):
        ax_body.plot(d.t, d[c], color=col, lw=0.9, alpha=0.95)
    for c, col in (("yaw", S1), ("pitch", S2), ("roll", S3)):
        ax_att.plot(d.t, break_at_wraps(d[c]), color=col, lw=1.1)
    ax_att.set_yticks([-180, -90, 0, 90, 180])
    if has_gyro:
        ax_gyro = axes[-2]
        for name, color in gyro_columns:
            ax_gyro.plot(d.t, d[name], color=color, lw=1.1)
        end_labels(ax_gyro, [(name, d[name].iloc[-1], color) for name, color in gyro_columns])

    # Selective direct labels: the handful of values people read this chart for.
    i = d.altitude.idxmax()
    callout(ax_alt, d.t[i], d.altitude[i], f"Apogee {d.altitude[i]:,.0f} ft at T+{d.t[i]:.1f} s", 16, 2)
    i = d.velocity.idxmax()
    callout(ax_vel, d.t[i], d.velocity[i], f"Peak {d.velocity[i]:.0f} ft/s at T+{d.t[i]:.1f} s", 16, -2)
    i = d.velocity.idxmin()
    callout(ax_vel, d.t[i], d.velocity[i], f"Descent peak −{abs(d.velocity[i]):.0f} ft/s", 0, 26, ha="center")
    i = d[d.t < BOOST_WINDOW_S].acceleration.idxmax()
    callout(ax_acc, d.t[i], d.acceleration[i], f"Boost {d.acceleration[i]:.1f} g", -14, 0, ha="right")
    if (d.flight_state == "LANDED").any():  # otherwise the log has no touchdown to label
        landing = d[d.flight_state.isin(("DEPLOYMENT", "LANDED"))
                    & (d.altitude < d.altitude.iloc[-1] + LANDING_HEIGHT_FT)]
        i = landing.acceleration.idxmax()
        callout(ax_acc, d.t[i], d.acceleration[i], f"Landing spike {d.acceleration[i]:.1f} g", -14, 0, ha="right")

    for ax, cols in ((ax_body, (("ax", S1), ("ay", S2), ("az", S3))),
                     (ax_att, (("yaw", S1), ("pitch", S2), ("roll", S3)))):
        end_labels(ax, [(c, d[c].iloc[-1], col) for c, col in cols])

    # State names in a strip above the first panel, with launch as T=0.
    for s in spans.itertuples():
        if s.t1 - s.t0 < 1:  # too short to centre a name in, e.g. the final LANDED sample
            x, ha = s.t0 + 0.4, "left"
        else:
            x, ha = (s.t0 + s.t1) / 2, "center"
        ax_alt.text(x, 1.17, s.state, transform=ax_alt.get_xaxis_transform(), ha=ha,
                    va="bottom", fontsize=9, color=INK2, fontweight="bold")

    ax_p.set_xlabel("Time since launch detection (s)", color=INK2)
    ax_p.set_xticks(np.arange(math.ceil(xmin / 10) * 10, xmax, 10))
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

def plot_acs(d, imu, title, output, *, exclusive=False):
    launch = imu.loc[
        imu.flight_state == "LAUNCH", "timestamp_ms"
    ]

    if launch.empty:
        raise ValueError("IMU log never reaches LAUNCH")

    if d.empty:
        raise ValueError("ACS log contains no records")

    t0 = launch.iloc[0]

    d = d.copy()
    imu = imu.copy()

    d["t"] = (d.timestamp_ms - t0) / 1000.0
    imu["t"] = (imu.timestamp_ms - t0) / 1000.0

    d["period_ms"] = d.timestamp_ms.diff()

    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": [
            "Inter", "Noto Sans",
            "Liberation Sans", "DejaVu Sans"
        ],
        "font.size": 10,
        "axes.edgecolor": AXIS,
        "axes.labelcolor": INK2,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.facecolor": SURFACE,
        "figure.facecolor": SURFACE,
    })

    fig, axes = plt.subplots(
        len(ACS_PANELS),
        1,
        sharex=True,
        figsize=(12, 19),
        gridspec_kw={
            "height_ratios": [p[1] for p in ACS_PANELS],
            "hspace": 0.32,
        },
    )

    spans = imu.groupby(
        (imu.flight_state != imu.flight_state.shift()).cumsum()
    ).agg(
        state=("flight_state", "first"),
        t0=("t", "first"),
        t1=("t", "last"),
    )

    xmin = imu.t.min()
    xmax = imu.t.max()

    for ax, (panel_title, _) in zip(axes, ACS_PANELS):
        for i, s in enumerate(spans.itertuples()):
            if i % 2:
                ax.axvspan(
                    s.t0, s.t1,
                    color=BAND, lw=0, zorder=0
                )

            if i:
                ax.axvline(
                    s.t0,
                    color=AXIS, lw=0.8, zorder=1
                )

        ax.set_title(
            panel_title,
            loc="left",
            fontsize=11,
            color=INK,
            fontweight="bold",
            pad=6,
        )

        ax.grid(axis="y", color=GRID, lw=0.7)
        ax.set_axisbelow(True)
        ax.tick_params(length=0)
        ax.set_xlim(xmin, xmax)

        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)

    (
        ax_period,
        ax_apo,
        ax_fin,
        ax_cost,
        ax_iters,
        ax_lambda,
        ax_mode,
        ax_health,
    ) = axes

    # --------------------------------------------------
    # Control loop timing
    # --------------------------------------------------

    ax_period.plot(
        d.t, d.period_ms,
        color=S1, lw=0.9,
        label="Measured period",
    )

    ax_period.axhline(
        ACS_PERIOD_MS,
        color=S2, lw=1.2, ls="--",
        label="50 ms target",
    )

    periods = d.period_ms.dropna()

    if not periods.empty:
        mean = periods.mean()
        std = periods.std(ddof=0)
        frequency = 1000.0 / mean if mean > 0 else np.nan

        timing_text = (
            f"Mean: {mean:.3f} ms  |  "
            f"Frequency: {frequency:.3f} Hz  |  "
            f"Std: {std:.3f} ms  |  "
            f"Min: {periods.min():.0f} ms  |  "
            f"Max: {periods.max():.0f} ms"
        )

        ax_period.text(
            0.99, 0.95,
            timing_text,
            transform=ax_period.transAxes,
            ha="right",
            va="top",
            fontsize=8.5,
            color=INK2,
            bbox=dict(
                facecolor=SURFACE,
                edgecolor="none",
                alpha=0.9,
            ),
        )

    ax_period.legend(
        loc="lower left", frameon=False, fontsize=9
    )

    # --------------------------------------------------
    # Apogee predictions
    # --------------------------------------------------

    ax_apo.plot(
        d.t,
        d.acs_apo_pred * METERS_TO_FEET,
        color=S1, lw=1.8,
        label="Predicted",
    )

    ax_apo.plot(
        d.t,
        d.acs_apo_stowed * METERS_TO_FEET,
        color=S2, lw=1.2, ls="--",
        label="Stowed",
    )

    ax_apo.plot(
        d.t,
        d.acs_apo_full * METERS_TO_FEET,
        color=S3, lw=1.2, ls="--",
        label="Full deployment",
    )

    ax_apo.legend(
        loc="upper right", frameon=False, fontsize=9
    )

    # --------------------------------------------------
    # Fin deflection
    # --------------------------------------------------

    ax_fin.step(
        d.t,
        np.rad2deg(d.acs_d_cmd),
        where="post",
        color=S1, lw=1.6,
        label="Commanded",
    )

    ax_fin.plot(
        d.t,
        np.rad2deg(d.acs_delta_s),
        color=S2, lw=1.2, ls="--",
        label="Measured",
    )

    ax_fin.legend(
        loc="upper right", frameon=False, fontsize=9
    )

    # --------------------------------------------------
    # Optimization cost
    # --------------------------------------------------

    ax_cost.plot(
        d.t, d.acs_cost,
        color=S1, lw=1.2,
    )

    ax_cost.set_yscale("symlog", linthresh=1e-6)

    # --------------------------------------------------
    # Solver iterations
    # --------------------------------------------------

    ax_iters.step(
        d.t, d.acs_iters,
        where="post",
        color=S1, lw=1.2,
    )

    ax_iters.set_ylim(bottom=0)

    ax_iters.yaxis.set_major_locator(
        matplotlib.ticker.MaxNLocator(integer=True)
    )

    # --------------------------------------------------
    # Solver damping
    # --------------------------------------------------

    ax_lambda.plot(
        d.t, d.acs_lambda,
        color=S1, lw=1.2,
    )

    ax_lambda.set_yscale("symlog", linthresh=1e-6)

    # --------------------------------------------------
    # Controller mode
    # --------------------------------------------------

    ax_mode.step(
        d.t, d.acs_mode,
        where="post",
        color=S1, lw=1.5,
    )

    ax_mode.set_yticks(
        np.arange(len(ACS_MODES)),
        labels=ACS_MODES,
        fontsize=8,
    )

    ax_mode.set_ylim(-0.5, len(ACS_MODES) - 0.5)

    # --------------------------------------------------
    # Controller health
    # --------------------------------------------------

    ax_health.step(
        d.t, d.acs_ok,
        where="post",
        color=S3, lw=1.4,
        label="OK",
    )

    ax_health.step(
        d.t, d.acs_fault,
        where="post",
        color=S2, lw=1.4, ls="--",
        label="Fault",
    )

    ax_health.set_yticks([0, 1])
    ax_health.set_ylim(-0.15, 1.15)

    ax_fails = ax_health.twinx()

    ax_fails.step(
        d.t, d.acs_fails,
        where="post",
        color=S1, lw=1.2,
        label="Failure count",
    )

    ax_fails.set_ylabel("Failure count", color=S1)
    ax_fails.tick_params(axis="y", colors=S1, length=0)
    ax_fails.set_ylim(bottom=0)

    ax_fails.yaxis.set_major_locator(
        matplotlib.ticker.MaxNLocator(integer=True)
    )

    ax_fails.spines["top"].set_visible(False)
    ax_fails.spines["left"].set_visible(False)

    lines1, labels1 = ax_health.get_legend_handles_labels()
    lines2, labels2 = ax_fails.get_legend_handles_labels()

    ax_health.legend(
        lines1 + lines2,
        labels1 + labels2,
        loc="upper right",
        frameon=False,
        fontsize=9,
    )

    # --------------------------------------------------
    # Flight state labels
    # --------------------------------------------------

    for s in spans.itertuples():
        if s.t1 - s.t0 < 1:
            x, ha = s.t0 + 0.4, "left"
        else:
            x, ha = (s.t0 + s.t1) / 2, "center"

        ax_period.text(
            x, 1.17, s.state,
            transform=ax_period.get_xaxis_transform(),
            ha=ha,
            va="bottom",
            fontsize=9,
            color=INK2,
            fontweight="bold",
        )

    ax_health.set_xlabel(
        "Time since launch detection (s)",
        color=INK2,
    )

    ax_health.set_xticks(
        np.arange(
            math.ceil(xmin / 10) * 10,
            xmax,
            10,
        )
    )

    fig.text(
        0.07, 0.968, title,
        ha="left",
        va="center",
        fontsize=16,
        fontweight="bold",
        color=INK,
    )

    fig.subplots_adjust(
        left=0.16,
        right=0.91,
        top=0.92,
        bottom=0.05,
    )

    try:
        if exclusive:
            with output.open("xb") as image:
                fig.savefig(image, format="png", dpi=170)
        else:
            fig.savefig(output, dpi=170)
    finally:
        plt.close(fig)

def main():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument(
        "input",
        type=Path,
        help="IMU CSV written by flight_log.py parse",
    )

    parser.add_argument(
        "output",
        type=Path,
        nargs="?",
        help="IMU plot output path",
    )

    parser.add_argument(
        "--title",
        help="Chart title",
    )

    parser.add_argument(
        "--acs",
        type=Path,
        help="ACS CSV path (default: auto-detect)",
    )

    parser.add_argument(
        "--acs-output",
        type=Path,
        help="ACS plot output path",
    )

    parser.add_argument(
        "--no-acs",
        action="store_true",
        help="Only generate the IMU telemetry plot",
    )

    args = parser.parse_args()

    output = args.output or args.input.with_suffix(".png")

    acs_input = args.acs or args.input.with_name(
        args.input.stem + "_acs.csv"
    )

    acs_output = args.acs_output or output.with_name(
        output.stem + "_acs.png"
    )

    title = args.title or default_title(args.input)

    try:
        imu = pd.read_csv(args.input)

        plot_flight(
            imu,
            title,
            output,
        )

        print(f"Wrote {output}")

        if not args.no_acs:
            if acs_input.exists():
                acs = pd.read_csv(acs_input)

                plot_acs(
                    acs,
                    imu,
                    f"{title} | ACS diagnostics",
                    acs_output,
                )

                print(f"Wrote {acs_output}")

            elif args.acs is not None:
                raise FileNotFoundError(acs_input)

            else:
                print("No ACS CSV found; skipping ACS plot")

    except (OSError, ValueError) as error:
        print(f"{error}.", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
