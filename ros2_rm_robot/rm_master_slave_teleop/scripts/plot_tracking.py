#!/usr/bin/env python3
"""Generate a six-axis tracking report from a completed RM65 recording."""

import argparse
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


JOINTS = tuple(f"joint{i}" for i in range(1, 7))
STREAMS = {"target": "Master target", "actual": "Slave feedback", "reference": "OTG reference"}
COLORS = {"target": "C0", "actual": "C1", "reference": "C2"}


def read_log(path):
    samples = {stream: [] for stream in STREAMS}
    events = []
    with path.open(newline="", encoding="utf-8") as source:
        reader = csv.DictReader(source)
        required = {"stream", "t_s", "enabled", *JOINTS}
        if not required.issubset(reader.fieldnames or ()):
            raise ValueError(f"missing tracking CSV columns in {path}")
        for row in reader:
            try:
                t = float(row["t_s"])
                if not np.isfinite(t) or t < 0.0:
                    raise ValueError("invalid receive time")
                stream = row["stream"]
                if stream == "enabled":
                    if row["enabled"] not in ("0", "1"):
                        raise ValueError("invalid hardware state")
                    events.append((t, row["enabled"] == "1"))
                elif stream in samples:
                    values = [float(row[name]) for name in JOINTS]
                    if not np.isfinite(values).all():
                        raise ValueError("non-finite joint position")
                    samples[stream].append((t, *values))
                else:
                    raise ValueError(f"unknown stream {stream!r}")
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path}:{reader.line_num}: {error}") from error

    for stream, rows in samples.items():
        data = np.asarray(rows, dtype=float).reshape(-1, len(JOINTS) + 1)
        if np.any(np.diff(data[:, 0]) <= 0.0):
            raise ValueError(f"{stream} timestamps must increase")
        samples[stream] = data
    if len(samples["target"]) < 2 or len(samples["actual"]) < 2:
        raise ValueError("need at least two samples each for master target and slave feedback")
    return samples, events


def interpolate(source, times, max_gap):
    """Only interpolate where valid bracketing samples exist within max_gap."""
    result = np.full((len(times), len(JOINTS)), np.nan)
    if not len(source):
        return result
    t = source[:, 0]
    high = np.searchsorted(t, times, side="left")
    exact = (high < len(t)) & (t[np.minimum(high, len(t) - 1)] == times)
    result[exact] = source[high[exact], 1:]
    between = np.flatnonzero((high > 0) & (high < len(t)) & ~exact)
    lo = high[between] - 1
    hi = high[between]
    gaps = t[hi] - t[lo]
    keep = gaps <= max_gap
    ids, lo, hi = between[keep], lo[keep], hi[keep]
    weight = ((times[ids] - t[lo]) / gaps[keep])[:, None]
    result[ids] = source[lo, 1:] + weight * (source[hi, 1:] - source[lo, 1:])
    return result


def active_intervals(events, end):
    start = None
    for t, enabled in events:
        if enabled and start is None:
            start = t
        elif not enabled and start is not None:
            yield start, t
            start = None
    if start is not None and start <= end:
        yield start, end


def draw_line(ax, times, values, max_gap, *, label, color):
    # Keep packet gaps visible even when the samples on each side are valid.
    cuts = np.r_[0, np.flatnonzero(np.diff(times) > max_gap) + 1, len(times)]
    for left, right in zip(cuts[:-1], cuts[1:]):
        ax.plot(times[left:right], values[left:right], color=color, linewidth=0.9,
                marker="." if right - left == 1 else None, label=label if left == 0 else None)


def enabled_mask(times, intervals):
    mask = np.zeros(len(times), dtype=bool)
    for start, end in intervals:
        mask |= (times >= start) & (times < end)
    return mask


def report(samples, events, output, max_gap, enabled_only):
    actual = samples["actual"]
    times = actual[:, 0]
    intervals = list(active_intervals(events, max(data[-1, 0] for data in samples.values() if len(data))))
    if enabled_only and not intervals:
        raise ValueError("no hardware-enabled interval in the recording")
    valid = enabled_mask(times, intervals) if enabled_only else np.ones(len(times), dtype=bool)
    origin = intervals[0][0] if enabled_only else 0.0

    comparisons = {}
    for stream in ("target", "reference"):
        if len(samples[stream]):
            err = actual[:, 1:] - interpolate(samples[stream], times, max_gap)
            err[~valid] = np.nan
            comparisons[stream] = err
    if not np.isfinite(comparisons["target"]).any():
        raise ValueError("no comparable target/actual samples in the selected time range")

    output.mkdir(parents=True, exist_ok=True)
    metrics = []
    fig, axes = plt.subplots(len(JOINTS), 2, figsize=(14, 12), sharex=True)
    axes[0, 0].set_title("Joint position")
    axes[0, 1].set_title("Tracking error (actual minus target/reference)")
    for i, joint in enumerate(JOINTS):
        position_ax, error_ax = axes[i]
        for stream, data in samples.items():
            if len(data):
                positions = data[:, i + 1]
                if enabled_only:
                    positions = np.where(enabled_mask(data[:, 0], intervals), positions, np.nan)
                draw_line(position_ax, data[:, 0] - origin, positions, max_gap,
                          label=STREAMS[stream], color=COLORS[stream])
        for stream, error in comparisons.items():
            value = error[:, i]
            draw_line(error_ax, times - origin, value, max_gap,
                      label=f"Actual - {STREAMS[stream]}", color=COLORS[stream])
            finite = value[np.isfinite(value)]
            if len(finite):
                mae = np.mean(np.abs(finite))
                rmse = np.sqrt(np.mean(finite ** 2))
                peak = np.max(np.abs(finite))
                metrics.append((joint, f"actual_minus_{stream}", len(finite), mae, rmse, peak))
                if stream == "target":
                    error_ax.text(0.99, 0.93, f"Target RMSE {rmse:.4f} rad",
                                  transform=error_ax.transAxes, ha="right", va="top", fontsize=8)
            else:
                metrics.append((joint, f"actual_minus_{stream}", 0, "", "", ""))
        position_ax.set_ylabel(f"{joint} [rad]")
        error_ax.set_ylabel("rad")
        error_ax.axhline(0, color="0.6", linewidth=0.5)
        for ax in (position_ax, error_ax):
            ax.grid(alpha=0.25)
            for start, end in intervals:
                ax.axvspan(start - origin, end - origin, color="0.8", alpha=0.25, zorder=0)
    if enabled_only:
        axes[-1, 0].set_xlim(0.0, intervals[-1][1] - origin)
    axes[0, 0].legend(loc="upper left", fontsize=8)
    axes[0, 1].legend(loc="upper left", fontsize=8)
    for ax in axes[-1]:
        ax.set_xlabel("Time since first enable [s]" if enabled_only else "Recorder elapsed time [s]")
    fig.tight_layout()
    try:
        fig.savefig(output / "tracking_comparison.png", dpi=160)
    finally:
        plt.close(fig)
    with (output / "tracking_metrics.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("joint", "comparison", "n", "mae_rad", "rmse_rad", "max_abs_rad"))
        writer.writerows(metrics)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="session directory or tracking.csv")
    parser.add_argument("--output-dir", type=Path, help="report directory (default: session)")
    parser.add_argument("--max-gap", type=float, default=0.10, help="largest time gap to interpolate [s]")
    parser.add_argument(
        "--enabled-only", action="store_true", help="plot and score only hardware-enabled intervals")
    args = parser.parse_args()
    if not np.isfinite(args.max_gap) or args.max_gap <= 0.0:
        parser.error("--max-gap must be finite and positive")
    log = args.recording / "tracking.csv" if args.recording.is_dir() else args.recording
    output = args.output_dir or log.parent
    try:
        samples, events = read_log(log)
        report(samples, events, output, args.max_gap, args.enabled_only)
    except (ValueError, OSError) as error:
        print(f"Tracking report failed: {error}", file=sys.stderr)
        return 1
    print(f"Saved {output / 'tracking_comparison.png'} and {output / 'tracking_metrics.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
