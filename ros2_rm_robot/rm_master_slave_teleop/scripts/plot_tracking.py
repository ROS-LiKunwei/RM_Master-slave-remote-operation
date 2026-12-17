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


def read_reference_state(log):
    rows = []
    with log.open(newline="", encoding="utf-8") as source:
        for row in csv.DictReader(source):
            if row["stream"] != "reference" or not row.get("otg_time_s"):
                continue
            values = [float(row[key]) for key in
                      ("t_s", "otg_time_s", *(f"v{i}" for i in range(1, 7)),
                       *(f"a{i}" for i in range(1, 7)))]
            if not np.isfinite(values).all():
                raise ValueError("non-finite OTG reference state")
            rows.append(values)
    return np.asarray(rows, dtype=float).reshape(-1, 14)


def estimate_motion(actual, window_s, max_gap):
    # Evaluate derivatives at the center of a cubic least-squares window.
    # A uniform grid suppresses receive jitter and leaves gaps without estimates.
    dt = float(np.median(np.diff(actual[:, 0])))
    half = max(2, round(window_s / (2 * dt)))
    times = np.arange(actual[0, 0], actual[-1, 0], dt)
    width = 2 * half + 1
    if len(times) < width:
        raise ValueError("feedback interval is too short for derivative estimation")
    position = interpolate(actual, times, max_gap)
    offsets = np.arange(-half, half + 1) / half
    design = np.polynomial.polynomial.polyvander(offsets, 3)
    factors = np.array([1, 2, 6]) / (half * dt) ** np.arange(1, 4)
    weights = np.linalg.pinv(design)[1:] * factors[:, None]
    windows = np.lib.stride_tricks.sliding_window_view(position, width, axis=0)
    derivatives = (windows @ weights.T).transpose(2, 0, 1)
    return times[half:-half], derivatives, width, dt


def settling_time(times, within, segment_start):
    if len(times) < 2 or not within[-1]:
        return ""
    bad = np.flatnonzero(~within)
    first = bad[-1] + 1 if len(bad) else 0
    if times[-1] - times[first] < 0.15:
        return ""
    return times[first] - segment_start


def validation_report(log, samples, events, output, window_s, cycle_s):
    recorded_end = min(samples[stream][-1, 0] for stream in STREAMS if len(samples[stream]))
    active = list(active_intervals(events, recorded_end))
    if len(active) != 1:
        raise ValueError("validation requires one hardware-enabled interval per recording")
    start, end = active[0]
    end = min(end, recorded_end)
    if len(samples["reference"]) < 2:
        raise ValueError("validation requires OTG reference recording")
    target = samples["target"]
    changes = np.flatnonzero(np.max(np.abs(np.diff(target[:, 1:], axis=0)), axis=1) > 1e-5) + 1
    changes = changes[(target[changes, 0] >= start) & (target[changes, 0] < end)]
    if len(changes) != 3:
        raise ValueError(f"expected three waypoint changes in the enabled interval, got {len(changes)}")
    origin = target[changes[0], 0]
    if end - target[changes[-1], 0] < 2.3:
        raise ValueError("final hold is incomplete")
    end = min(end, target[changes[-1], 0] + 2.5)
    bounds = [*target[changes, 0], end]

    reference = read_reference_state(log)
    reference = reference[(reference[:, 0] >= start) & (reference[:, 0] < end)]
    if len(reference) < 2:
        raise ValueError("record with record_reference_state:=true for exact reference velocity and acceleration")
    ref_q = samples["reference"]
    actual = samples["actual"]
    actual = actual[(actual[:, 0] >= start) & (actual[:, 0] < end)]
    if len(actual) < 2:
        raise ValueError("insufficient feedback in the enabled interval")
    actual_t = actual[:, 0]
    gap = 0.025
    ref_at_actual = interpolate(ref_q, actual_t, gap)
    actual_deriv_t, actual_deriv, width, dt = estimate_motion(actual, window_s, gap)
    ref_jerk = np.full_like(reference[:, 8:14], np.nan)
    ref_steps = np.diff(reference[:, 1])
    consecutive = np.isclose(ref_steps, cycle_s, rtol=0, atol=2e-9)
    ref_jerk[1:] = np.where(consecutive[:, None], np.diff(reference[:, 8:14], axis=0) / cycle_s, np.nan)
    if not consecutive.any():
        raise ValueError("no consecutive OTG samples at --otg-cycle; check the configured control rate")
    ref_deriv = (reference[:, 2:8], reference[:, 8:14], ref_jerk)
    ref_jerk_t = reference[:, 0] - cycle_s / 2
    ref_deriv_t = (reference[:, 0], reference[:, 0], ref_jerk_t)

    def peak(values):
        finite = np.abs(values[np.isfinite(values)])
        return np.max(finite) if len(finite) else ""

    rows = []
    synchronization = []
    for segment, (left, right, index) in enumerate(zip(bounds, bounds[1:], changes), start=1):
        goal = target[index, 1:]
        in_segment = (actual_t >= left) & (actual_t < right)
        actual_kin = (actual_deriv_t >= left) & (actual_deriv_t < right)
        ref_pos = (ref_q[:, 0] >= left) & (ref_q[:, 0] < right)
        settle_ref, settle_actual = [], []
        for i, joint in enumerate(JOINTS):
            q_error = actual[in_segment, i + 1] - goal[i]
            ref_error = actual[in_segment, i + 1] - ref_at_actual[in_segment, i]
            valid_ref_error = ref_error[np.isfinite(ref_error)]
            reference_arrival = settling_time(
                ref_q[ref_pos, 0], np.abs(ref_q[ref_pos, i + 1] - goal[i]) <= 0.001, left)
            actual_arrival = settling_time(
                actual_t[in_segment], np.abs(q_error) <= 0.01, left)
            settle_ref.append(reference_arrival)
            settle_actual.append(actual_arrival)
            rows.append((segment, joint, goal[i], len(q_error), len(valid_ref_error),
                         np.sqrt(np.mean(q_error ** 2)) if len(q_error) else "", peak(q_error),
                         np.sqrt(np.mean(valid_ref_error ** 2)) if len(valid_ref_error) else "",
                         peak(ref_error), reference_arrival, actual_arrival,
                         *(peak(data[(t >= left) & (t < right), i])
                           for t, data in zip(ref_deriv_t, ref_deriv)),
                         *(peak(data[actual_kin, i]) for data in actual_deriv)))
        spreads = tuple(max(times) - min(times) if "" not in times else ""
                        for times in (settle_ref, settle_actual))
        synchronization.append((segment, *spreads))

    for filename, header, entries in (
        ("validation_metrics.csv",
         ("segment", "joint", "target_rad", "actual_n", "aligned_n", "actual_target_rmse_rad",
          "actual_target_peak_rad", "actual_reference_rmse_rad", "actual_reference_peak_rad",
          "reference_settle_s", "actual_settle_s", "reference_v_peak_rad_s",
          "reference_a_peak_rad_s2", "reference_jerk_peak_rad_s3", "actual_v_est_peak_rad_s",
          "actual_a_est_peak_rad_s2", "actual_jerk_est_peak_rad_s3"), rows),
        ("validation_sync.csv", ("segment", "reference_arrival_spread_s", "actual_arrival_spread_s"),
         synchronization),
    ):
        with (output / filename).open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(header)
            writer.writerows(entries)

    with (output / "validation_kinematics.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("stream", "time_from_first_waypoint_s", "quantity", *JOINTS))
        for quantity, ref_t, ref_values, actual_values in zip(
            ("velocity_rad_s", "acceleration_rad_s2", "jerk_rad_s3"),
            ref_deriv_t, ref_deriv, actual_deriv,
        ):
            for stream, times, values in (("reference", ref_t, ref_values),
                                          ("feedback_estimate", actual_deriv_t, actual_values)):
                for t, row in zip(times, values):
                    if origin <= t < end:
                        writer.writerow((stream, t - origin, quantity,
                                         *(value if np.isfinite(value) else "" for value in row)))

    fig, axes = plt.subplots(6, 4, figsize=(17, 12), sharex=True)
    for ax, title in zip(axes[0], ("Position [rad]", "Velocity [rad/s]",
                                    "Acceleration [rad/s²]", "Jerk [rad/s³]")):
        ax.set_title(title)
    for i, (position_ax, *motion_axes) in enumerate(axes):
        position_ax.set_ylabel(JOINTS[i])
        position_ax.step(np.r_[target[changes, 0], end] - origin, np.r_[target[changes, i + 1],
                         target[changes[-1], i + 1]], where="post", color="C0", label="Target")
        draw_line(position_ax, actual_t - origin, actual[:, i + 1], gap, label="Feedback", color="C1")
        draw_line(position_ax, ref_q[:, 0] - origin, ref_q[:, i + 1], gap, label="Reference", color="C2")
        for j, ax in enumerate(motion_axes):
            draw_line(ax, ref_deriv_t[j] - origin, ref_deriv[j][:, i], gap,
                      label="Reference (cycle average)" if j == 2 else "Reference", color="C2")
            draw_line(ax, actual_deriv_t - origin, actual_deriv[j, :, i], gap,
                      label=f"Feedback estimate ({(width - 1) * dt * 1000:.0f} ms window)", color="C1")
        for ax in axes[i]:
            ax.set_xlim(0, end - origin)
            ax.grid(alpha=0.25)
            for boundary in bounds[1:-1]:
                ax.axvline(boundary - origin, color="0.7", linewidth=0.8)
    for ax in axes[0]:
        ax.legend(fontsize=7)
    for ax in axes[-1]:
        ax.set_xlabel("Time since first waypoint [s]")
    fig.tight_layout()
    try:
        fig.savefig(output / "validation_kinematics.png", dpi=150)
    finally:
        plt.close(fig)
    print(f"Validation report: {output} ({width} feedback samples per fit; "
          f"{np.count_nonzero(~consecutive)} non-consecutive reference pairs)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="session directory or tracking.csv")
    parser.add_argument("--output-dir", type=Path, help="report directory (default: session)")
    parser.add_argument("--max-gap", type=float, default=0.10, help="largest time gap to interpolate [s]")
    parser.add_argument(
        "--enabled-only", action="store_true", help="plot and score only hardware-enabled intervals")
    parser.add_argument("--validation", action="store_true", help="report the three six-axis validation moves")
    parser.add_argument("--feedback-window", type=float, default=0.11, help="feedback derivative window [s]")
    parser.add_argument("--otg-cycle", type=float, default=0.005, help="nominal OTG period [s]")
    args = parser.parse_args()
    for name in ("max_gap", "feedback_window", "otg_cycle"):
        value = getattr(args, name)
        if not np.isfinite(value) or value <= 0.0:
            parser.error(f"--{name.replace('_', '-')} must be finite and positive")
    log = args.recording / "tracking.csv" if args.recording.is_dir() else args.recording
    output = args.output_dir or log.parent
    try:
        samples, events = read_log(log)
        report(samples, events, output, args.max_gap, args.enabled_only or args.validation)
        if args.validation:
            validation_report(log, samples, events, output, args.feedback_window, args.otg_cycle)
    except (ValueError, OSError) as error:
        print(f"Tracking report failed: {error}", file=sys.stderr)
        return 1
    print(f"Saved {output / 'tracking_comparison.png'} and {output / 'tracking_metrics.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
