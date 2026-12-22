#!/usr/bin/python3
"""Plot six-joint position, velocity, acceleration, and jerk from a recorded run."""

import argparse
import csv
from pathlib import Path
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from export_tracking_bag import export
from plot_tracking import (
    active_intervals, draw_line, enabled_mask, estimate_motion, read_log, read_reference_state,
)


def read_udp_speed(path, scale, invert_joints):
    with path.open(newline="", encoding="utf-8") as file:
        rows = [
            [float(row["t_s"]), *(float(row[f"joint_speed_sdk_raw_{i}"]) * scale
                                  for i in range(1, 7))]
            for row in csv.DictReader(file)
            if row["sdk_parse_result"] == "0" and row["dof"] == "6"
            and row["joint_speed_requested"] in ("True", "true", "1")
        ]
    data = np.asarray(rows, dtype=float).reshape(-1, 7)
    if len(data) < 3 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("need increasing, finite six-axis UDP speed samples")
    for joint in invert_joints:
        data[:, joint] *= -1
    return data


def plot_kinematics(report, output, args):
    log = report / "tracking.csv"
    samples, events = read_log(log)
    actual = samples["actual"]
    intervals = list(active_intervals(events, actual[-1, 0]))
    if not intervals:
        raise ValueError("bag has no hardware-enabled interval")
    origin = intervals[0][0]
    start = origin + args.start
    end = intervals[-1][1]
    if args.duration is not None:
        end = min(end, start + args.duration)
    if end <= start:
        raise ValueError("requested time window is outside the enabled interval")

    def selection(times):
        return enabled_mask(times, intervals) & (times >= start) & (times <= end)

    reference = read_reference_state(log)
    if len(reference) < 2 or not selection(reference[:, 0]).any():
        raise ValueError("no Ruckig reference state in the requested window")
    gap = 0.025
    if args.udp_speed_unit:
        scale = np.pi / 180 if args.udp_speed_unit == "deg-s" else 1.0
        speed = read_udp_speed(report / "udp_joint_timing.csv", scale, args.invert_udp_joints)
        fit_time, fits, _, _ = estimate_motion(speed, args.window_ms / 1000, gap)
        feedback = ((speed[:, 0], speed[:, 1:]), (fit_time, fits[0]), (fit_time, fits[1]))
        feedback_labels = ("Controller UDP", "Fit from UDP velocity", "Fit from UDP velocity")
        correction = " | Sign reversed: " + ", ".join(f"J{j}" for j in args.invert_udp_joints) \
            if args.invert_udp_joints else ""
        method = f"UDP speed in {args.udp_speed_unit}{correction}"
    else:
        fit_time, fits, _, _ = estimate_motion(actual, args.window_ms / 1000, gap)
        feedback = tuple((fit_time, value) for value in fits)
        feedback_labels = ("Fit from position",) * 3
        method = "Feedback derivatives from position"

    ref_time = reference[:, 0]
    cycle = np.diff(reference[:, 1])
    consecutive = np.isclose(cycle, args.otg_cycle, rtol=0, atol=2e-9)
    jerk = np.full_like(reference[:, 8:14], np.nan)
    jerk[1:] = np.where(
        consecutive[:, None], np.diff(reference[:, 8:14], axis=0) / args.otg_cycle, np.nan
    )
    ref_motion = ((ref_time, reference[:, 2:8]), (ref_time, reference[:, 8:14]),
                  (ref_time - args.otg_cycle / 2, jerk))
    figure, axes = plt.subplots(6, 4, figsize=(18, 12), sharex=True, layout="constrained")
    figure.suptitle(f"{args.title}\n{method} | Host receive time | {args.window_ms:g} ms local polynomial fit",
                    fontsize=15, fontweight="bold")
    for axis, title in zip(axes[0], ("Position [rad]", "Velocity [rad/s]",
                                    "Acceleration [rad/s²]", "Jerk [rad/s³]")):
        axis.set_title(title, fontweight="bold")

    def line(axis, time, values, label, color, max_gap=gap):
        mask = selection(time)
        draw_line(axis, time[mask] - origin, values[mask], max_gap, label=label, color=color)

    for i, (q_axis, *motion_axes) in enumerate(axes):
        q_axis.set_ylabel(f"J{i+1}")
        for key, label, color, position_gap in (
            ("target", "Master target", "#7c8893", 0.10),
            ("reference", "Ruckig reference", "#237ba6", gap),
            ("actual", "Controller feedback", "#c65e32", gap),
        ):
            data = samples[key]
            line(q_axis, data[:, 0], data[:, i+1], label, color, position_gap)
        for j, axis in enumerate(motion_axes):
            tr, vr = ref_motion[j]
            tf, vf = feedback[j]
            line(axis, tr, vr[:, i], "Ruckig reference", "#237ba6")
            line(axis, tf, vf[:, i], feedback_labels[j], "#c65e32")
        for axis in axes[i]:
            axis.set_xlim(start-origin, end-origin)
            axis.grid(alpha=0.25)
    for axis in axes[0]:
        axis.legend(fontsize=8, loc="best")
    for axis in axes[-1]:
        axis.set_xlabel("Time since first hardware enable [s]")
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=175)
    plt.close(figure)
    print(f"Saved {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="SQLite rosbag directory or exported report directory")
    parser.add_argument("--output", type=Path, default=Path("joint_kinematics.png"))
    parser.add_argument("--title", default="RML63 III | Six-joint kinematics")
    parser.add_argument("--start", type=float, default=0.0, help="seconds from first enable")
    parser.add_argument("--duration", type=float, help="plot window length in seconds")
    parser.add_argument("--window-ms", type=float, default=110.0)
    parser.add_argument("--otg-cycle", type=float, default=0.005)
    parser.add_argument("--udp-speed-unit", choices=("deg-s", "rad-s"),
                        help="unit verified for the SDK speeds in this recording")
    parser.add_argument("--invert-udp-joints", type=int, nargs="+", choices=range(1, 7), default=[])
    args = parser.parse_args()
    positive = [args.window_ms, args.otg_cycle]
    if args.duration is not None:
        positive.append(args.duration)
    if not all(np.isfinite(value) and value > 0 for value in positive):
        parser.error("duration, window, and OTG cycle must be finite and positive")
    if not np.isfinite(args.start) or args.start < 0:
        parser.error("start must be finite and nonnegative")
    if args.invert_udp_joints and not args.udp_speed_unit:
        parser.error("--invert-udp-joints requires --udp-speed-unit")
    if len(set(args.invert_udp_joints)) != len(args.invert_udp_joints):
        parser.error("list each inverted joint once")
    try:
        if (args.input / "tracking.csv").is_file():
            plot_kinematics(args.input, args.output, args)
        else:
            with TemporaryDirectory(prefix="rm-kinematics-") as directory:
                report = Path(directory)
                export(args.input, report)
                plot_kinematics(report, args.output, args)
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        parser.exit(1, f"Kinematics plot failed: {error}\n")


if __name__ == "__main__":
    main()
