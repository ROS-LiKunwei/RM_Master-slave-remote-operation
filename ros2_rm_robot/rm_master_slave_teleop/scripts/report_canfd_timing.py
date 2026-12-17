#!/usr/bin/env python3
"""Summarize same-host CANFD timing from a tracking recorder session."""

import argparse
from bisect import bisect_right
from collections import Counter
import csv
from pathlib import Path
import sys

import numpy as np


def read_rows(session, name, sort_key):
    path = session / f"{name}.csv"
    with path.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    return sorted(rows, key=lambda row: int(row[sort_key]))


def intervals(rows, field):
    times = [int(row[field]) for row in rows]
    return [second - first for first, second in zip(times, times[1:])]


def sequence_gaps(rows):
    sequence = sorted({int(row["sequence"]) for row in rows})
    return sum(second - first - 1 for first, second in zip(sequence, sequence[1:]))


def matches(bridge, sdk):
    # RMW source timestamps may be unavailable. Only accept a unique DDS timestamp
    # inside the system-clock bracket of a bridge publish call.
    starts = [int(row["publish_begin_system_ns"]) for row in bridge]
    candidates = []
    for row in sdk:
        source = int(row["dds_source_system_ns"])
        callback = int(row["callback_steady_ns"])
        index = bisect_right(starts, source) - 1
        if (index < 0 or source <= 0 or source > int(bridge[index]["publish_end_system_ns"])
                or (index and source <= int(bridge[index - 1]["publish_end_system_ns"]))
                or callback < int(bridge[index]["publish_begin_steady_ns"])):
            index = None
        candidates.append(index)
    counts = Counter(index for index in candidates if index is not None)
    return [bridge[index] if index is not None and counts[index] == 1 else None
            for index in candidates]


def report(session):
    bridge = read_rows(session, "canfd_publish_timing", "publish_begin_system_ns")
    sdk = read_rows(session, "canfd_sdk_timing", "sdk_begin_steady_ns")
    udp = read_rows(session, "udp_joint_timing", "callback_steady_ns")
    if not (bridge or sdk or udp):
        raise ValueError("no timing samples recorded")

    # Show UDP timing during the command run when available. The raw CSV retains
    # all UDP samples, including those collected while hardware was locked.
    if sdk:
        start = int(sdk[0]["callback_steady_ns"])
        end = int(sdk[-1]["sdk_end_steady_ns"])
        udp = [row for row in udp if start <= int(row["callback_steady_ns"]) <= end]

    bridge_delays, callback_delays, sdk_durations, dds_delays = [], [], [], []
    pairs = matches(bridge, sdk)
    with (session / "canfd_command_latency.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("t_s", "sdk_sequence", "bridge_sequence", "sdk_result", "follow",
                         "trajectory_mode", "radio", "bridge_to_driver_callback_ms",
                         "driver_callback_to_sdk_ms", "sdk_call_ms", "dds_source_to_receive_ms"))
        for row, command in zip(sdk, pairs):
            callback = int(row["callback_steady_ns"])
            sdk_begin = int(row["sdk_begin_steady_ns"])
            sdk_end = int(row["sdk_end_steady_ns"])
            callback_delays.append(sdk_begin - callback)
            sdk_durations.append(sdk_end - sdk_begin)
            dds_source = int(row["dds_source_system_ns"])
            dds_receive = int(row["dds_received_system_ns"])
            bridge_delay, dds_delay = "", ""
            if command is not None:
                bridge_ns = callback - int(command["publish_begin_steady_ns"])
                bridge_delays.append(bridge_ns)
                bridge_delay = bridge_ns / 1e6
            if 0 < dds_source <= dds_receive:
                dds_delays.append(dds_receive - dds_source)
                dds_delay = dds_delays[-1] / 1e6
            writer.writerow((row["t_s"], row["sequence"], command["sequence"] if command else "",
                             row["sdk_result"], row["follow"], row["trajectory_mode"], row["radio"],
                             bridge_delay, callback_delays[-1] / 1e6, sdk_durations[-1] / 1e6,
                             dds_delay))

    bridge_steady = sorted(bridge, key=lambda row: int(row["publish_begin_steady_ns"]))
    measurements = (
        ("bridge_publish_interval", intervals(bridge_steady, "publish_begin_steady_ns")),
        ("bridge_publish_call", [int(row["publish_end_steady_ns"]) -
                                 int(row["publish_begin_steady_ns"]) for row in bridge]),
        ("bridge_to_driver_callback", bridge_delays),
        ("dds_source_to_receive", dds_delays),
        ("driver_callback_to_sdk", callback_delays),
        ("sdk_call_duration", sdk_durations),
        ("sdk_call_interval", intervals(sdk, "sdk_begin_steady_ns")),
        ("udp_callback_interval", intervals(udp, "callback_steady_ns")),
        ("udp_callback_to_timing_publish", [int(row["publish_steady_ns"]) -
                                           int(row["callback_steady_ns"]) for row in udp]),
    )
    with (session / "canfd_timing_summary.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("metric", "samples", "p50_ms", "p95_ms", "p99_ms", "max_ms",
                         "intervals_over_10_ms"))
        for name, times in measurements:
            values = np.asarray([value for value in times if value >= 0], dtype=float) / 1e6
            stats = np.quantile(values, (0.5, 0.95, 0.99, 1)) if len(values) else ("",) * 4
            outliers = int(np.count_nonzero(values > 10)) if name.endswith("_interval") else ""
            writer.writerow((name, len(values), *stats, outliers))

    matched = sum(row is not None for row in pairs)
    errors = sum(int(row["sdk_result"]) != 0 for row in sdk)
    udp_errors = sum(int(row["sdk_parse_result"]) != 0 for row in udp)
    with (session / "canfd_timing_coverage.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerows((
            ("metric", "count"), ("bridge_samples", len(bridge)), ("sdk_samples", len(sdk)),
            ("udp_samples_analyzed", len(udp)), ("matched", matched),
            ("unmatched_bridge", len(bridge) - matched), ("unmatched_sdk", len(sdk) - matched),
            ("bridge_sequence_gaps", sequence_gaps(bridge)), ("sdk_sequence_gaps", sequence_gaps(sdk)),
            ("udp_sequence_gaps", sequence_gaps(udp)), ("sdk_nonzero_returns", errors),
            ("udp_parse_errors", udp_errors),
        ))
    print(f"Matched {matched}/{len(sdk)} driver callbacks to {len(bridge)} bridge publications")
    print(f"Analyzed {len(udp)} UDP callbacks, {errors} nonzero SDK returns, {udp_errors} UDP parse errors")
    print(f"Saved CANFD timing reports in {session}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="recording directory or tracking.csv")
    args = parser.parse_args()
    try:
        report(args.session.parent if args.session.is_file() else args.session)
    except (OSError, ValueError, KeyError) as error:
        print(f"CANFD timing report failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
