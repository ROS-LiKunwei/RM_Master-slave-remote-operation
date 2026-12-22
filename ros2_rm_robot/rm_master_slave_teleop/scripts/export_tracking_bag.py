#!/usr/bin/python3
"""Read a ROS 2 bag and export the CSVs consumed by the tracking reports."""

import argparse
from collections import Counter
import csv
from contextlib import ExitStack
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message

from record_tracking import JOINTS, KINEMATIC_COLUMNS


TRACKING = {
    "/rm_teleop/master/target": "target",
    "/joint_states": "actual",
    "/rm_teleop/canfd_reference_state": "reference",
    "/rm_teleop/hardware_enabled": "enabled",
}
TIMING = {
    "/rm_teleop/canfd_publish_timing": ("canfd_publish_timing", ()),
    "/rm_driver/canfd_sdk_timing": ("canfd_sdk_timing", ()),
    "/rm_driver/udp_joint_timing": (
        "udp_joint_timing", ("position_rad", "joint_speed_sdk_raw")
    ),
}


def joint_row(message, stream, t_s):
    kinematics = ("",) * len(KINEMATIC_COLUMNS)
    if stream == "reference":
        if len(message.points) != 1:
            return None
        point = message.points[0]
        names, positions = message.joint_names, point.positions
        if not len(names) == len(point.velocities) == len(point.accelerations):
            return None
        indices = {name: index for index, name in enumerate(names)}
        if not all(name in indices for name in JOINTS):
            return None
        duration = point.time_from_start
        kinematics = (
            duration.sec + duration.nanosec * 1e-9,
            *(point.velocities[indices[name]] for name in JOINTS),
            *(point.accelerations[indices[name]] for name in JOINTS),
        )
    else:
        names, positions = message.name, message.position
    by_name = dict(zip(names, positions))
    if len(names) != len(positions) or len(by_name) != len(names):
        return None
    if not all(name in by_name and math.isfinite(by_name[name]) for name in JOINTS):
        return None
    stamp = message.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    return (stream, t_s, stamp_ns, *(by_name[name] for name in JOINTS), "", *kinematics)


def export(bag, output):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="sqlite3"), ConverterOptions("cdr", "cdr"))
    topics = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {topic for topic, stream in TRACKING.items() if stream != "reference"}
    if missing := required - topics.keys():
        raise ValueError(f"missing recorded topics: {', '.join(sorted(missing))}")
    selected = topics.keys() & (TRACKING.keys() | TIMING.keys())
    reader.set_filter(StorageFilter(topics=sorted(selected)))
    types = {name: get_message(topics[name]) for name in selected}
    counts, rejected = Counter(), Counter()
    seen_at = {}
    start = None

    with ExitStack() as stack:
        output.mkdir(parents=True, exist_ok=True)
        tracking = csv.writer(stack.enter_context(
            (output / "tracking.csv").open("x", encoding="utf-8", newline="")
        ))
        tracking.writerow(("stream", "t_s", "stamp_ns", *JOINTS, "enabled", *KINEMATIC_COLUMNS))
        timing = {}
        for topic, (name, arrays) in TIMING.items():
            writer = csv.writer(stack.enter_context(
                (output / f"{name}.csv").open("x", encoding="utf-8", newline="")
            ))
            fields = (
                tuple(field for field in types[topic].get_fields_and_field_types() if field not in arrays)
                if topic in types else ()
            )
            writer.writerow(("t_s", *fields, *(f"{field}_{i}" for field in arrays for i in range(1, 8))))
            timing[topic] = writer, fields, arrays

        while reader.has_next():
            topic, data, received_ns = reader.read_next()
            if start is None:
                start = received_ns
            t_s = f"{(received_ns - start) / 1e9:.9f}"
            message = deserialize_message(data, types[topic])
            if topic in TIMING:
                writer, fields, arrays = timing[topic]
                writer.writerow((
                    t_s, *(getattr(message, key) for key in fields),
                    *(value for key in arrays for value in getattr(message, key)),
                ))
            else:
                stream = TRACKING[topic]
                if stream == "enabled":
                    tracking.writerow((stream, t_s, "", *("",) * len(JOINTS),
                                       int(message.data), *("",) * len(KINEMATIC_COLUMNS)))
                else:
                    row = joint_row(message, stream, t_s)
                    if row is None or received_ns <= seen_at.get(stream, -1):
                        rejected[stream] += 1
                        continue
                    tracking.writerow(row)
                    seen_at[stream] = received_ns
            counts[topic] += 1
    for topic in (*TRACKING, *TIMING):
        print(f"{counts[topic]:8d}  {topic}")
    if rejected:
        print(f"Skipped invalid or duplicate-time samples: {dict(rejected)}")
    if any(counts[topic] < 2 for topic in required if TRACKING[topic] != "enabled"):
        raise ValueError("need at least two valid master targets and slave feedback samples")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        export(args.bag, args.output)
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Tracking export failed: {error}\n")


if __name__ == "__main__":
    main()
