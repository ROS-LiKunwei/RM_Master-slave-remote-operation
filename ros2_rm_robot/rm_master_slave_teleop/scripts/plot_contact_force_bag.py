#!/usr/bin/python3
"""Plot force, torque, and bridge events from a ROS 2 SQLite bag."""

import argparse
import math
from pathlib import Path
import sqlite3

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


RAW = "/rm_driver/udp_six_force"
FILTERED = "/rm_contact_force/filtered_wrench"
ENABLED = "/rm_teleop/hardware_enabled"
STOP = "/rm_driver/move_stop_cmd"
STATUS = "/rm_teleop/status"
LOG = "/rosout"


def read_bag(folder):
    topics = {name: [] for name in (RAW, FILTERED, ENABLED, STOP, STATUS, LOG)}
    start = None
    for database in sorted(folder.glob("*.db3")):
        with sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True) as connection:
            first = connection.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0]
            if first is not None:
                start = first if start is None else min(start, first)
            for topic_id, name, type_name in connection.execute("SELECT id, name, type FROM topics"):
                if name not in topics:
                    continue
                message_type = get_message(type_name)
                for timestamp, data in connection.execute(
                    "SELECT timestamp, data FROM messages WHERE topic_id = ?", (topic_id,)
                ):
                    topics[name].append((timestamp, deserialize_message(data, message_type)))
    if start is None or not topics[FILTERED]:
        raise ValueError("Expected a SQLite rosbag directory containing filtered wrench feedback")
    return {
        name: [((stamp - start) * 1e-9, msg) for stamp, msg in sorted(rows, key=lambda row: row[0])]
        for name, rows in topics.items()
    }


def plot_bag(topics, limits, output):
    contact, warning, limit, stop_force, stop_torque = limits
    figure, (force_ax, torque_ax, event_ax) = plt.subplots(
        3, sharex=True, figsize=(12, 8), constrained_layout=True,
        gridspec_kw={"height_ratios": [3, 2, 1]},
    )
    filtered_time, filtered = zip(*topics[FILTERED])
    force = [math.hypot(m.wrench.force.x, m.wrench.force.y, m.wrench.force.z) for m in filtered]
    torque = [math.hypot(m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z) for m in filtered]
    force_ax.plot(filtered_time, force, label="Filtered force")
    torque_ax.plot(filtered_time, torque, label="Filtered torque")
    if topics[RAW]:
        raw_time, raw = zip(*topics[RAW])
        force_ax.plot(raw_time, [math.hypot(m.force_fx, m.force_fy, m.force_fz) for m in raw],
                      color="0.55", alpha=0.55, label="Raw force")
        torque_ax.plot(raw_time, [math.hypot(m.force_mx, m.force_my, m.force_mz) for m in raw],
                       color="0.55", alpha=0.55, label="Raw torque")
    thresholds = [(contact, "Contact confirmation"), (warning, "Warning"),
                  (limit, "Pressure limit"), (stop_force, "Stop force")]
    for threshold, label in thresholds:
        force_ax.axhline(threshold, lw=0.8, ls="--", label=f"{label} ({threshold:g} N)")
    torque_ax.axhline(stop_torque, lw=0.8, ls="--", label=f"Stop torque ({stop_torque:g} N m)")
    force_ax.set_ylabel("Force magnitude (N)")
    torque_ax.set_ylabel("Torque magnitude (N m)")
    for ax in (force_ax, torque_ax):
        ax.legend(loc="upper right", ncol=2, fontsize=8)
        ax.grid(alpha=0.2)

    # Status and stop requests are independent events. Manual disarm also sends a stop request.
    end = max(rows[-1][0] for rows in topics.values() if rows)
    enabled_t = [0.0] + [stamp for stamp, _ in topics[ENABLED]] + [end]
    enabled = [0] + [int(msg.data) for _, msg in topics[ENABLED]]
    if topics[ENABLED]:
        event_ax.step(enabled_t, enabled + [enabled[-1]], where="post", label="Hardware enabled")
    for name, rows in (
        ("Stop request", topics[STOP]),
        ("Contact confirmed", [(t, m) for t, m in topics[LOG] if "CANFD contact confirmed" in m.msg]),
        ("Contact released", [(t, m) for t, m in topics[LOG] if "CANFD contact released" in m.msg]),
        ("Retreat started", [(t, m) for t, m in topics[LOG] if "CANFD contact retreat started" in m.msg]),
        ("Safety trip", [(t, m) for t, m in topics[STATUS] if "SAFETY TRIP" in m.data]),
    ):
        if rows:
            event_ax.scatter([t for t, _ in rows], np.full(len(rows), 0.52), marker="|", s=120, label=name)
    event_ax.set_yticks([0, 1], ["Off", "On"])
    event_ax.set_xlabel("Time from bag start (s)")
    event_ax.set_xlim(0, end)
    if event_ax.get_legend_handles_labels()[0]:
        event_ax.legend(loc="upper right", fontsize=8)
    figure.savefig(output, dpi=150)
    plt.close(figure)
    print(f"Filtered peak force {max(force):.3f} N, peak torque {max(torque):.3f} N m")
    for stamp, msg in topics[STATUS]:
        print(f"{stamp:.3f} s: {msg.data}")
    print(f"Saved {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="directory containing the SQLite rosbag")
    parser.add_argument("--limits", type=float, nargs=5, required=True,
                        metavar=("CONTACT", "WARNING", "LIMIT", "STOP_FORCE", "STOP_TORQUE"))
    args = parser.parse_args()
    plot_bag(read_bag(args.bag), args.limits, args.bag.parent / "contact_force_timeline.png")


if __name__ == "__main__":
    main()
