#!/usr/bin/env python3
"""Decode RealMan joint position/speed fields from a passive IPv4 UDP capture."""

import argparse
import csv
from decimal import Decimal
import ipaddress
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys

import numpy as np


def packets(capture):
    command = ["tcpdump", "-tt", "-nn", "-x", "-r", str(capture), "ip and udp"]
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    stamp, payload = None, bytearray()
    for line in result.stdout.splitlines():
        header = re.match(r"^(\d+\.\d+)\s", line)
        if header:
            if stamp is not None:
                yield stamp, bytes(payload)
            stamp = int(Decimal(header[1]) * 1_000_000_000)
            payload.clear()
        elif stamp is not None and re.match(r"^\s+0x[0-9a-f]+:", line):
            payload.extend(bytes.fromhex(line.split(":", 1)[1]))
    if stamp is not None:
        yield stamp, bytes(payload)


def udp_payload(packet, address, port):
    if len(packet) < 20 or packet[0] >> 4 != 4 or packet[9] != 17:
        return None
    offset = (packet[0] & 15) * 4
    ip_length = struct.unpack_from("!H", packet, 2)[0]
    if (offset < 20 or len(packet) < offset + 8 or packet[12:16] != address
            or struct.unpack_from("!H", packet, 6)[0] & 0x3fff):
        return None
    _, dest, length, _ = struct.unpack_from("!HHHH", packet, offset)
    if dest != port or length < 8 or offset + length > min(len(packet), ip_length):
        return None
    return packet[offset + 8:offset + length]


def joint_array(status, key, dof):
    values = status.get(key)
    if (isinstance(values, list) and len(values) == dof
            and all(type(value) is int for value in values)):
        return values
    return None


def compare_topic(path, stamps, speeds):
    if not path.is_file() or len(stamps) < 2:
        return
    dof = speeds.shape[1]
    rows = []
    with path.open(newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            if int(row["dof"]) == dof:
                rows.append((int(row["recorder_receive_system_ns"]),
                             [float(row[f"speed_sdk_raw_{i}"]) for i in range(1, dof + 1)]))
    if not rows:
        print("ROS speed topic has no comparable samples")
        return

    # Compare raw wire speed to an earlier packet. Topic stamps are host receipt
    # times, so fit one time offset and report the residual for each plausible unit.
    stamps, indices = np.unique(np.asarray(stamps, dtype=np.int64), return_index=True)
    wire_t = (stamps - stamps[0]) / 1e9
    speeds = speeds[indices]
    topic_t = (np.array([row[0] for row in rows], dtype=np.int64) - stamps[0]) / 1e9
    topic_speed = np.asarray([row[1] for row in rows])
    overlap = (topic_t >= 0.04) & (topic_t < wire_t[-1])
    if not overlap.any() or np.max(np.abs(speeds)) == 0:
        print("Speed comparison needs overlapping motion with nonzero wire speed")
        return
    for scale in (0.01, 0.01 / 6.0, 1.0):
        scores = []
        for delay in np.arange(41) / 1000:
            t = topic_t[overlap] - delay
            right = np.searchsorted(wire_t, t)
            left = np.maximum(right - 1, 0)
            good = wire_t[right] - wire_t[left] <= 0.020
            if not good.any():
                continue
            expected = np.column_stack([np.interp(t[good], wire_t, axis) for axis in speeds.T])
            expected *= scale
            measured = topic_speed[overlap][good]
            active = np.abs(expected) > 1e-6
            if not active.any():
                continue
            rms = np.sqrt(np.mean(expected[active] ** 2))
            score = np.sqrt(np.mean((measured[active] - expected[active]) ** 2)) / rms
            scores.append((score, delay))
        if scores:
            score, delay = min(scores)
            print(f"ROS numeric comparison at wire count × {scale:.6g}: relative RMS error {score:.1%}, "
                  f"best host offset {delay * 1000:.0f} ms")


def plot_reference(folder, stamps, speeds, dof, count_to_rad_s, suffix):
    log = folder / "tracking.csv"
    if not log.is_file():
        return
    with log.open(newline="", encoding="utf-8") as file:
        rows = [(int(row["stamp_ns"]), [float(row[f"v{i}"]) for i in range(1, dof + 1)])
                for row in csv.DictReader(file) if row["stream"] == "reference"
                and all(row.get(f"v{i}") for i in range(1, dof + 1))]
    if not rows:
        return
    start, end = rows[0][0], rows[-1][0]
    selected = (stamps >= start) & (stamps <= end)
    if not selected.any():
        print("Capture and OTG reference timestamps do not overlap")
        return
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    times = (stamps[selected] - start) / 1e9
    values = speeds[selected] * count_to_rad_s
    ref_time = np.array([(stamp - start) / 1e9 for stamp, _ in rows])
    reference = np.asarray([speed for _, speed in rows])
    # Break lines across capture gaps rather than drawing motion through absent packets.
    gaps = np.flatnonzero(np.diff(times) > 0.025) + 1
    values[gaps] = np.nan
    fig, axes = plt.subplots(dof, 1, figsize=(11, 10), sharex=True)
    for i, ax in enumerate(axes):
        ax.plot(ref_time, reference[:, i], label="OTG reference", linewidth=1)
        ax.plot(times, values[:, i], label="Controller UDP", linewidth=0.9)
        ax.set_ylabel(f"J{i + 1} [rad/s]")
        ax.grid(alpha=0.25)
    axes[0].legend()
    axes[-1].set_xlabel("Time since first reference [s]")
    fig.tight_layout()
    image = folder / f"udp_wire_speed_comparison{suffix}.png"
    try:
        fig.savefig(image, dpi=150)
    finally:
        plt.close(fig)
    print(f"Saved {image}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="tcpdump pcap recording")
    parser.add_argument("--arm-ip", required=True, type=ipaddress.IPv4Address)
    parser.add_argument("--port", type=int, default=8089)
    parser.add_argument("--dof", type=int, choices=(6, 7), default=6)
    parser.add_argument("--session", type=Path, help="tracking session to compare and save to")
    parser.add_argument("--wire-speed-count-unit", choices=("0.01-deg-s", "0.02-rpm"),
                        default="0.01-deg-s", help="physical speed represented by one wire count")
    args = parser.parse_args()
    folder = args.session or args.capture.parent
    scale = math.pi / 18000 if args.wire_speed_count_unit == "0.01-deg-s" else (0.02 * math.tau / 60)
    suffix = "" if args.wire_speed_count_unit == "0.01-deg-s" else "_002rpm"
    output = folder / f"udp_wire_joint_speed{suffix}.csv"
    count = bad = missing = 0
    stamps, speeds = [], []
    try:
        with output.open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(("capture_system_ns",
                             *(f"position_rad_{i}" for i in range(1, args.dof + 1)),
                             *(f"speed_wire_count_{i}" for i in range(1, args.dof + 1)),
                             *(f"speed_rad_s_{i}" for i in range(1, args.dof + 1))))
            for stamp, packet in packets(args.capture):
                body = udp_payload(packet, args.arm_ip.packed, args.port)
                if body is None:
                    continue
                count += 1
                try:
                    message = json.loads(body.rstrip(b"\x00\r\n"))
                    status = message["joint_status"]
                    position = joint_array(status, "joint_position", args.dof)
                    speed = joint_array(status, "joint_speed", args.dof)
                except (ValueError, KeyError, TypeError, AttributeError) as error:
                    bad += 1
                    if bad == 1:
                        print(f"First invalid state packet: {error}", file=sys.stderr)
                    continue
                if position is None or speed is None:
                    missing += 1
                    continue
                # Position uses 0.001 degrees in the wire JSON.
                writer.writerow((stamp, *(math.radians(v / 1000) for v in position),
                                 *speed, *(v * scale for v in speed)))
                stamps.append(stamp)
                speeds.append(speed)
        print(f"UDP packets: {count}, invalid state JSON: {bad}, missing joint arrays: {missing}, "
              f"valid position/speed: {len(stamps)}")
        if not stamps:
            print("No usable joint speed in this capture", file=sys.stderr)
            return 1
        print(f"Saved {output} using {args.wire_speed_count_unit} per count")
        stamp_array = np.asarray(stamps, dtype=np.int64)
        speed_array = np.asarray(speeds)
        compare_topic(folder / "udp_joint_speed_topic.csv", stamp_array, speed_array)
        plot_reference(folder, stamp_array, speed_array, args.dof, scale, suffix)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        detail = getattr(error, "stderr", None) or error
        print(f"UDP speed report failed: {detail}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
