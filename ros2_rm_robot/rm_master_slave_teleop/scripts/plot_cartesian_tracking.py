#!/usr/bin/python3
"""Compare target, Ruckig reference, and measured TCP paths for a recorded six-axis test."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from plot_tracking import JOINTS, active_intervals, draw_line, enabled_mask, read_log


def vector(element, key, default="0 0 0"):
    return np.fromstring(element.get(key, default) if element is not None else default, sep=" ")


def chain_from_urdf(path, base, tip):
    model = ET.parse(path).getroot()
    by_child = {joint.find("child").get("link"): joint for joint in model.findall("joint")}
    chain = []
    visited = set()
    while tip != base:
        if tip in visited or tip not in by_child:
            raise ValueError(f"URDF does not define a chain from {base} to {tip}")
        visited.add(tip)
        joint = by_child[tip]
        tip = joint.find("parent").get("link")
        transform = np.eye(4)
        origin = joint.find("origin")
        transform[:3, 3] = vector(origin, "xyz")
        transform[:3, :3] = Rotation.from_euler("xyz", vector(origin, "rpy")).as_matrix()
        name = joint.get("name")
        kind = joint.get("type")
        if kind == "fixed":
            chain.append((transform, None, None))
        elif kind in ("revolute", "continuous") and name in JOINTS:
            axis = vector(joint.find("axis"), "xyz", "1 0 0")
            chain.append((transform, JOINTS.index(name), axis / np.linalg.norm(axis)))
        else:
            raise ValueError(f"unsupported joint in TCP chain: {name} ({kind})")
    indices = sorted(index for _, index, _ in chain if index is not None)
    if indices != list(range(len(JOINTS))):
        raise ValueError("TCP chain must contain joint1 through joint6 once each")
    return chain[::-1]


def tcp_positions(chain, joints):
    pose = np.broadcast_to(np.eye(4), (len(joints), 4, 4))
    for origin, index, axis in chain:
        pose = pose @ origin
        if index is not None:
            rotations = Rotation.from_rotvec(joints[:, index, None] * axis).as_matrix()
            pose[:, :3, :3] = pose[:, :3, :3] @ rotations
    return pose[:, :3, 3]


def plot(report, urdf, output, base, tip):
    samples, events = read_log(report / "tracking.csv")
    intervals = list(active_intervals(events, samples["actual"][-1, 0]))
    if len(intervals) != 1:
        raise ValueError("record exactly one enabled interval for the Cartesian test")
    chain = chain_from_urdf(urdf, base, tip)
    start, _ = intervals[0]
    position = {}
    for key in ("target", "reference", "actual"):
        data = samples[key]
        active = data[enabled_mask(data[:, 0], intervals)]
        if len(active) < 2:
            raise ValueError(f"need at least two enabled samples for {key}")
        position[key] = (active[:, 0] - start, tcp_positions(chain, active[:, 1:]))

    origin = position["target"][1][0]
    figure, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True, layout="constrained")
    figure.suptitle(f"Cartesian round trip | {base} → {tip}")
    for i, axis in enumerate(axes):
        for key, label, color, gap in (
            ("target", "Cartesian plan (joint targets)", "#708190", 0.1),
            ("reference", "Ruckig reference", "#e19328", 0.025),
            ("actual", "Measured feedback FK", "#248274", 0.025),
        ):
            times, xyz = position[key]
            draw_line(axis, times, (xyz[:, i] - origin[i]) * 1000, gap, label=label, color=color)
        axis.set_ylabel(f"Δ{'XYZ'[i]} [mm]")
        axis.grid(alpha=0.25)
    axes[0].legend()
    axes[-1].set_xlabel("Time since hardware enable [s]")
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=160)
    plt.close(figure)
    for key, (_, xyz) in position.items():
        relative = (xyz - origin) * 1000
        print(f"{key}: min ΔX {relative[:, 0].min():.3f} mm, "
              f"max transverse deviation {np.linalg.norm(relative[:, 1:], axis=1).max():.3f} mm, "
              f"final TCP offset {np.linalg.norm(relative[-1]):.3f} mm")
    print(f"Saved {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path, help="directory containing exported tracking.csv")
    parser.add_argument("urdf", type=Path, help="expanded URDF used to plan the trajectory")
    parser.add_argument("--base", default="base_link")
    parser.add_argument("--tip", default="link6")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        plot(args.report, args.urdf, args.output or args.report / "cartesian_tracking.png",
             args.base, args.tip)
    except (OSError, ValueError, ET.ParseError) as error:
        parser.exit(1, f"Cartesian report failed: {error}\n")


if __name__ == "__main__":
    main()
