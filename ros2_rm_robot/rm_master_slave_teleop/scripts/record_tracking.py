#!/usr/bin/env python3
"""Record RM65 target, feedback, and OTG reference without publishing ROS messages."""

import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import sys
import tempfile
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


JOINTS = tuple(f"joint{i}" for i in range(1, 7))


class TrackingRecorder(Node):
    def __init__(self):
        super().__init__("rm_tracking_recorder")
        root = Path(self.declare_parameter(
            "output_root", "~/rm_ws_tracking_logs").value).expanduser().resolve()
        root.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.session = Path(tempfile.mkdtemp(prefix=f"{timestamp}_", dir=root))
        self.topics = {
            "target": self.declare_parameter("target_topic", "/rm_teleop/master/target").value,
            "actual": self.declare_parameter("feedback_topic", "/joint_states").value,
            "reference": self.declare_parameter(
                "reference_topic", "/rm_teleop/debug_joint_command").value,
        }
        self.enabled_topic = self.declare_parameter(
            "enabled_topic", "/rm_teleop/hardware_enabled").value
        self.counts = dict.fromkeys((*self.topics, "enabled"), 0)
        self.rejected = dict.fromkeys(self.topics, 0)
        self.start_ns = time.monotonic_ns()
        self.file = (self.session / "tracking.csv").open("x", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        try:
            self.writer.writerow(("stream", "t_s", "stamp_ns", *JOINTS, "enabled"))
            # A read-only, best-effort observer does not request retransmission from control publishers.
            joint_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            for source, topic in self.topics.items():
                self.create_subscription(
                    JointState, topic, lambda msg, stream=source: self.record_joint(stream, msg),
                    joint_qos)
            state_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Bool, self.enabled_topic, self.record_enabled, state_qos)
            self.create_timer(1.0, self.file.flush)
        except BaseException:
            self.file.close()
            raise
        self.get_logger().info(f"Recording to {self.session / 'tracking.csv'}")
        self.get_logger().info(f"Subscribed to {self.topics} and {self.enabled_topic}")

    def relative_time(self):
        return (time.monotonic_ns() - self.start_ns) / 1e9

    def record_joint(self, stream, message):
        received = self.relative_time()
        positions = dict(zip(message.name, message.position))
        if (len(message.name) != len(message.position)
                or len(positions) != len(message.name)
                or any(name not in positions or not math.isfinite(positions[name])
                       for name in JOINTS)):
            self.rejected[stream] += 1
            return
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        self.writer.writerow(
            (stream, f"{received:.9f}", stamp_ns, *(positions[name] for name in JOINTS), ""))
        self.counts[stream] += 1

    def record_enabled(self, message):
        self.writer.writerow(
            ("enabled", f"{self.relative_time():.9f}", "", *("",) * len(JOINTS), int(message.data)))
        self.counts["enabled"] += 1

    def finish(self):
        self.file.close()
        print(f"Saved {self.session / 'tracking.csv'}", flush=True)
        print(f"Samples: {self.counts}; rejected: {self.rejected}", flush=True)
        for stream in ("target", "actual"):
            if not self.counts[stream]:
                print(f"Warning: no {stream} samples received from {self.topics[stream]}",
                      file=sys.stderr)


def main():
    rclpy.init()
    node = None
    try:
        node = TrackingRecorder()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as error:
        print(f"Recording failed: {error}", file=sys.stderr)
        return 1
    finally:
        try:
            if node is not None:
                try:
                    node.finish()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
