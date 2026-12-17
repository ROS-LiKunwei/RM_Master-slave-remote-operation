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
from trajectory_msgs.msg import JointTrajectory


JOINTS = tuple(f"joint{i}" for i in range(1, 7))
KINEMATIC_COLUMNS = ("otg_time_s", *(f"v{i}" for i in range(1, 7)),
                     *(f"a{i}" for i in range(1, 7)))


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
        full_reference = self.declare_parameter("record_reference_state", False).value
        if full_reference:
            self.topics["reference"] = "/rm_teleop/canfd_reference_state"
        self.counts = dict.fromkeys((*self.topics, "enabled"), 0)
        self.rejected = dict.fromkeys(self.topics, 0)
        self.start_ns = time.monotonic_ns()
        self.file = (self.session / "tracking.csv").open("x", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.timing_files = {}
        self.timing_counts = {}
        try:
            self.writer.writerow(("stream", "t_s", "stamp_ns", *JOINTS, "enabled", *KINEMATIC_COLUMNS))
            # A read-only, best-effort observer does not request retransmission from control publishers.
            joint_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            for source, topic in self.topics.items():
                if source == "reference" and full_reference:
                    self.create_subscription(JointTrajectory, topic, self.record_reference, joint_qos)
                else:
                    self.create_subscription(
                        JointState, topic, lambda msg, stream=source: self.record_joint(stream, msg),
                        joint_qos)
            state_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Bool, self.enabled_topic, self.record_enabled, state_qos)
            if self.declare_parameter("record_canfd_timing", False).value:
                self.subscribe_timing(joint_qos)
            self.create_timer(1.0, self.flush)
        except BaseException:
            self.file.close()
            for file in self.timing_files.values():
                file.close()
            raise
        self.get_logger().info(f"Recording to {self.session / 'tracking.csv'}")
        self.get_logger().info(f"Subscribed to {self.topics} and {self.enabled_topic}")

    def relative_time(self):
        return (time.monotonic_ns() - self.start_ns) / 1e9

    def subscribe_timing(self, qos):
        from rm_ros_interfaces.msg import CanfdPublishTiming, CanfdSdkTiming, Jointspeed, UdpJointTiming

        for stream, topic, message_type, arrays in (
            ("canfd_publish_timing", "/rm_teleop/canfd_publish_timing", CanfdPublishTiming, ()),
            ("canfd_sdk_timing", "/rm_driver/canfd_sdk_timing", CanfdSdkTiming, ()),
            ("udp_joint_timing", "/rm_driver/udp_joint_timing", UdpJointTiming,
             ("position_rad", "joint_speed_sdk_raw")),
        ):
            fields = tuple(name for name in message_type.get_fields_and_field_types()
                           if name not in arrays)
            file = (self.session / f"{stream}.csv").open("x", newline="", encoding="utf-8")
            self.timing_files[stream] = file
            self.timing_counts[stream] = 0
            writer = csv.writer(file)
            writer.writerow(("t_s", "recorder_receive_steady_ns", *fields,
                             *(f"{field}_{i}" for field in arrays for i in range(1, 8))))
            self.create_subscription(
                message_type, topic,
                lambda msg, name=stream, output=writer, keys=fields, vectors=arrays:
                    self.record_timing(msg, name, output, keys, vectors),
                qos)
        name = "udp_joint_speed_topic"
        file = (self.session / f"{name}.csv").open("x", newline="", encoding="utf-8")
        self.timing_files[name] = file
        self.timing_counts[name] = 0
        writer = csv.writer(file)
        writer.writerow(("t_s", "recorder_receive_steady_ns", "recorder_receive_system_ns",
                         "dof", *(f"speed_sdk_raw_{i}" for i in range(1, 8))))
        self.create_subscription(
            Jointspeed, "/rm_driver/udp_joint_speed",
            lambda message: self.record_speed_topic(message, writer), qos)

    def record_speed_topic(self, message, writer):
        received = time.monotonic_ns()
        system_ns = time.time_ns()
        speed = message.joint_speed
        if len(speed) not in (6, 7) or not all(math.isfinite(v) for v in speed):
            return
        writer.writerow((f"{(received - self.start_ns) / 1e9:.9f}", received, system_ns,
                         len(speed), *speed, *("",) * (7 - len(speed))))
        self.timing_counts["udp_joint_speed_topic"] += 1

    def record_timing(self, message, stream, writer, fields, arrays):
        received = time.monotonic_ns()
        t_s = (received - self.start_ns) / 1e9
        writer.writerow((f"{t_s:.9f}", received, *(getattr(message, key) for key in fields),
                         *(value for key in arrays for value in getattr(message, key))))
        self.timing_counts[stream] += 1

    def flush(self):
        self.file.flush()
        for file in self.timing_files.values():
            file.flush()

    def record_joint(self, stream, message):
        self.record_sample(stream, message.header.stamp, message.name, message.position)

    def record_reference(self, message):
        if len(message.points) != 1:
            self.rejected["reference"] += 1
            return
        point = message.points[0]
        names = message.joint_names
        if len(names) != len(point.velocities) or len(names) != len(point.accelerations):
            self.rejected["reference"] += 1
            return
        if not set(JOINTS).issubset(names):
            self.rejected["reference"] += 1
            return
        indices = [names.index(name) for name in JOINTS]
        duration = point.time_from_start
        kinematics = (duration.sec + duration.nanosec * 1e-9,
                      *(point.velocities[i] for i in indices),
                      *(point.accelerations[i] for i in indices))
        self.record_sample("reference", message.header.stamp, names, point.positions, kinematics)

    def record_sample(self, stream, stamp, names, values, kinematics=("",) * len(KINEMATIC_COLUMNS)):
        received = self.relative_time()
        positions = dict(zip(names, values))
        if (len(names) != len(values)
                or len(positions) != len(names)
                or any(name not in positions or not math.isfinite(positions[name])
                       for name in JOINTS)):
            self.rejected[stream] += 1
            return
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        self.writer.writerow(
            (stream, f"{received:.9f}", stamp_ns, *(positions[name] for name in JOINTS), "", *kinematics))
        self.counts[stream] += 1

    def record_enabled(self, message):
        self.writer.writerow(
            ("enabled", f"{self.relative_time():.9f}", "", *("",) * len(JOINTS), int(message.data),
             *("",) * len(KINEMATIC_COLUMNS)))
        self.counts["enabled"] += 1

    def finish(self):
        self.file.close()
        for name, file in self.timing_files.items():
            file.close()
            print(f"Saved {self.session / (name + '.csv')}: {self.timing_counts[name]} samples",
                  flush=True)
            if not self.timing_counts[name]:
                print(f"Warning: no {name} samples received", file=sys.stderr)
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
