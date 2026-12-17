#!/usr/bin/env python3
"""Publish a repeatable waypoint sequence or a preflighted joint trajectory."""

from bisect import bisect_right
import csv
import math
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


JOINTS = tuple(f"joint{i}" for i in range(1, 7))
DELTA = (0.06, -0.05, 0.07, -0.08, 0.05, -0.06)
HOLD_S = 2.5
TARGET_TOPIC = "/rm_teleop/master/target"


class ValidationTrajectory(Node):
    def __init__(self):
        super().__init__("rm_validation_trajectory")
        trajectory_csv = self.declare_parameter("trajectory_csv", "").value
        self.center_tolerance = 0.003 if trajectory_csv else 0.01
        if trajectory_csv:
            with open(trajectory_csv, newline="", encoding="utf-8") as file:
                rows = [(float(row["time_s"]), tuple(float(row[joint]) for joint in JOINTS))
                        for row in csv.DictReader(file)]
            if (len(rows) < 2 or rows[0][0] != 0.0
                    or not all(math.isfinite(t) and all(map(math.isfinite, q)) for t, q in rows)
                    or any(b[0] <= a[0] for a, b in zip(rows, rows[1:]))):
                raise ValueError("trajectory CSV needs a zero start and increasing finite timestamps")
            self.times, self.waypoints = zip(*rows)
            self.center = self.waypoints[0]
            if max(abs(a - b) for a, b in zip(self.center, self.waypoints[-1])) > 0.001:
                raise ValueError("validation trajectory must return to its starting pose")
            self.duration = self.times[-1] + 1.0
        else:
            self.center = tuple(self.declare_parameter("center_rad", [float("nan")] * 6).value)
            if len(self.center) != 6 or not all(math.isfinite(q) for q in self.center):
                raise ValueError("set center_rad to six finite joint positions in radians")
            self.waypoints = [
                tuple(q + sign * d for q, d in zip(self.center, DELTA)) for sign in (1, -1, 0)
            ]
            self.times = (0.0, HOLD_S, 2 * HOLD_S)
            self.duration = 3 * HOLD_S
        self.feedback = None
        self.feedback_time = -math.inf
        self.enabled = False
        self.start_time = None
        self.completed = False
        self.finished = False

        self.publisher = self.create_publisher(JointState, TARGET_TOPIC, 1)
        feedback_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, "/joint_states", self.on_feedback, feedback_qos)
        enabled_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/rm_teleop/hardware_enabled", self.on_enabled, enabled_qos)
        self.create_service(Trigger, "/rm_teleop/start_validation_trajectory", self.start)
        self.create_timer(0.02, self.tick)
        if trajectory_csv:
            self.get_logger().info(
                f"Loaded {len(self.times)} Cartesian validation targets, start [rad]: {self.center}")
        else:
            self.get_logger().info(f"Six-joint waypoints [rad]: {self.waypoints}")

    def on_feedback(self, message):
        positions = dict(zip(message.name, message.position))
        if (len(positions) != len(message.name) or len(message.name) != len(message.position)
                or not all(name in positions and math.isfinite(positions[name]) for name in JOINTS)):
            self.feedback = None
            return
        self.feedback = tuple(positions[name] for name in JOINTS)
        self.feedback_time = time.monotonic()

    def on_enabled(self, message):
        if self.start_time is not None and not message.data:
            self.finished = True
        self.enabled = message.data

    def feedback_fresh(self, now):
        return self.feedback is not None and now - self.feedback_time <= 0.10

    def near_center(self):
        return max(abs(q - center) for q, center in zip(self.feedback, self.center)) <= self.center_tolerance

    def exclusive(self):
        return self.count_publishers(TARGET_TOPIC) == 1 and self.publisher.get_subscription_count() >= 1

    def start(self, _request, response):
        now = time.monotonic()
        if (not self.enabled or self.start_time is not None or self.finished
                or not self.feedback_fresh(now) or not self.near_center() or not self.exclusive()):
            response.message = (f"Requires enable, fresh feedback within {self.center_tolerance} rad of center, "
                                "and sole target publisher")
            return response
        self.start_time = now
        response.success = True
        response.message = "Started one sequence. Final target is held at center until disarmed."
        return response

    def tick(self):
        now = time.monotonic()
        if self.finished:
            return
        if not self.feedback_fresh(now) or not self.exclusive():
            if self.start_time is not None:
                self.finished = True
                self.get_logger().error("Validation interrupted. Target publishing stopped.")
            return
        if self.start_time is None:
            if not self.near_center():
                return
            position = self.center
        else:
            elapsed = now - self.start_time
            segment = bisect_right(self.times, elapsed) - 1
            position = self.waypoints[segment]
            if not self.completed and elapsed >= self.duration:
                self.completed = True
                self.get_logger().info("Final hold complete. Center target remains active until disarmed.")
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINTS)
        message.position = list(position)
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = None
    try:
        node = ValidationTrajectory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, OSError, KeyError) as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
