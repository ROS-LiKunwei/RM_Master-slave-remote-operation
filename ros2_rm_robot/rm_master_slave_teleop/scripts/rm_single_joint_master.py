#!/usr/bin/python3
"""Synchronize a physical master and publish RML63 joint targets."""

import math
import time
from dataclasses import dataclass

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import SetBool


JOINTS = tuple(f"joint{axis}" for axis in range(1, 7))
MASTER_JOINT = "link1_joint"
TARGET_TOPIC = "/rm_teleop/master/target"
MASTER_COMMAND_TOPIC = "/master_position_controller/commands"
SYNC_TOLERANCE_RAD = 0.01
SYNC_HOLD_S = 0.10
SYNC_PERIOD_S = 0.005
MIN_SNAP_PEAK_SLOPE = 2.1875


def minimum_snap(progress):
    """Seventh-order move with zero endpoint velocity, acceleration, and jerk."""
    return progress**4 * (35.0 + progress * (-84.0 + progress * (70.0 - 20.0 * progress)))


@dataclass
class StartupSync:
    slave_origin: tuple[float, ...]
    start: tuple[float, ...]
    goal: tuple[float, ...]
    started_at: float
    duration: float
    within_tolerance_since: float | None = None


def read_positions(message, required):
    positions = dict(zip(message.name, message.position))
    if len(positions) != len(message.name) or len(message.name) != len(message.position):
        return None
    if not all(name in positions and math.isfinite(positions[name]) for name in required):
        return None
    return tuple(positions[name] for name in required)


class SingleJointMaster(Node):
    def __init__(self):
        super().__init__("rm_single_joint_master")
        self.six_axis = self.declare_parameter("six_axis", False).value
        self.gain = self.declare_parameter("j6_gain", 1.0).value
        self.max_delta = self.declare_parameter("j6_max_delta_rad", 0.10).value
        self.j6_min = self.declare_parameter("j6_min_rad", math.nan).value
        self.j6_max = self.declare_parameter("j6_max_rad", math.nan).value
        self.use_j6_position_limits = not (math.isnan(self.j6_min) and math.isnan(self.j6_max))
        if self.use_j6_position_limits and not (
                math.isfinite(self.j6_min) and math.isfinite(self.j6_max)
                and self.j6_min < self.j6_max):
            raise ValueError("j6_min_rad and j6_max_rad must be finite and ordered")
        self.master_min = self.declare_parameter("master_min_rad", math.nan).value
        self.master_max = self.declare_parameter("master_max_rad", math.nan).value
        self.sync_speed = self.declare_parameter("master_sync_speed_rad_s", 0.10).value
        self.allow_motor_self_test = self.declare_parameter(
            "allow_motor_can_self_test_publisher", not self.six_axis).value
        if not math.isfinite(self.gain) or self.gain == 0.0:
            raise ValueError("j6_gain must be finite and nonzero")
        if not math.isfinite(self.max_delta) or self.max_delta <= 0.0:
            raise ValueError("j6_max_delta_rad must be finite and positive")
        if not math.isfinite(self.sync_speed) or self.sync_speed <= 0.0:
            raise ValueError("master_sync_speed_rad_s must be finite and positive")

        if self.six_axis:
            self.configure_six_axis()
        else:
            self.master_joints = (MASTER_JOINT,)
            self.command_indices = (0,)
            self.slave_indices = (5,)
            self.gains = (self.gain,)
            self.offsets = (0.0,)
            self.master_lower = (self.master_min,)
            self.master_upper = (self.master_max,)
            self.slave_lower = (self.j6_min if self.use_j6_position_limits else -math.inf,)
            self.slave_upper = (self.j6_max if self.use_j6_position_limits else math.inf,)

        self.master = None
        self.slave = None
        self.master_received = -math.inf
        self.slave_received = -math.inf
        self.anchor = None
        self.sync = None
        self.hardware_enabled = None

        feedback_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        enabled_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.target_publisher = self.create_publisher(JointState, TARGET_TOPIC, 1)
        self.master_command = self.create_publisher(Float64MultiArray, MASTER_COMMAND_TOPIC, 1)
        self.create_subscription(JointState, "/master/joint_states", self.on_master, feedback_qos)
        self.create_subscription(JointState, "/joint_states", self.on_slave, feedback_qos)
        self.create_subscription(
            Bool, "/rm_teleop/hardware_enabled", self.on_hardware_enabled, enabled_qos)
        enable_service = ("set_physical_master_enabled" if self.six_axis
                          else "set_single_joint_master_enabled")
        self.create_service(SetBool, f"/rm_teleop/{enable_service}", self.set_enabled)
        steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(SYNC_PERIOD_S, self.synchronize, clock=steady_clock)
        self.create_timer(0.02, self.publish_target, clock=steady_clock)

    def configure_six_axis(self):
        names = tuple(self.declare_parameter("master_joint_names", [""]).value)
        command_order = tuple(self.declare_parameter("master_command_joint_order", [""]).value)
        if (len(names) != 6 or "" in names or len(set(names)) != 6
                or len(command_order) != 6 or set(command_order) != set(names)):
            raise ValueError("configure six unique master joint names and the controller command order")
        self.master_joints = names
        self.command_indices = tuple(names.index(name) for name in command_order)
        self.slave_indices = tuple(range(6))

        def axis_values(name):
            values = tuple(self.declare_parameter(name, [math.nan] * 6).value)
            if len(values) != 6 or not all(math.isfinite(value) for value in values):
                raise ValueError(f"{name} must contain six verified finite values")
            return values

        self.gains = axis_values("master_joint_gains")
        self.offsets = axis_values("master_joint_offsets_rad")
        self.master_lower = axis_values("master_lower_limits_rad")
        self.master_upper = axis_values("master_upper_limits_rad")
        self.slave_lower = axis_values("slave_lower_limits_rad")
        self.slave_upper = axis_values("slave_upper_limits_rad")
        if (any(gain == 0.0 for gain in self.gains)
                or not all(lo < hi for lo, hi in zip(self.master_lower, self.master_upper))
                or not all(lo < hi for lo, hi in zip(self.slave_lower, self.slave_upper))):
            raise ValueError("joint gains must be nonzero and both sets of limits must be ordered")

    def on_master(self, message):
        self.master = read_positions(message, self.master_joints)
        self.master_received = time.monotonic()

    def on_slave(self, message):
        self.slave = read_positions(message, JOINTS)
        self.slave_received = time.monotonic()

    def on_hardware_enabled(self, message):
        if self.hardware_enabled and not message.data:
            self.anchor = None
        self.hardware_enabled = message.data

    def input_error(self):
        now = time.monotonic()
        if self.master is None or now - self.master_received > 0.20:
            return "ground master feedback is missing, malformed, or stale"
        if self.six_axis and not all(lo <= angle <= hi for angle, lo, hi in
                                     zip(self.master, self.master_lower, self.master_upper)):
            return "ground master feedback exceeds configured limits"
        if self.slave is None or now - self.slave_received > 0.10:
            return "slave joint feedback is missing, malformed, or stale"
        if self.count_publishers(TARGET_TOPIC) != 1:
            return "another publisher shares the master target topic"
        if self.target_publisher.get_subscription_count() == 0:
            return "master target has no subscribers"
        return ""

    def set_enabled(self, request, response):
        if not request.data:
            self.anchor = None
            self.sync = None
            response.success = True
            response.message = "physical master disabled"
            return response
        if self.anchor is not None:
            response.success = True
            response.message = "physical master already enabled"
            return response
        if self.sync is not None:
            response.success = True
            response.message = "master synchronization already in progress"
            return response

        error = self.input_error() or self.command_error()
        if error or self.hardware_enabled is not False:
            response.success = False
            response.message = error or "lock hardware output before capturing new joint origins"
            return response

        slave_axes = tuple(self.slave[index] for index in self.slave_indices)
        if not all(lo <= angle <= hi for angle, lo, hi in
                   zip(slave_axes, self.slave_lower, self.slave_upper)):
            response.message = "slave starts outside the configured position limits"
            return response
        goal = tuple((angle - offset) / gain for angle, offset, gain in
                     zip(slave_axes, self.offsets, self.gains))
        if not all(math.isfinite(lo) and math.isfinite(hi) and lo < hi for lo, hi in
                   zip(self.master_lower, self.master_upper)):
            response.message = "configure the verified master_min_rad and master_max_rad"
            return response
        if not all(lo <= start <= hi and lo <= end <= hi for start, end, lo, hi in
                   zip(self.master, goal, self.master_lower, self.master_upper)):
            response.message = "master position or synchronization goal exceeds configured range"
            return response

        displacement = max(abs(end - start) for start, end in zip(self.master, goal))
        duration = max(SYNC_PERIOD_S, MIN_SNAP_PEAK_SLOPE * displacement / self.sync_speed)
        if not math.isfinite(duration):
            response.message = "master synchronization duration is not finite"
            return response
        self.sync = StartupSync(self.slave, self.master, goal, time.monotonic(), duration)
        response.success = True
        response.message = f"synchronizing master over {duration:.3f} s with slave locked"
        return response

    def command_error(self):
        if self.master_command.get_subscription_count() == 0:
            return "master position controller is not subscribed"
        own = (self.get_namespace(), self.get_name())
        self_test = ("/", "motor_can_node")
        publishers = [
            (endpoint.node_namespace, endpoint.node_name)
            for endpoint in self.get_publishers_info_by_topic(MASTER_COMMAND_TOPIC)
        ]
        if publishers == [own]:
            return ""
        if self.allow_motor_self_test and sorted(publishers) == sorted([own, self_test]):
            subscribers = self.get_subscriptions_info_by_topic(MASTER_COMMAND_TOPIC)
            if any((endpoint.node_namespace, endpoint.node_name) == self_test
                   for endpoint in subscribers):
                return ""
        return "another publisher shares the master position command topic"

    def synchronize(self):
        sync = self.sync
        if sync is None:
            return
        now = time.monotonic()
        elapsed = now - sync.started_at
        error = self.input_error() or self.command_error()
        if self.hardware_enabled is not False:
            error = "slave hardware output must remain locked during synchronization"
        elif not error and any(abs(actual - origin) > SYNC_TOLERANCE_RAD
                 for actual, origin in zip(self.slave, sync.slave_origin)):
            error = "slave moved during synchronization"
        elif elapsed > sync.duration + 3.0:
            error = "master synchronization timed out"
        if error:
            self.sync = None
            self.get_logger().error(error)
            return

        at_end = elapsed >= sync.duration
        progress = min(1.0, elapsed / sync.duration)
        blend = minimum_snap(progress)
        command = tuple(goal if at_end else start + (goal - start) * blend
                        for start, goal in zip(sync.start, sync.goal))
        self.master_command.publish(Float64MultiArray(data=[command[i] for i in self.command_indices]))

        if not at_end or any(abs(actual - goal) > SYNC_TOLERANCE_RAD for actual, goal in
                             zip(self.master, sync.goal)):
            sync.within_tolerance_since = None
        elif sync.within_tolerance_since is None:
            sync.within_tolerance_since = now
        elif now - sync.within_tolerance_since >= SYNC_HOLD_S:
            self.anchor = (self.master, self.slave)
            self.sync = None
            self.get_logger().info("Master synchronized; publishing slave targets")

    def publish_target(self):
        if self.anchor is None:
            return
        error = self.input_error()
        if error:
            self.anchor = None
            self.get_logger().error(f"Physical master disabled: {error}")
            return

        master_origin, slave_origin = self.anchor
        positions = list(slave_origin)
        for axis, index in enumerate(self.slave_indices):
            delta = self.gains[axis] * (self.master[axis] - master_origin[axis])
            if not self.six_axis and not self.use_j6_position_limits:
                delta = min(self.max_delta, max(-self.max_delta, delta))
            goal = slave_origin[index] + delta
            positions[index] = min(self.slave_upper[axis], max(self.slave_lower[axis], goal))
        target = JointState()
        target.header.stamp = self.get_clock().now().to_msg()
        target.name = list(JOINTS)
        target.position = positions
        self.target_publisher.publish(target)


def main():
    rclpy.init()
    node = None
    try:
        node = SingleJointMaster()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
