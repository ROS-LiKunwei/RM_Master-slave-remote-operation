"""ROS adapter for six-axis wrench conditioning and payload calibration."""

from dataclasses import asdict
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Quaternion, WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rm_ros_interfaces.msg import Sixforce
from std_msgs.msg import Empty, String, UInt16
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .core import Phase, Settings, WrenchProcessor
from .payload import (
    Identification, UnloadedBaseline, VERTICAL_GRAVITY, gravity_angle, gravity_in_sensor,
    load_payload, save_payload,
)


def vector(value):
    return np.array([value.x, value.y, value.z])


def rotation(quaternion):
    u = vector(quaternion)
    w = quaternion.w
    norm = math.sqrt(w * w + float(u @ u))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("invalid TF rotation")
    x, y, z = u / norm
    w /= norm
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * skew @ (w * np.eye(3) + skew)


def assign(target, values):
    target.x, target.y, target.z = map(float, values)


class ContactForceNode(Node):
    def __init__(self):
        super().__init__("rm_contact_force")
        def parameter(name, default):
            return self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)).value

        self.cfg = Settings(**{key: parameter(key, val) for key, val in asdict(Settings()).items()})
        self.processor = WrenchProcessor(self.cfg)
        self.input_type = parameter("input_type", "sixforce")
        self.sensor_frame = parameter("sensor_frame", "force_sensor")
        self.control_frame = parameter("control_frame", "force_sensor")
        self.gravity_frame = parameter("gravity_frame", "world")
        self.estimate_base_gravity = parameter("estimate_base_gravity", False)
        self.unloaded_baseline = parameter("unloaded_baseline", False)
        self.require_arm_tip = parameter("require_arm_tip", False)
        self.force_scale = parameter("force_scale", 1.0)
        self.torque_scale = parameter("torque_scale", 1.0)
        self.payload_mass = parameter("payload_mass_kg", 0.0)
        self.payload_com = np.asarray(parameter("payload_com_sensor_m", [0.0, 0.0, 0.0]))
        self.max_sync = parameter("max_sync_s", 0.04)
        self.payload_file = parameter("payload_file", "")
        self.sensor_xyz_rpy = np.asarray(self.declare_parameter(
            "sensor_xyz_rpy", [], ParameterDescriptor(read_only=True, dynamic_typing=True)
        ).value, dtype=float)
        self.expected_sensor_rotation = None
        if self.sensor_xyz_rpy.size:
            if (self.sensor_xyz_rpy.shape != (6,) or not np.isfinite(self.sensor_xyz_rpy).all()
                    or not self.unloaded_baseline or self.sensor_frame == self.control_frame):
                raise ValueError("sensor_xyz_rpy requires a separate sensor frame and six finite values in m/rad")
            roll, pitch, yaw = self.sensor_xyz_rpy[3:] / 2.0
            cr, cp, cy = np.cos([roll, pitch, yaw])
            sr, sp, sy = np.sin([roll, pitch, yaw])
            self.expected_sensor_rotation = rotation(Quaternion(
                x=sr * cp * cy - cr * sp * sy,
                y=cr * sp * cy + sr * cp * sy,
                z=cr * cp * sy - sr * sp * cy,
                w=cr * cp * cy + sr * sp * sy,
            ))
        self.identification = Identification(
            parameter("payload_samples_per_pose", 100), parameter("payload_capture_timeout_s", 3.0),
            parameter("payload_max_motion_deg", 0.5), parameter("payload_max_translation_m", 0.001),
            parameter("payload_residual_force_n", 2.0), parameter("payload_residual_torque_nm", 0.20),
            estimate_gravity=self.estimate_base_gravity, unloaded=self.unloaded_baseline)
        if (self.input_type not in ("sixforce", "wrench_stamped") or
                not self.sensor_frame or not self.control_frame or
                (self.payload_mass > 0.0 and not self.gravity_frame) or
                not all(math.isfinite(v) for v in (
                    self.force_scale, self.torque_scale, self.payload_mass, self.max_sync)) or
                self.force_scale <= 0 or self.torque_scale <= 0 or self.payload_mass < 0 or
                self.payload_com.shape != (3,) or not np.isfinite(self.payload_com).all() or
                self.max_sync <= 0):
            raise ValueError("Invalid input, frame, scaling, payload, or synchronization configuration")
        if self.unloaded_baseline and (self.payload_mass != 0.0 or np.any(self.payload_com)):
            raise ValueError("unloaded baseline requires zero configured payload")

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.last_source_ns = None
        self.received_wrenches = 0
        self.raw = None
        self.last_received = None
        self.live_payload = None
        self.live_baseline = None
        self.create_service(Trigger, "~/tare", self.tare)
        self.wrench_pub = self.create_publisher(WrenchStamped, "~/filtered_wrench", 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, "~/status", 10)
        default_topic = "/rm_driver/udp_six_force" if self.input_type == "sixforce" else "/wrench"
        topic = parameter("wrench_topic", default_topic)
        if self.require_arm_tip:
            if (self.input_type != "sixforce" or topic != "/rm_driver/udp_six_zero_force"
                    or self.sensor_frame != "link6" or self.control_frame != "link6"
                    or not self.unloaded_baseline):
                raise ValueError("Arm_Tip validation requires the controller external wrench in link6")
            self.arm_coordinate = None
            self.arm_tool = None
            self.create_subscription(
                UInt16, "/rm_driver/udp_arm_coordinate", self.read_arm_coordinate, qos_profile_sensor_data)
            self.create_subscription(
                String, "/rm_driver/get_current_tool_frame_result", self.read_arm_tool, 10)
            self.arm_tool_query = self.create_publisher(Empty, "/rm_driver/get_current_tool_frame_cmd", 10)
            self.create_timer(0.25, self.query_arm_tool)
        self.sensor_setup = {
            "input_type": self.input_type, "wrench_topic": topic, "sensor_frame": self.sensor_frame,
            "gravity_frame": self.gravity_frame, "force_scale": self.force_scale, "torque_scale": self.torque_scale,
        }
        if self.estimate_base_gravity:
            self.sensor_setup["estimate_base_gravity"] = True
        if self.unloaded_baseline:
            self.sensor_setup.update(unloaded_baseline=True, control_frame=self.control_frame)
            if self.sensor_xyz_rpy.size:
                self.sensor_setup["sensor_xyz_rpy"] = self.sensor_xyz_rpy.tolist()
        if self.payload_file and Path(self.payload_file).expanduser().exists():
            self.use_calibration(load_payload(
                self.payload_file, self.sensor_setup, self.identification.force_error,
                self.identification.torque_error))
            self.identification.status = ("loaded validated unloaded baseline from file" if self.unloaded_baseline
                                          else "loaded validated payload from file")
        for name, action in (
            ("payload_reset", self.reset_calibration),
            ("payload_capture", lambda: self.start_capture("training")),
            ("payload_fit", self.identification.fit),
            ("payload_validate", lambda: self.start_capture("validation")),
            ("payload_apply", self.apply_payload),
        ):
            self.create_service(
                Trigger, f"~/{name}", lambda req, res, op=action: self.payload_service(req, res, op))
        if self.input_type == "sixforce":
            self.create_subscription(Sixforce, topic, self.read_sixforce, qos_profile_sensor_data)
        else:
            self.create_subscription(WrenchStamped, topic, self.read_stamped, qos_profile_sensor_data)
        # A wrench can arrive before DDS delivers the static and dynamic TFs.
        self.startup_tf_deadline = time.monotonic() + 3.0
        self.wrench_tf_ready = False
        self.startup_tf_waiting = False
        self.create_timer(0.01, self.publish)
        self.get_logger().info(
            f"Waiting for {topic}; load a validated payload or tare in a stationary, unloaded pose")

    def transform(self, target, source, stamp):
        if target == source:
            return np.eye(3), np.zeros(3)
        tf = self.tf.lookup_transform(target, source, stamp)
        result_time = Time.from_msg(tf.header.stamp)
        if stamp.nanoseconds == 0 and result_time.nanoseconds != 0:
            if abs((self.get_clock().now() - result_time).nanoseconds) / 1e9 > self.max_sync:
                raise ValueError("latest TF is stale")
        translation = vector(tf.transform.translation)
        if not np.isfinite(translation).all():
            raise ValueError("invalid TF translation")
        return rotation(tf.transform.rotation), translation

    def payload_service(self, _request, response, action):
        if self.processor.phase is Phase.CALIBRATING:
            response.message = "Finish the tare before identifying a payload"
            return response
        try:
            action()
            response.success = True
            response.message = self.identification.status
        except (OSError, ValueError) as error:
            response.message = str(error)
        return response

    def start_capture(self, kind):
        now = time.monotonic()
        if self.sensor_frame == self.gravity_frame or not self.gravity_frame:
            raise ValueError("provide distinct sensor and gravity frames linked by TF")
        if self.last_received is None or now - self.last_received > self.cfg.timeout_s:
            raise ValueError("no recent wrench samples")
        self.identification.start(kind, now)
        self.invalidate_unloaded_baseline()

    def invalidate_unloaded_baseline(self):
        if self.live_baseline is not None:
            self.live_baseline = None
            self.processor = WrenchProcessor(self.cfg)

    def reset_calibration(self):
        self.identification.reset()
        self.invalidate_unloaded_baseline()

    def use_calibration(self, model):
        if isinstance(model, UnloadedBaseline):
            self.live_baseline = model
        else:
            self.live_payload = model
            self.payload_mass = model.mass
            self.payload_com = model.com
        self.processor.set_calibrated_bias(model.bias)

    def apply_payload(self):
        ident = self.identification
        if ident.kind or ident.model is None or len(ident.validation) < 2:
            raise ValueError("two independent validation poses must pass before applying the fit")
        if self.payload_file:
            save_payload(self.payload_file, ident.model, self.sensor_setup, ident.training, ident.validation)
        self.use_calibration(ident.model)
        label = "unloaded baseline" if self.unloaded_baseline else "payload"
        ident.status = f"validated {label} applied" + (f" and saved to {self.payload_file}" if self.payload_file else "")

    def tare(self, _request, response):
        if self.identification.kind:
            response.message = "Finish the payload capture before taring"
            return response
        self.invalidate_unloaded_baseline()
        if self.unloaded_baseline:
            self.identification.reset()
        self.processor.start_tare(time.monotonic())
        self.last_source_ns = None
        response.success = True
        response.message = "Tare started; hold still, clear of the workpiece, and wait for free state"
        return response

    def read_sixforce(self, message):
        if self.require_arm_tip and not self.arm_tip_verified(time.monotonic()):
            self.reject_arm_tip()
            return
        self.read_wrench(self.get_clock().now(), [message.force_fx, message.force_fy, message.force_fz,
                                                message.force_mx, message.force_my, message.force_mz],
                         source_stamped=False)

    def query_arm_tool(self):
        self.arm_tool_query.publish(Empty())

    def arm_tip_verified(self, now):
        return (self.arm_coordinate is not None and self.arm_coordinate[0] == 2
                and now - self.arm_coordinate[1] <= self.cfg.timeout_s
                and self.arm_tool is not None and self.arm_tool[0] == "Arm_Tip"
                and now - self.arm_tool[1] <= 0.75)

    def reject_arm_tip(self):
        reason = "controller external wrench requires fresh tool coordinate 2 and Arm_Tip"
        self.last_received = None
        self.identification.cancel_capture(reason)
        if self.processor.last_t is not None:
            self.processor.fault(reason)

    def read_arm_coordinate(self, message):
        self.arm_coordinate = message.data, time.monotonic()
        if message.data != 2:
            self.reject_arm_tip()

    def read_arm_tool(self, message):
        self.arm_tool = message.data, time.monotonic()
        if message.data != "Arm_Tip":
            self.reject_arm_tip()

    def read_stamped(self, message):
        stamp = Time.from_msg(message.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        if (message.header.frame_id != self.sensor_frame or stamp.nanoseconds == 0 or
                age < -self.max_sync or age > self.cfg.timeout_s or
                (self.last_source_ns is not None and stamp.nanoseconds <= self.last_source_ns)):
            self.processor.fault("invalid wrench frame or source timestamp")
            self.identification.cancel_capture("capture failed: invalid frame or source timestamp")
            return
        self.last_source_ns = stamp.nanoseconds
        self.read_wrench(stamp, np.r_[vector(message.wrench.force), vector(message.wrench.torque)],
                         source_stamped=True)

    def read_wrench(self, stamp, values, *, source_stamped):
        # 单调时钟用于接收超时、辨识采样和控制时间间隔。ROS 时间 stamp 用于 TF 查询和消息头。
        # 接收计数反映到达的输入，后续检查仍可能拒绝该帧。
        now = time.monotonic()
        self.last_received = now
        self.received_wrenches += 1
        # 输入按 Fx、Fy、Fz、Mx、My、Mz 排列。先做单位缩放，保留未补偿的传感器测量值。
        self.raw = np.asarray(values) * ([self.force_scale] * 3 + [self.torque_scale] * 3)
        core = self.processor
        # 带时间戳的输入按采样时刻查 TF。睿尔曼 Sixforce 没有消息头，查询最新且未过期的 TF。
        tf_time = stamp if source_stamped else Time()
        try:
            # matrix 将传感器分量旋转到控制系。translation 是传感器原点在控制系中的位置。
            matrix, translation = self.transform(self.control_frame, self.sensor_frame, tf_time)
            if self.expected_sensor_rotation is not None and (
                    not np.allclose(matrix, self.expected_sensor_rotation, rtol=0.0, atol=1e-6) or
                    not np.allclose(translation, self.sensor_xyz_rpy[:3], rtol=0.0, atol=1e-6)):
                raise ValueError("sensor TF differs from the configured calibration geometry")
            if self.identification.kind:
                # 用原始测力及姿态采样，保留对输入 TF 的核对。
                self.capture_payload_sample(now, tf_time)
            corrected = self.raw.copy()
            if self.payload_mass > 0.0 and (not self.estimate_base_gravity or self.live_payload is not None):
                # 基座倾角估计模式使用已应用的标定重力向量。固定方向模式使用参考系的负 Z 方向。
                # 两者都先转到传感器系，再计算负载重力 m·g 和绕传感器原点的重力矩 c×(m·g)。
                gravity_rotation, _ = self.transform(self.sensor_frame, self.gravity_frame, tf_time)
                gravity = self.live_payload.gravity_in_reference if self.estimate_base_gravity else VERTICAL_GRAVITY
                force = self.payload_mass * gravity_in_sensor(gravity_rotation, gravity)
                corrected -= np.r_[force, np.cross(self.payload_com, force)]
            self.wrench_tf_ready = True
            self.startup_tf_waiting = False
            # 原始数据用于传感器单轴超限检查。补偿后的数据用于扣偏、坐标变换、合量检查和滤波。
            core.step(now, self.raw, corrected, lambda w: np.r_[matrix @ w[:3], matrix @ w[3:]])
            if core.filtered is not None and core.phase is not Phase.FAULT:
                # 滤波力矩已经用控制系表示，但仍绕传感器原点。加上 r×F 后换算到控制系原点。
                moment = core.filtered[3:] + np.cross(translation, core.filtered[:3])
                # 有有效结果就随该帧发布，沿用输入路径传下来的 ROS 时间戳。
                message = WrenchStamped()
                message.header.frame_id = self.control_frame
                message.header.stamp = stamp.to_msg()
                assign(message.wrench.force, core.filtered[:3])
                assign(message.wrench.torque, moment)
                self.wrench_pub.publish(message)
        except (ValueError, TransformException) as error:
            # 速度失配或 TF 异常会使本帧无法发布。已锁存的故障保留最初原因。
            if (isinstance(error, TransformException) and not self.wrench_tf_ready
                    and not self.identification.kind and now < self.startup_tf_deadline
                    and core.phase is not Phase.FAULT):
                self.startup_tf_waiting = True
                return
            self.startup_tf_waiting = False
            self.identification.cancel_capture(f"capture failed: {error}")
            if core.phase not in (Phase.UNCALIBRATED, Phase.FAULT):
                core.fault(str(error))

    def capture_payload_sample(self, now, tf_time):
        try:
            if (not np.isfinite(self.raw).all() or
                    np.max(np.abs(self.raw[:3])) >= self.cfg.max_raw_axis_force_n or
                    np.max(np.abs(self.raw[3:])) >= self.cfg.max_raw_axis_torque_nm):
                raise ValueError("invalid or saturated wrench")
            sensor_orientation, sensor_position = self.transform(self.gravity_frame, self.sensor_frame, tf_time)
            self.identification.observe(
                now, sensor_orientation.T, sensor_position, self.raw,
                self.cfg.tare_force_std_n, self.cfg.tare_torque_std_nm)
        except (ValueError, TransformException) as error:
            self.identification.cancel_capture(f"capture failed: {error}")

    def publish(self):
        c = self.processor
        now = time.monotonic()
        c.watchdog(now)
        ident = self.identification
        ident.watchdog(now)
        frame = self.control_frame
        stamp = self.get_clock().now().to_msg()
        diag = DiagnosticStatus()
        diag.name = "RM contact force controller"
        diag.hardware_id = self.sensor_frame
        diag.message = c.phase.value
        diag.level = (DiagnosticStatus.ERROR if c.phase is Phase.FAULT else
                      DiagnosticStatus.WARN if c.phase in (Phase.UNCALIBRATED, Phase.CALIBRATING)
                      else DiagnosticStatus.OK)
        if self.startup_tf_waiting and c.phase is not Phase.FAULT:
            diag.level = DiagnosticStatus.WARN
            diag.message = "waiting for wrench TF"
        values = {
            "phase": c.phase.value, "fault": c.reason, "wrench_samples": self.received_wrenches,
            "tare_samples": len(c.samples),
            "payload_status": ident.status,
            "payload_capture_samples": len(ident.samples),
            "payload_training_poses": len(ident.training),
            "payload_validation_poses": len(ident.validation),
            "payload_mass_kg": self.payload_mass,
            "payload_com_sensor_m": self.payload_com.tolist(),
            "payload_identified": self.live_payload is not None,
            "unloaded_baseline_validated": self.live_baseline is not None,
            "compensation_validated": ((self.live_payload is not None or self.live_baseline is not None)
                                       and (not self.require_arm_tip or self.arm_tip_verified(now))),
        }
        if self.require_arm_tip:
            values["arm_tip_verified"] = self.arm_tip_verified(now)
        if c.phase is Phase.FREE and c.filtered is not None:
            values["filtered_force_norm_n"] = np.linalg.norm(c.filtered[:3])
        if ident.model is not None:
            if not self.unloaded_baseline:
                values["payload_fit_mass_kg"] = ident.model.mass
                values["payload_fit_com_sensor_m"] = ident.model.com.tolist()
            values["payload_fit_bias_sensor_si"] = ident.model.bias.tolist()
        for index, (force, torque) in enumerate(ident.training_residuals, start=1):
            values[f"payload_fit_pose_{index}_force_error_n"] = f"{force:.4f}"
            values[f"payload_fit_pose_{index}_torque_error_nm"] = f"{torque:.4f}"
        if self.estimate_base_gravity:
            values["payload_gravity_frame"] = self.gravity_frame
            for prefix, model in (("payload_fit", ident.model), ("payload", self.live_payload)):
                if model is not None:
                    gravity = model.gravity_in_reference
                    values[f"{prefix}_gravity_in_reference_m_s2"] = gravity.tolist()
                    values[f"{prefix}_base_tilt_deg"] = gravity_angle(gravity, VERTICAL_GRAVITY)
        if self.raw is not None:
            values.update(zip(("raw_fx_n", "raw_fy_n", "raw_fz_n", "raw_mx_nm", "raw_my_nm",
                               "raw_mz_nm"), self.raw))
        diag.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
        message = DiagnosticArray(status=[diag])
        message.header.stamp = stamp
        message.header.frame_id = frame
        self.diagnostics.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ContactForceNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
