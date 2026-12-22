"""Identify a static payload from wrench and gravity in the same sensor frame."""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import tempfile

import numpy as np


GRAVITY = 9.80665
VERTICAL_GRAVITY = np.array([0.0, 0.0, -GRAVITY])


def gravity_in_sensor(rotation, gravity=VERTICAL_GRAVITY):
    return rotation @ gravity


def rotation_angle_deg(rotation):
    cosine = (np.trace(rotation, axis1=-2, axis2=-1) - 1.0) / 2.0
    return np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0)))


@dataclass(frozen=True)
class Pose:
    gravity: np.ndarray
    wrench: np.ndarray
    sensor_from_reference: np.ndarray | None = None

    @classmethod
    def from_samples(cls, samples, force_std, torque_std, max_rotation_deg):
        transforms, wrenches = map(np.asarray, zip(*samples))
        relative = transforms @ transforms[0].T
        if np.max(rotation_angle_deg(relative)) > max_rotation_deg:
            raise ValueError("orientation changed during static capture")
        noise = np.std(wrenches, axis=0)
        if max(noise[:3]) > force_std or max(noise[3:]) > torque_std:
            raise ValueError("wrench was unstable during static capture")
        mean_transform = np.mean(transforms, axis=0)
        return cls(gravity_in_sensor(mean_transform), np.mean(wrenches, axis=0), mean_transform)


@dataclass(frozen=True)
class Payload:
    mass: float
    com: np.ndarray
    bias: np.ndarray
    gravity_in_reference: np.ndarray | None = None

    def __post_init__(self):
        if (not math.isfinite(self.mass) or self.mass <= 0.0 or
                self.com.shape != (3,) or self.bias.shape != (6,) or
                not np.isfinite(self.com).all() or not np.isfinite(self.bias).all()):
            raise ValueError("invalid payload parameters")
        g = self.gravity_in_reference
        if g is not None and (g.shape != (3,) or not np.isfinite(g).all()
                              or not np.isclose(np.linalg.norm(g), GRAVITY)):
            raise ValueError("invalid fitted gravity vector")

    def predict(self, gravity):
        force = self.mass * gravity
        return np.r_[force, np.cross(self.com, force)] + self.bias

    def residual(self, pose):
        error = pose.wrench - self.predict(self.sensor_gravity(pose))
        return np.linalg.norm(error[:3]), np.linalg.norm(error[3:])

    def sensor_gravity(self, pose):
        if self.gravity_in_reference is None:
            return pose.gravity
        return gravity_in_sensor(pose.sensor_from_reference, self.gravity_in_reference)


@dataclass(frozen=True)
class UnloadedBaseline:
    bias: np.ndarray

    def __post_init__(self):
        if self.bias.shape != (6,) or not np.isfinite(self.bias).all():
            raise ValueError("invalid unloaded wrench baseline")

    @staticmethod
    def sensor_gravity(pose):
        return pose.gravity

    def residual(self, pose):
        error = pose.wrench - self.bias
        return np.linalg.norm(error[:3]), np.linalg.norm(error[3:])


def gravity_angle(a, b):
    cosine = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return math.degrees(math.acos(float(np.clip(cosine, -1.0, 1.0))))


def check_gravity_spread(gravity):
    centered = gravity - gravity.mean(axis=0)
    if np.linalg.svd(centered / GRAVITY, compute_uv=False)[-1] < 0.12:
        raise ValueError("gravity directions are insufficiently diverse; tilt around more than one axis")
    return centered


def identify_unloaded(poses):
    if len(poses) < 6:
        raise ValueError("capture at least six distinct training orientations")
    check_gravity_spread(np.stack([pose.gravity for pose in poses]))
    return UnloadedBaseline(np.mean([pose.wrench for pose in poses], axis=0))


def identify(poses, estimate_gravity=False):
    """Fit F = m g + b_f and M = h × g + b_m, then recover COM from h = m c."""
    if len(poses) < 6:
        raise ValueError("capture at least six distinct training orientations")
    f = np.stack([p.wrench[:3] for p in poses])
    moment = np.stack([p.wrench[3:] for p in poses])
    gravity = None
    if estimate_gravity:
        # Each pose obeys F_i = R_i (m g_ref) + b_f. Centering eliminates b_f.
        rotations = np.stack([p.sensor_from_reference for p in poses])
        centered = (rotations - rotations.mean(axis=0)).reshape(-1, 3)
        weight, _, _, singular = np.linalg.lstsq(centered, (f - f.mean(axis=0)).ravel(), rcond=None)
        if singular[-1] < 0.12:
            raise ValueError("orientations cannot resolve base gravity; rotate around more than one axis")
        mass = float(np.linalg.norm(weight) / GRAVITY)
        if mass <= 1e-6:
            raise ValueError("payload weight is too small to estimate gravity")
        gravity = weight / mass
        g = rotations @ gravity
    else:
        g = np.stack([p.gravity for p in poses])
    g_centered = check_gravity_spread(g)
    if not estimate_gravity:
        mass = float(np.sum(g_centered * (f - f.mean(axis=0))) / np.sum(g_centered ** 2))
    if mass <= 1e-6:
        raise ValueError("mass is non-positive or too small; verify sensor sign, axes and scaling")
    matrix = np.zeros((len(g), 3, 3))
    gx, gy, gz = g.T
    matrix[:, 0, 1], matrix[:, 0, 2] = gz, -gy
    matrix[:, 1, 0], matrix[:, 1, 2] = -gz, gx
    matrix[:, 2, 0], matrix[:, 2, 1] = gy, -gx
    a = (matrix - matrix.mean(axis=0)).reshape(-1, 3)
    y = (moment - moment.mean(axis=0)).reshape(-1)
    h, _, rank, _ = np.linalg.lstsq(a, y, rcond=None)
    if rank < 3:
        raise ValueError("payload centre of mass is unobservable from these poses")
    return Payload(mass, h / mass,
                   np.r_[f.mean(axis=0) - mass * g.mean(axis=0),
                         moment.mean(axis=0) - matrix.mean(axis=0) @ h], gravity)


def save_payload(path, model, source, poses, validations):
    path = Path(path).expanduser()
    def measured_pose(pose):
        result = {"gravity_sensor": model.sensor_gravity(pose).tolist(),
                  "wrench_si": pose.wrench.tolist()}
        if pose.sensor_from_reference is not None:
            result["sensor_from_reference"] = pose.sensor_from_reference.tolist()
        return result

    document = {
        "source": source,
        "bias_sensor_si": model.bias.tolist(),
        "training_poses": [measured_pose(p) for p in poses],
        "validation_poses": [{**measured_pose(p),
                              "force_error_n": float(model.residual(p)[0]),
                              "torque_error_nm": float(model.residual(p)[1])}
                             for p in validations],
    }
    if isinstance(model, UnloadedBaseline):
        document["version"] = 3
    else:
        document.update(version=2 if model.gravity_in_reference is not None else 1,
                        mass_kg=model.mass, com_sensor_m=model.com.tolist())
        if model.gravity_in_reference is not None:
            document["gravity_in_reference_m_s2"] = model.gravity_in_reference.tolist()
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False, encoding="utf-8") as file:
            temporary = Path(file.name)
            json.dump(document, file, indent=2, allow_nan=False)
            file.write("\n")
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def load_payload(path, source, force_error=2.0, torque_error=0.20):
    with Path(path).expanduser().open(encoding="utf-8") as file:
        document = json.load(file)
    fixed_base = source.get("estimate_base_gravity", False)
    unloaded = source.get("unloaded_baseline", False)
    version = 3 if unloaded else (2 if fixed_base else 1)
    if document.get("version") != version or document.get("source") != source:
        raise ValueError("payload file was generated for a different sensor setup")
    if len(document.get("validation_poses", [])) < 2:
        raise ValueError("payload file has insufficient independent validation")
    if unloaded:
        groups = []
        seen = []
        for key in ("training_poses", "validation_poses"):
            group = []
            for record in document.get(key, []):
                gravity = np.asarray(record["gravity_sensor"], dtype=float)
                wrench = np.asarray(record["wrench_si"], dtype=float)
                if (gravity.shape != (3,) or not np.isfinite(gravity).all() or
                        np.linalg.norm(gravity) < GRAVITY * 0.9 or
                        wrench.shape != (6,) or not np.isfinite(wrench).all()):
                    raise ValueError("invalid saved unloaded pose")
                if any(gravity_angle(gravity, pose.gravity) < 5.0 for pose in seen):
                    raise ValueError("saved unloaded poses are not distinct")
                pose = Pose(gravity, wrench)
                seen.append(pose)
                group.append(pose)
            groups.append(group)
        fitted = identify_unloaded(groups[0])
        saved = UnloadedBaseline(np.asarray(document["bias_sensor_si"], dtype=float))
        if not np.allclose(fitted.bias, saved.bias, rtol=0.0, atol=1e-9):
            raise ValueError("saved unloaded bias differs from the training poses")
        if any(f > force_error or m > torque_error for f, m in map(saved.residual, seen)):
            raise ValueError("saved unloaded pose exceeds current residual limits")
        return saved
    return Payload(float(document["mass_kg"]), np.asarray(document["com_sensor_m"], dtype=float),
                   np.asarray(document["bias_sensor_si"], dtype=float),
                   np.asarray(document["gravity_in_reference_m_s2"], dtype=float) if fixed_base else None)


class Identification:
    """Collect and validate one unloaded, stationary pose at a time."""

    def __init__(self, samples, pose_timeout, max_angle, max_motion, force_error, torque_error,
                 estimate_gravity=False, unloaded=False):
        options = (pose_timeout, max_angle, max_motion, force_error, torque_error)
        if (samples < 2 or (unloaded and estimate_gravity) or
                not all(math.isfinite(x) and x > 0.0 for x in options)):
            raise ValueError("invalid static payload identification settings")
        self.sample_count = samples
        self.pose_timeout = pose_timeout
        self.max_angle = max_angle
        self.max_motion = max_motion
        self.force_error = force_error
        self.torque_error = torque_error
        self.estimate_gravity = estimate_gravity
        self.unloaded = unloaded
        self.reset()

    def reset(self):
        self.training = []
        self.validation = []
        self.training_residuals = []
        self.model = None
        self.kind = ""
        self.samples = []
        self.started = 0.0
        self.status = "idle"

    def start(self, kind, now):
        if self.kind:
            raise ValueError("another payload capture is active")
        if kind == "validation" and self.model is None:
            raise ValueError("fit the training poses first")
        if kind == "training" and self.model is not None:
            raise ValueError("reset the identification session before collecting new training poses")
        self.samples = []
        self.started = now
        self.kind = kind
        self.status = f"collecting {kind} pose"

    def cancel_capture(self, reason):
        if self.kind:
            self.kind = ""
            self.samples.clear()
            self.status = reason

    def watchdog(self, now):
        if self.kind and now - self.started > self.pose_timeout:
            self.cancel_capture("capture failed: sample timeout")

    def observe(self, now, sensor_rotation, sensor_position, wrench, force_std, torque_std):
        self.watchdog(now)
        if not self.kind:
            return
        if not all(np.isfinite(x).all() for x in (sensor_rotation, sensor_position, wrench)):
            self.cancel_capture("capture failed: invalid pose or wrench")
            return
        self.samples.append((sensor_rotation, sensor_position, wrench.copy()))
        if len(self.samples) < self.sample_count:
            return
        kind = self.kind
        try:
            centers = np.stack([p for _, p, _ in self.samples])
            if np.max(np.linalg.norm(centers - centers[0], axis=1)) > self.max_motion:
                raise ValueError("sensor position changed during static capture")
            # Require a time window even at unusually high ROS replay rates.
            if now - self.started < 0.20:
                raise ValueError("samples arrived within less than 0.20 seconds")
            pose = Pose.from_samples([(r, w) for r, _, w in self.samples],
                                     force_std, torque_std, self.max_angle)
            previous_poses = self.training + self.validation
            if kind == "training" and self.estimate_gravity:
                if any(rotation_angle_deg(pose.sensor_from_reference @ p.sensor_from_reference.T) < 5.0
                       for p in previous_poses):
                    raise ValueError("rotate the sensor to a distinct orientation")
            else:
                sensor_gravity = self.model.sensor_gravity if self.model is not None else lambda p: p.gravity
                if any(gravity_angle(sensor_gravity(p), sensor_gravity(pose)) < 5.0
                       for p in previous_poses):
                    raise ValueError("rotate the sensor to a new gravity direction")
            if kind == "validation":
                force, torque = self.model.residual(pose)
                if force > self.force_error or torque > self.torque_error:
                    self.validation.clear()
                    raise ValueError(f"validation residual {force:.3f} N / {torque:.3f} N·m exceeds limits")
                self.validation.append(pose)
                self.cancel_capture(f"validation pose accepted: {force:.3f} N / {torque:.3f} N·m")
            else:
                self.training.append(pose)
                self.training_residuals.clear()
                self.cancel_capture("training pose accepted")
        except ValueError as error:
            self.cancel_capture(f"capture failed: {error}")

    def fit(self):
        if self.kind:
            raise ValueError("wait for the pose capture to finish")
        self.training_residuals.clear()
        try:
            model = (identify_unloaded(self.training) if self.unloaded else
                     identify(self.training, self.estimate_gravity))
        except ValueError as error:
            self.status = f"fit failed: {error}"
            raise
        self.training_residuals = [tuple(map(float, model.residual(p))) for p in self.training]
        force_index, torque_index = np.argmax(self.training_residuals, axis=0)
        force = self.training_residuals[force_index][0]
        torque = self.training_residuals[torque_index][1]
        if force > self.force_error or torque > self.torque_error:
            reason = (f"training residual exceeds limits: force {force:.3f} N at pose {force_index + 1}; "
                      f"torque {torque:.3f} N·m at pose {torque_index + 1}")
            self.status = f"fit failed: {reason}"
            raise ValueError(reason)
        self.model = model
        self.validation.clear()
        result = "unloaded bias" if self.unloaded else f"{model.mass:.4f} kg"
        self.status = f"fit ready: {result}; collect two independent validation poses"
        return model
