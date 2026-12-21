"""Six-axis wrench conditioning and feedback health, independent of ROS."""

from dataclasses import dataclass
from enum import Enum
import math

import numpy as np


class Phase(Enum):
    UNCALIBRATED = "uncalibrated"
    CALIBRATING = "calibrating"
    FREE = "free"
    FAULT = "fault"


@dataclass(frozen=True)
class Settings:
    cutoff_hz: float = 15.0
    timeout_s: float = 0.10
    tare_samples: int = 100
    tare_force_std_n: float = 0.25
    tare_torque_std_nm: float = 0.03
    hard_force_n: float = 200.0
    hard_torque_nm: float = 7.0
    max_raw_axis_force_n: float = 200.0
    max_raw_axis_torque_nm: float = 7.0

    def __post_init__(self):
        if not all(math.isfinite(value) and value > 0 for value in vars(self).values()) or self.tare_samples < 2:
            raise ValueError("Invalid wrench filtering, tare, or overload settings")


class WrenchProcessor:
    def __init__(self, settings):
        self.cfg = settings
        self.phase = Phase.UNCALIBRATED
        self.reason = ""
        self.bias = None
        self.samples = []
        self.filtered = None
        self.last_t = None
        self.phase_since = 0.0

    def start_tare(self, now):
        self.phase = Phase.CALIBRATING
        self.reason = ""
        self.bias = self.filtered = None
        self.last_t = None
        self.phase_since = now
        self.samples.clear()

    def set_calibrated_bias(self, bias):
        self.start_tare(0.0)
        self.bias = np.asarray(bias, dtype=float).copy()
        self.phase = Phase.FREE

    def fault(self, reason):
        if self.phase is not Phase.FAULT:
            self.phase = Phase.FAULT
            self.reason = reason

    def watchdog(self, now):
        last = self.phase_since if self.phase is Phase.CALIBRATING and self.last_t is None else self.last_t
        if last is not None and now - last > self.cfg.timeout_s:
            self.fault("wrench feedback timeout")

    def step(self, now, raw, compensated, wrench_in_control):
        """Filter in the control frame after removing the bias in the sensor frame."""
        cfg = self.cfg
        raw, compensated = np.asarray(raw), np.asarray(compensated)
        if (raw.shape != (6,) or compensated.shape != (6,) or
                not np.isfinite(raw).all() or not np.isfinite(compensated).all()):
            self.fault("invalid wrench sample")
            return
        if (np.max(np.abs(raw[:3])) >= cfg.max_raw_axis_force_n or
                np.max(np.abs(raw[3:])) >= cfg.max_raw_axis_torque_nm):
            self.fault("raw wrench limit")
            return
        self.watchdog(now)
        if self.phase in (Phase.FAULT, Phase.UNCALIBRATED):
            return
        dt = 0.0 if self.last_t is None else now - self.last_t
        if dt < 0 or (self.last_t is not None and dt == 0):
            self.fault("non-increasing feedback time")
            return
        self.last_t = now
        if self.phase is Phase.CALIBRATING:
            self.samples.append(compensated.copy())
            if len(self.samples) == cfg.tare_samples:
                noise = np.std(self.samples, axis=0)
                if max(noise[:3]) > cfg.tare_force_std_n or max(noise[3:]) > cfg.tare_torque_std_nm:
                    self.fault("tare unstable")
                else:
                    self.bias = np.mean(self.samples, axis=0)
                    self.phase = Phase.FREE
                self.samples.clear()
            return
        wrench = wrench_in_control(compensated - self.bias)
        if not np.isfinite(wrench).all():
            self.fault("non-finite transformed wrench")
            return
        if (np.linalg.norm(wrench[:3]) >= cfg.hard_force_n
                or np.linalg.norm(wrench[3:]) >= cfg.hard_torque_nm):
            self.fault("hard wrench limit")
            return
        alpha = math.tau * cfg.cutoff_hz * dt / (1.0 + math.tau * cfg.cutoff_hz * dt)
        first = self.filtered is None
        self.filtered = wrench.copy() if first else self.filtered + alpha * (wrench - self.filtered)
