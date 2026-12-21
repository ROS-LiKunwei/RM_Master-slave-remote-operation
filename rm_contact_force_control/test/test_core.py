from dataclasses import replace
import math

import numpy as np

from rm_contact_force_control.core import Phase, Settings, WrenchProcessor


def arm():
    processor = WrenchProcessor(replace(Settings(), tare_samples=5))
    processor.start_tare(0.0)
    for index in range(1, 6):
        push(processor, index * 0.01)
    return processor


def push(processor, now, force=(0, 0, 0), torque=(0, 0, 0)):
    sample = [*force, *torque]
    processor.step(now, sample, sample, lambda value: value)


def test_filters_all_components_after_sensor_bias_and_rotation():
    processor = arm()
    processor.set_calibrated_bias([1, 2, 3, 0.1, 0.2, 0.3])
    compensated = np.array([3, 5, 7, 0.3, 0.6, 0.9])
    rotated = np.array([3, 4, 2, 0.4, 0.6, 0.2])
    def transform(value):
        return value[[1, 2, 0, 4, 5, 3]]

    processor.step(0.06, compensated, compensated, transform)
    assert processor.phase is Phase.FREE
    assert np.allclose(processor.filtered, rotated)
    next_compensated = compensated + [1, 2, 3, 0.1, 0.2, 0.3]
    processor.step(0.07, next_compensated, next_compensated, transform)
    alpha = math.tau * processor.cfg.cutoff_hz * 0.01
    expected_delta = np.array([2, 3, 1, 0.2, 0.3, 0.1])
    assert np.allclose(processor.filtered, rotated + alpha / (1 + alpha) * expected_delta)


def test_overload_and_timeout_latch():
    processor = arm()
    push(processor, 0.06, force=(160, 120, 0))
    assert processor.phase is Phase.FAULT and processor.reason == "hard wrench limit"
    push(processor, 0.07)
    assert processor.phase is Phase.FAULT

    processor = arm()
    push(processor, 0.06, torque=(3, 4, 5))
    assert processor.phase is Phase.FAULT and processor.reason == "hard wrench limit"

    processor = arm()
    processor.watchdog(0.151)
    assert processor.phase is Phase.FAULT and processor.reason == "wrench feedback timeout"


def test_raw_axis_limits_match_sensor_rating():
    for force, torque in (((0, 0, -200), (0, 0, 0)), ((0, 0, 0), (0, -7, 0))):
        processor = arm()
        push(processor, 0.06, force=(0, 0, -20), torque=(0, 0, 2))
        assert processor.phase is Phase.FREE
        push(processor, 0.07, force, torque)
        assert processor.phase is Phase.FAULT and processor.reason == "raw wrench limit"


def test_bad_tare_and_invalid_sample():
    processor = arm()
    processor.start_tare(1.0)
    for index in range(1, 6):
        push(processor, 1 + index * 0.01, force=(0, 0, (-1) ** index))
    assert processor.phase is Phase.FAULT and processor.reason == "tare unstable"
    processor.start_tare(2.0)
    push(processor, 2.01, force=(0, 0, float("nan")))
    assert processor.phase is Phase.FAULT and processor.reason == "invalid wrench sample"
    processor.start_tare(3.0)
    processor.watchdog(3.2)
    assert processor.phase is Phase.FAULT
