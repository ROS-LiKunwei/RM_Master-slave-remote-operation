import numpy as np
import pytest

from rm_contact_force_control.payload import GRAVITY, Identification, Payload, Pose, identify, load_payload, save_payload


MODEL = Payload(1.7, np.array([0.015, -0.03, 0.075]), np.array([0.3, -0.25, 0.1, 0.01, -0.02, 0.005]))
DIRECTIONS = [*np.eye(3), *-np.eye(3)]


def pose(direction):
    direction = np.asarray(direction, dtype=float)
    g = GRAVITY * direction / np.linalg.norm(direction)
    return Pose(g, MODEL.predict(g))


def test_identify_mass_com_bias_and_independent_pose(tmp_path):
    training = [pose(direction) for direction in DIRECTIONS]
    model = identify(training)
    assert model.mass == pytest.approx(MODEL.mass)
    assert model.com == pytest.approx(MODEL.com)
    assert model.bias == pytest.approx(MODEL.bias)
    check = [pose([1, 3, 4]), pose([-3, 1, 2])]
    for p in check:
        assert model.residual(p) == pytest.approx((0, 0), abs=1e-12)
    file = tmp_path / "calibration.json"
    save_payload(file, model, {"frame": "test"}, training, check)
    assert load_payload(file, {"frame": "test"}).com == pytest.approx(model.com)
    with pytest.raises(ValueError, match="sensor setup"):
        load_payload(file, {"frame": "other"})


def test_reject_unobservable_and_contaminated_fit():
    with pytest.raises(ValueError, match="insufficiently diverse"):
        identify([pose([1, 0, 0])] * 6)
    ident = Identification(3, 3, 0.5, 0.001, 0.1, 0.01)
    ident.training = [pose(d) for d in DIRECTIONS]
    ident.training[0].wrench[1] += 3
    with pytest.raises(ValueError, match="training residual.*at pose 1"):
        ident.fit()
    assert ident.status.startswith("fit failed")
    assert len(ident.training_residuals) == 6
    assert ident.model is None


def test_static_capture_rejects_motion_and_duplicates():
    ident = Identification(3, 3, 0.5, 0.001, 0.5, 0.06)
    wrench = pose([0, 0, -1]).wrench
    ident.start("training", 0.0)
    for i in range(3):
        ident.observe(i * 0.15, np.eye(3), np.array([i * 0.01, 0, 0]), wrench, 0.25, 0.03)
    assert not ident.training and "position changed" in ident.status
    for base in (1.0, 2.0):
        ident.start("training", base)
        for i in range(3):
            ident.observe(base + i * 0.15, np.eye(3), np.zeros(3), wrench, 0.25, 0.03)
    assert len(ident.training) == 1 and "new gravity direction" in ident.status


def test_fixed_base_estimates_gravity_and_load_with_tilt(tmp_path):
    rng = np.random.default_rng(17)
    gravity = GRAVITY * np.array([0.32, -0.44, -np.sqrt(1.0 - 0.32**2 - 0.44**2)])
    rotations = []
    for _ in range(8):
        matrix, _ = np.linalg.qr(rng.normal(size=(3, 3)))
        matrix[:, 0] *= np.linalg.det(matrix)
        rotations.append(matrix)
    poses = [Pose(rotation @ np.array([0.0, 0.0, -GRAVITY]),
                  MODEL.predict(rotation @ gravity), rotation) for rotation in rotations]

    fitted = identify(poses[:6], estimate_gravity=True)
    assert fitted.gravity_in_reference == pytest.approx(gravity)
    assert fitted.mass == pytest.approx(MODEL.mass)
    assert fitted.com == pytest.approx(MODEL.com)
    assert fitted.bias == pytest.approx(MODEL.bias)
    for sample in poses[6:]:
        assert fitted.residual(sample) == pytest.approx((0, 0), abs=1e-12)

    file = tmp_path / "tilted.json"
    source = {"estimate_base_gravity": True}
    save_payload(file, fitted, source, poses[:6], poses[6:])
    restored = load_payload(file, source)
    assert restored.gravity_in_reference == pytest.approx(gravity)
    assert restored.residual(poses[-1]) == pytest.approx((0, 0), abs=1e-12)


def test_fixed_base_rejects_rotation_around_only_one_axis():
    poses = []
    for a in np.linspace(0, np.pi, 6):
        c, s = np.cos(a), np.sin(a)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        g = rotation @ np.array([2.0, 1.0, -9.0])
        poses.append(Pose(g, MODEL.predict(g), rotation))
    with pytest.raises(ValueError, match="cannot resolve base gravity"):
        identify(poses, estimate_gravity=True)
