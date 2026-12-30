"""使用已知比例及独立姿态验证回归，所有输入均离线合成。"""
import sys
import unittest
from pathlib import Path

import numpy as np
import pinocchio as pin

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from identify_gravity import identify, cluster
from gravity_direction import estimate, G


class IdentificationTest(unittest.TestCase):
    def test_direction(self):
        path = Path(__file__).resolve()
        model = pin.buildModelFromUrdf(str(path.parents[2]/'rm_ground_master_description/urdf/ground_master.urdf'))
        data = model.createData()
        q = np.loadtxt(path.with_name('gravity_poses.csv'), delimiter=',', skiprows=1,
                       usecols=range(1, 7))
        offset = np.array([0., 0., 0., 0., 0., 1.57])
        cfg = dict(gravity_in_base_m_s2=[0., 0., -G], gravity_model_joint_directions=[1]*6,
                   gravity_model_joint_offsets_rad=offset)
        def torques(angles):
            return np.array([pin.computeGeneralizedGravity(model, data, a+offset).copy()
                             for a in angles])
        held = q.copy()
        for _ in range(25):
            held = q-torques(held)/30
        nominal = torques(held)
        actual = np.array([.22, -.28, -np.sqrt(G**2-.22**2-.28**2)])
        model.gravity.linear = actual
        effort = torques(held)*[1., .73, .89, .86, .84, 1.]
        model.gravity.linear = np.array(cfg['gravity_in_base_m_s2'])
        rows = np.hstack((held, nominal, effort+np.random.default_rng(42).normal(0,.01,effort.shape)))
        result = estimate(model, cfg, rows[:16], rows[16:])
        print('synthetic', result)
        self.assertEqual(result['status'], 'offline_candidate')
        np.testing.assert_allclose(result['fitted_m_s2'], actual, atol=.03)
        axes = identify(rows[:16], rows[16:], [1., .8, .8, 1., 1., 1.], 1.)
        for j, scale in enumerate([.73, .89, .86, .84], 2):
            self.assertAlmostEqual(axes[f'J{j}']['candidate_scale'], scale, delta=.02)
        for j in ('J1', 'J6'):
            self.assertEqual(axes[j]['status'], 'insufficient_excitation')
        rows[:, 12:] = nominal
        self.assertEqual(estimate(model, cfg, rows[:16], rows[16:])['status'],
                         'retain_current_direction')
        rows[:, 0] = 0
        self.assertEqual(estimate(model, cfg, rows[:16], rows[16:])['status'],
                         'check_mount_and_J1_span')
        self.assertEqual(estimate(model, cfg, rows[:1], rows[16:])['status'],
                         'insufficient_poses')

    def test_scales(self):
        urdf = Path(__file__).resolve().parents[2]/'rm_ground_master_description/urdf/ground_master.urdf'
        model = pin.buildModelFromUrdf(str(urdf))
        data = model.createData()
        rng = np.random.default_rng(42)
        q = rng.uniform(-.75, .75, (30, 6))
        g = np.array([pin.computeGeneralizedGravity(model, data, a).copy() for a in q])
        tau = g*[1., .73, .89, 1., 1., 1.] + rng.normal(0., .01, g.shape)
        rows = np.hstack((q, g, tau))
        scales = [1., .8, .8, 1., 1., 1.]
        result = identify(rows[:20], rows[20:], scales, 1.)
        for axis, expected in [('J2', .73), ('J3', .89)]:
            print(axis, result[axis])
            self.assertAlmostEqual(result[axis]['candidate_scale'], expected, delta=.01)
        self.assertEqual(result['J1']['status'], 'insufficient_excitation')
        repeated = cluster(np.repeat(rows[:1], 100, axis=0))
        self.assertEqual(len(repeated), 1)
        self.assertEqual(identify(repeated, rows[20:], scales, 1.)['J2']['status'], 'insufficient_poses')
        rows[20:, 13] = -rows[20:, 13]
        self.assertEqual(identify(rows[:20], rows[20:], scales, 1.)['J2']['status'], 'rejected')


if __name__ == '__main__':
    unittest.main()
