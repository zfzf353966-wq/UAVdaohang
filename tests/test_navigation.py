"""独立检查惯导积分、误差状态雅可比和量测更新。"""
import json
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from usv_navigation.navigation import INS, ESKF, run_navigation

ROOT = Path(__file__).resolve().parents[1]


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT/'config/filter.json').read_text())
        self.sensors = json.loads((ROOT/'config/sensors.json').read_text())

    def test_stationary_gravity_compensation(self):
        ins = INS(self.config)
        for _ in range(1000):
            ins.propagate(np.zeros(3), np.array([0, 0, 9.80665]), .02)
        np.testing.assert_allclose(ins.p, self.config['initial_position_enu_m'], atol=1e-10)
        np.testing.assert_allclose(ins.v, 0, atol=1e-10)

    def test_error_dynamics_against_finite_difference(self):
        omega = np.array([.02, -.03, .01]); force = np.array([.2, -.1, 9.75])
        dt, epsilon = 1e-4, 1e-6
        base = INS(self.config); base.r = Rotation.from_euler('xyz', [.1, -.05, .2])
        F, _ = ESKF.error_matrices(base.r.as_matrix(), omega, force)
        nominal = INS(self.config); nominal.r = base.r
        nominal.propagate(omega, force, dt)
        jacobian = np.empty((15, 15))
        for i in range(15):
            delta = np.eye(15)[i]*epsilon
            perturbed = INS(self.config)
            perturbed.p += delta[:3]; perturbed.v += delta[3:6]
            perturbed.r = base.r*Rotation.from_rotvec(delta[6:9])
            perturbed.ba += delta[9:12]; perturbed.bg += delta[12:15]
            perturbed.propagate(omega, force, dt)
            error = np.r_[perturbed.p-nominal.p, perturbed.v-nominal.v,
                          (nominal.r.inv()*perturbed.r).as_rotvec(),
                          perturbed.ba-nominal.ba, perturbed.bg-nominal.bg]
            jacobian[:, i] = error/epsilon
        np.testing.assert_allclose(jacobian, np.eye(15)+F*dt, atol=1e-7)

    def test_position_update_reduces_innovation_and_preserves_covariance(self):
        f = ESKF(self.config, self.sensors['imu'], self.sensors['gnss'])
        z = np.array([5., -3., 2.])
        before = np.linalg.norm(z-f.p)
        f.update_gnss(z)
        self.assertLess(np.linalg.norm(z-f.p), before)
        np.testing.assert_allclose(f.P, f.P.T, atol=1e-12)
        self.assertGreaterEqual(np.linalg.eigvalsh(f.P).min(), -1e-12)

    def test_noiseless_full_trajectory(self):
        with np.load(ROOT/'outputs/step2/truth/imu_components.npz') as d:
            imu = {'time_s': d['time_s'], 'gyro_radps': d['gyro_ideal_radps'],
                   'specific_force_mps2': d['specific_force_ideal_mps2']}
        gnss = {'time_s': np.array([]), 'position_enu_m': np.empty((0, 3)), 'valid': np.array([], dtype=bool)}
        result = run_navigation(imu, gnss, self.config, self.sensors, False)
        p = np.load(ROOT/'outputs/step1/truth.npz')['position_enu_m']
        maximum = np.linalg.norm(result['position_enu_m']-p, axis=1).max()
        self.assertLess(maximum, .1, f'Noiseless mechanization drift: {maximum} m')

    def test_saved_filter_never_updates_during_outages(self):
        with np.load(ROOT/'outputs/step3/gnss_ins.npz') as d:
            t = d['time_s']; updated = d['gnss_updated']
            self.assertEqual(updated.sum(), 481)
            for begin, end in [(180, 240), (420, 480)]:
                self.assertFalse(updated[(t >= begin) & (t < end)].any())


if __name__ == '__main__':
    unittest.main()
