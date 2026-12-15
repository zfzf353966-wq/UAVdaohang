"""视觉几何、信息隔离、反馈状态和完整中断对照的独立验收。"""
import json
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation

from usv_navigation.vio import ClonedESKF, run_switching
from usv_navigation.visual_constraints import project, triangulate, feature_constraint

ROOT = Path(__file__).resolve().parents[1]


class VisualTests(unittest.TestCase):
    def setUp(self):
        self.sensors = json.loads((ROOT/'config/sensors.json').read_text())
        self.config = json.loads((ROOT/'config/filter.json').read_text())
        self.visual = json.loads((ROOT/'config/vio.json').read_text())
        self.camera = self.sensors['camera']
        self.clones = [{'p': np.array([.4*i, .05*i*i, 0.]),
                        'r': Rotation.from_euler('y', .01*i)} for i in range(4)]
        self.point = np.array([2., 1., 20.])
        self.pixels = [project(self.point, c, self.camera)[0] for c in self.clones]

    def test_projection_jacobians_finite_difference(self):
        clone = self.clones[2]
        uv, hf, hx, _ = project(self.point, clone, self.camera)
        eps = 1e-6
        numeric_f = np.empty((2, 3)); numeric_x = np.empty((2, 6))
        for i in range(3):
            numeric_f[:, i] = (project(self.point+np.eye(3)[i]*eps, clone, self.camera)[0]-uv)/eps
        for i in range(6):
            changed = {'p': clone['p'].copy(), 'r': clone['r']}
            if i < 3: changed['p'][i] += eps
            else: changed['r'] = changed['r']*Rotation.from_rotvec(np.eye(3)[i-3]*eps)
            numeric_x[:, i] = (project(self.point, changed, self.camera)[0]-uv)/eps
        np.testing.assert_allclose(hf, numeric_f, atol=2e-5)
        np.testing.assert_allclose(hx, numeric_x, atol=5e-5)

    def test_triangulation_and_monocular_scale_ambiguity(self):
        first, _ = triangulate(self.clones, self.pixels, self.camera, self.visual)
        np.testing.assert_allclose(first, self.point, atol=1e-8)
        scaled = [{'p': c['p']*2, 'r': c['r']} for c in self.clones]
        second, _ = triangulate(scaled, self.pixels, self.camera, self.visual)
        np.testing.assert_allclose(second, self.point*2, atol=1e-8)

    def test_pure_rotation_is_rejected(self):
        clones = [{'p': np.zeros(3), 'r': c['r']} for c in self.clones]
        pixels = [project(self.point, c, self.camera)[0] for c in clones]
        self.assertIsNone(triangulate(clones, pixels, self.camera, self.visual))

    def test_nullspace_preserves_global_gauges(self):
        r, h, _, null_error = feature_constraint(self.clones, self.pixels, self.point, self.camera, 39)
        self.assertLess(null_error, 1e-10)
        for axis in np.eye(3):
            delta = np.zeros(39)
            for i, clone in enumerate(self.clones): delta[15+6*i:18+6*i] = axis
            np.testing.assert_allclose(h@delta, 0, atol=1e-10)
            for i, clone in enumerate(self.clones):
                delta[15+6*i:18+6*i] = np.cross(axis, clone['p'])
                delta[18+6*i:21+6*i] = clone['r'].inv().apply(axis)
            np.testing.assert_allclose(h@delta, 0, atol=1e-10)
        delta = np.zeros(39)
        for i, clone in enumerate(self.clones): delta[15+6*i:18+6*i] = clone['p']
        np.testing.assert_allclose(h@delta, 0, atol=1e-10)

    def test_feedback_keeps_posterior_position_and_clone_relative_position(self):
        f = ClonedESKF(self.config, self.sensors, self.visual)
        f.add_camera(0, {}); f.add_camera(.5, {})
        f.mean[:3] = [50, -20, 5]
        f.mean[15:18] = f.mean[:3]+[.1, 0, 0]
        f.mean[21:24] = f.mean[:3]+[.2, 0, 0]
        posterior = f.p+f.mean[:3]
        relative = f.clones[1]['p']+f.mean[21:24]-f.clones[0]['p']-f.mean[15:18]
        f.feedback(.02)
        np.testing.assert_allclose(f.p+f.mean[:3], posterior, atol=1e-12)
        np.testing.assert_allclose(f.clones[1]['p']-f.clones[0]['p'], relative, atol=1e-12)
        self.assertLessEqual(np.linalg.norm(f.position_feedback), .0400000001)
        self.assertGreaterEqual(np.linalg.eigvalsh(f.P).min(), -1e-10)

    def test_estimator_does_not_open_truth_or_landmark_files(self):
        imu = {k: v[:101] for k, v in dict(np.load(ROOT/'outputs/step2/measurements/imu.npz')).items()}
        gnss = {k: v[:3] for k, v in dict(np.load(ROOT/'outputs/step2/measurements/gnss.npz')).items()}
        camera = dict(np.load(ROOT/'outputs/step2/measurements/camera.npz'))
        with patch('numpy.load', side_effect=AssertionError('Estimator attempted file access')), \
             patch('builtins.open', side_effect=AssertionError('Estimator attempted file access')):
            result, _, _ = run_switching(imu, gnss, camera, self.config, self.sensors, self.visual)
        self.assertEqual(len(result['time_s']), 101)

    def test_independent_feedback_limits_do_not_starve_attitude(self):
        config = dict(self.visual, smooth_velocity_attitude=True,
            velocity_feedback_time_constant_s=.1, attitude_feedback_time_constant_s=.1,
            maximum_velocity_feedback_mps2=2., maximum_attitude_feedback_degps=2.)
        f = ClonedESKF(self.config, self.sensors, config)
        f.add_camera(0., {})
        f.mean[:3] = [10000, 0, 0]
        f.mean[3:6] = [2, 0, 0]
        f.mean[6:9] = [0, .01, 0]
        f.mean[15:18] = f.mean[:3]
        f.mean[18:21] = f.clones[0]['r'].inv().apply(f.r.apply(f.mean[6:9]))
        posterior = f.p+f.mean[:3]
        f.feedback(.02)
        np.testing.assert_allclose(f.p+f.mean[:3], posterior, atol=1e-10)
        self.assertAlmostEqual(np.linalg.norm(f.velocity_feedback), .04)
        self.assertAlmostEqual(np.rad2deg(np.linalg.norm(f.attitude_feedback)), .04)
        self.assertGreater(np.linalg.norm(f.attitude_feedback), 1e-4)
        self.assertGreaterEqual(np.linalg.eigvalsh(f.P).min(), -1e-10)


class FullExperimentTests(unittest.TestCase):
    def test_visual_improvement_both_outages(self):
        summary = json.loads((ROOT/'outputs/step4/summary.json').read_text())
        for item in summary['visual_improvement']:
            self.assertGreater(item['rmse_reduction_vs_smooth_inertial_percent'], 40)
            self.assertGreater(item['incremental_drift_reduction_percent'], 40)

    def test_switches_continuous_and_no_gnss_injection_during_outages(self):
        d = dict(np.load(ROOT/'outputs/step4/switching_vio.npz'))
        self.assertLessEqual(np.linalg.norm(d['position_feedback_m'], axis=1).max(), .0400000001)
        self.assertEqual(d['gnss_updated'].sum(), 481)
        for begin, end in [(180, 240), (420, 480)]:
            mask = (d['time_s'] >= begin) & (d['time_s'] < end)
            self.assertFalse(d['gnss_updated'][mask].any())
            self.assertGreater(d['visual_updated'][mask].sum(), 20)
        self.assertLess(np.linalg.norm(np.diff(d['position_enu_m'], axis=0), axis=1).max(), .2)

    def test_camera_failure_falls_back_without_visual_updates(self):
        d = dict(np.load(ROOT/'outputs/step4/vision_dropout.npz'))
        mask = (d['time_s'] >= 190) & (d['time_s'] < 230)
        self.assertFalse(d['visual_updated'][mask].any())
        self.assertTrue(np.all(d['mode'][mask] == 3))


if __name__ == '__main__':
    unittest.main()
