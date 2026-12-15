"""模型边界和独立数据验收，不启动导航估计器。"""
import json
from pathlib import Path
import unittest

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from usv_navigation.sensors import gauss_markov, project, unoccluded

ROOT = Path(__file__).resolve().parents[1]


class GeometryTests(unittest.TestCase):
    def test_occluder_and_endpoint_wall(self):
        camera = np.array([0., 0, 0])
        low = np.array([[5., -1, -1]]); high = np.array([[6., 1, 1]])
        points = np.array([[4., 0, 0], [5., 0, 0], [8., 0, 0], [8., 4, 0], [8., -4, 0]])
        np.testing.assert_array_equal(unoccluded(camera, points, low, high),
                                      [True, True, False, True, True])

    def test_distortion_against_opencv(self):
        c = json.loads((ROOT/'config/sensors.json').read_text())['camera']
        p = np.array([[1., 2, 10], [-4., 1, 12], [0., 0, 5], [3., -2, 8]])
        k = np.array([[c['fx_px'], 0, c['cx_px']], [0, c['fy_px'], c['cy_px']], [0, 0, 1.]])
        uv, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), k,
                                  np.array(c['distortion_k1_k2_p1_p2_k3']))
        np.testing.assert_allclose(project(p, c), uv.reshape(-1, 2), atol=1e-10)

    def test_gm_stationary_distribution_and_correlation(self):
        values = gauss_markov(np.random.default_rng(77), 200000, 1, [1, 2, 3], 20)
        np.testing.assert_allclose(values.std(axis=0), [1, 2, 3], rtol=0.03)
        correlations = [np.corrcoef(values[:-1, k], values[1:, k])[0, 1] for k in range(3)]
        np.testing.assert_allclose(correlations, np.exp(-1/20), atol=0.004)


class SavedDatasetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.out = ROOT/'outputs/step2'
        cls.c = json.loads((cls.out/'config_used.json').read_text())

    def test_clocks_and_outages(self):
        for file, field, hz, count in [('imu.npz', 'time_s', 50, 30001),
                                       ('gnss.npz', 'time_s', 1, 601),
                                       ('camera.npz', 'frame_time_s', 10, 6001)]:
            with np.load(self.out/'measurements'/file) as data:
                t = data[field]
                self.assertEqual(len(t), count)
                np.testing.assert_allclose(np.diff(t), 1/hz, atol=1e-10)
                self.assertEqual(t[0], 0); self.assertEqual(t[-1], 600)
                if file == 'gnss.npz':
                    expected = ~(((t >= 180) & (t < 240)) | ((t >= 420) & (t < 480)))
                    np.testing.assert_array_equal(data['valid'], expected)
                    self.assertTrue(np.isnan(data['position_enu_m'][~expected]).all())

    def test_saved_camera_reprojects_with_opencv(self):
        c = self.c['camera']
        data = np.load(self.out/'measurements/camera.npz')
        truth = np.load(ROOT/'outputs/step1/truth.npz')
        points = np.load(self.out/'truth/landmarks.npz')['position_enu_m']
        frame_ids = data['observation_frame_index']; landmark_ids = data['landmark_id']
        self.assertEqual(len(frame_ids), int(data['feature_count'].sum()))
        self.assertTrue(np.all(np.diff(frame_ids) >= 0))
        self.assertTrue(np.all((landmark_ids >= 0) & (landmark_ids < len(points))))
        k = np.array([[c['fx_px'], 0, c['cx_px']], [0, c['fy_px'], c['cy_px']], [0, 0, 1.]])
        residuals = []
        for frame in [0, 300, 1800, 2100, 2399, 4200, 4500, 4799, 5400]:
            selected = np.flatnonzero(frame_ids == frame)
            index = frame*5
            rb = Rotation.from_quat(truth['quaternion_xyzw_body_to_enu'][index]).as_matrix()
            rc = rb @ c['rotation_camera_to_body']
            position = truth['position_enu_m'][index]+rb @ c['translation_body_m']
            uv, _ = cv2.projectPoints(points[landmark_ids[selected]], Rotation.from_matrix(rc.T).as_rotvec(),
                                      -rc.T @ position, k, np.array(c['distortion_k1_k2_p1_p2_k3']))
            residuals.append(data['pixel_uv'][selected]-uv.reshape(-1, 2))
        residuals = np.vstack(residuals)
        np.testing.assert_allclose(residuals.std(axis=0), c['pixel_noise_sigma'], rtol=0.04)
        self.assertTrue(np.all(np.abs(residuals.mean(axis=0)) < 0.04))


if __name__ == '__main__':
    unittest.main()
