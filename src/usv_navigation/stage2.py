"""第二步：三类传感器量测、静止 Allan 分析和可重复的定量检查。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from .stage1 import ROOT
from .sensors import (imu_errors, gauss_markov, overlapping_allan, allan_theory,
                      make_landmarks, observe_frame)


def csv_write(path, fields, data):
    with path.open('w') as f:
        w = csv.writer(f); w.writerow(fields); w.writerows(data)


def generate_imu(truth, config, out, rng):
    t = truth['time_s']; dt = t[1]-t[0]
    rot = Rotation.from_quat(truth['quaternion_xyzw_body_to_enu'])
    g = np.array([0, 0, -config['gravity_mps2']])
    ideal_a = rot.inv().apply(truth['acceleration_enu_mps2']-g)
    ideal_g = truth['angular_velocity_body_radps']
    eg, ea, bg, ba, wg, wa = imu_errors(rng, len(t), dt, config)
    np.savez_compressed(out/'measurements/imu.npz', time_s=t, gyro_radps=ideal_g+eg,
                        specific_force_mps2=ideal_a+ea)
    csv_write(out/'measurements/imu.csv', ['time_s', 'gx_radps', 'gy_radps', 'gz_radps',
              'fx_mps2', 'fy_mps2', 'fz_mps2'], np.column_stack((t, ideal_g+eg, ideal_a+ea)))
    np.savez_compressed(out/'truth/imu_components.npz', time_s=t, gyro_ideal_radps=ideal_g,
                        specific_force_ideal_mps2=ideal_a, gyro_bias_radps=bg, accel_bias_mps2=ba)
    sg = np.deg2rad(config['gyro_white_density_degps_sqrt_hz'])/np.sqrt(dt)
    sa = config['accel_white_density_mps2_sqrt_hz']/np.sqrt(dt)
    ratio_g, ratio_a = np.std(wg, axis=0)/sg, np.std(wa, axis=0)/sa
    assert np.all(np.abs(ratio_g-1) < 0.03) and np.all(np.abs(ratio_a-1) < 0.03)
    # Independent inverse model check: R_nb f_b + g recovers navigation acceleration.
    recovered = rot.apply(ideal_a)+g
    assert np.max(np.abs(recovered-truth['acceleration_enu_mps2'])) < 1e-10
    fig, axes = plt.subplots(2, 1, figsize=(12, 6), constrained_layout=True)
    axes[0].plot(t, eg*180/np.pi, linewidth=0.4)
    axes[0].set(ylabel='Gyro error (deg/s)', title='IMU measurement error: bias + GM + white')
    axes[1].plot(t, ea, linewidth=0.4)
    axes[1].set(xlabel='Time (s)', ylabel='Accelerometer error (m/s²)')
    fig.savefig(out/'imu_errors.png', dpi=130); plt.close(fig)
    return {'samples': len(t), 'gyro_white_std_ratio_xyz': ratio_g.tolist(),
            'accel_white_std_ratio_xyz': ratio_a.tolist(), 'inverse_model_check': 'passed'}


def generate_gnss(truth, scenario, config, out, rng):
    stride = int(scenario['imu_hz']/scenario['gnss_hz'])
    t = truth['time_s'][::stride]; p = truth['position_enu_m'][::stride]
    multipath = gauss_markov(rng, len(t), 1/scenario['gnss_hz'],
                            config['multipath_sigma_enu_m'], config['multipath_correlation_s'])
    white = rng.normal(size=p.shape)*config['white_sigma_enu_m']
    observed = p+multipath+white
    valid = np.ones(len(t), dtype=bool)
    for begin, end in scenario['gnss_outages_s']:
        valid[(t >= begin) & (t < end)] = False
    observed[~valid] = np.nan
    assert (~valid).sum() == 120
    assert np.isfinite(observed[valid]).all() and np.isnan(observed[~valid]).all()
    np.savez_compressed(out/'measurements/gnss.npz', time_s=t, position_enu_m=observed, valid=valid)
    csv_write(out/'measurements/gnss.csv', ['time_s', 'east_m', 'north_m', 'up_m', 'valid'],
              np.column_stack((t, observed, valid.astype(int))))
    np.savez_compressed(out/'truth/gnss_components.npz', time_s=t, position_enu_m=p,
                        multipath_enu_m=multipath, white_enu_m=white)
    fig, ax = plt.subplots(figsize=(12, 4), constrained_layout=True)
    ax.plot(t, observed-p, linewidth=0.8)
    for begin, end in scenario['gnss_outages_s']:
        ax.axvspan(begin, end, color='red', alpha=0.12)
    ax.set(xlabel='Time (s)', ylabel='GNSS measurement error (m)', title='ENU GNSS: multipath + white; red = invalid')
    ax.legend(['East', 'North', 'Up'])
    fig.savefig(out/'gnss_errors.png', dpi=140); plt.close(fig)
    return {'epochs': len(t), 'valid_epochs': int(valid.sum()), 'invalid_epochs': int((~valid).sum()),
            'measurement_3d_rmse_m': float(np.sqrt(np.mean(np.sum((observed[valid]-p[valid])**2, axis=1))))}


def generate_camera(truth, scenario, config, city, out, rng):
    points, normals, owners = make_landmarks(city, config['landmark_spacing_m'])
    centers = np.array([b['center'] for b in city]); sizes = np.array([b['size'] for b in city])
    bounds = (centers-sizes/2, centers+sizes/2)
    np.savez_compressed(out/'truth/landmarks.npz', position_enu_m=points, normal_enu=normals, building_id=owners)
    stride = int(scenario['imu_hz']/scenario['camera_hz'])
    t = truth['time_s'][::stride]
    positions = truth['position_enu_m'][::stride]
    rotations = Rotation.from_quat(truth['quaternion_xyzw_body_to_enu'][::stride]).as_matrix()
    counts, shared, rows, pixels, residuals = [], [], [], [], []
    previous = np.array([], dtype=int)
    snapshots = {}
    for frame, (pos, rot) in enumerate(zip(positions, rotations)):
        ids, uv = observe_frame(pos, rot, points, normals, bounds, config)
        noise = rng.normal(0, config['pixel_noise_sigma'], size=uv.shape)
        observed = uv+noise
        assert np.all(observed[:, 0] >= 0) and np.all(observed[:, 0] < config['width_px'])
        assert np.all(observed[:, 1] >= 0) and np.all(observed[:, 1] < config['height_px'])
        rows.append(np.column_stack((np.full(len(ids), frame), ids)))
        pixels.append(observed); residuals.append(noise)
        counts.append(len(ids)); shared.append(len(np.intersect1d(ids, previous)))
        previous = ids
        if frame in [300, 2100, 4500, 5900]:
            snapshots[frame] = (ids, uv, observed)
        if frame % 1500 == 0:
            print(f'Camera: {frame}/{len(t)-1} frames, {len(ids)} visible features', flush=True)
    rows, pixels, residuals = np.vstack(rows).astype(np.int32), np.vstack(pixels), np.vstack(residuals)
    counts, shared = np.array(counts), np.array(shared)
    std = residuals.std(axis=0)
    assert np.all(np.abs(std/config['pixel_noise_sigma']-1) < 0.02)
    for begin, end in scenario['gnss_outages_s']:
        mask = (t >= begin) & (t < end)
        assert counts[mask].min() >= 20 and shared[mask].min() >= 15
    np.savez_compressed(out/'measurements/camera.npz', frame_time_s=t,
                        observation_frame_index=rows[:, 0], landmark_id=rows[:, 1],
                        pixel_uv=pixels, feature_count=counts, shared_with_previous=shared)
    csv_write(out/'measurements/camera_frames.csv', ['frame_index', 'time_s', 'features', 'shared_with_previous'],
              np.column_stack((np.arange(len(t)), t, counts, shared)))
    # Pixel observations in compressed NPZ avoid a very large redundant text file.
    fig, ax = plt.subplots(figsize=(12, 4), constrained_layout=True)
    ax.plot(t, counts, label='Visible'); ax.plot(t, shared, label='Shared with previous')
    for begin, end in scenario['gnss_outages_s']:
        ax.axvspan(begin, end, color='red', alpha=0.12)
    ax.set(xlabel='Time (s)', ylabel='Feature count', title='Single forward camera / geometric visibility and occlusion')
    ax.legend(); fig.savefig(out/'camera_feature_counts.png', dpi=140); plt.close(fig)
    fig, axes = plt.subplots(2, 2, figsize=(11, 8), constrained_layout=True)
    for ax, (frame, (ids, ideal, observed)) in zip(axes.flat, snapshots.items()):
        ax.scatter(observed[:, 0], observed[:, 1], s=6)
        ax.set(xlim=(0, config['width_px']), ylim=(config['height_px'], 0),
               title=f't={t[frame]:.1f}s, features={len(ids)}', xlabel='u (px)', ylabel='v (px)')
    fig.savefig(out/'camera_frames.png', dpi=140); plt.close(fig)
    return {'frames': len(t), 'landmarks': len(points), 'pixel_observations': len(rows),
            'pixel_noise_std_uv': std.tolist(), 'min_features': int(counts.min()),
            'median_features': float(np.median(counts)),
            'outages': [{'begin_s': b, 'end_s': e,
                         'min_features': int(counts[(t >= b) & (t < e)].min()),
                         'min_shared': int(shared[(t >= b) & (t < e)].min())}
                        for b, e in scenario['gnss_outages_s']]}


def stationary_allan(scenario, c, out, rng):
    dt = 1/scenario['imu_hz']; count = int(c['stationary_duration_s']/dt)+1
    eg, ea, bg, ba, wg, wa = imu_errors(rng, count, dt, c)
    gyro = eg; accel = ea+np.array([0, 0, c['gravity_mps2']])
    # This is a separate stationary experiment, not a section of the flight trajectory.
    np.savez_compressed(out/'measurements/imu_stationary.npz', time_s=np.arange(count)*dt,
                        gyro_radps=gyro, specific_force_mps2=accel)
    tau, adev = overlapping_allan(np.column_stack((gyro, accel)), dt)
    theoretical_g = allan_theory(tau, np.deg2rad(c['gyro_white_density_degps_sqrt_hz']),
                                 np.deg2rad(c['gyro_gm_sigma_degph']/3600), c['gyro_gm_correlation_s'])
    theoretical_a = allan_theory(tau, c['accel_white_density_mps2_sqrt_hz'],
                                 c['accel_gm_sigma_mps2'], c['accel_gm_correlation_s'])
    np.savez_compressed(out/'allan.npz', tau_s=tau, deviation=adev,
                        gyro_theory_radps=theoretical_g, accel_theory_mps2=theoretical_a)
    csv_write(out/'allan.csv', ['tau_s', 'gyro_x_radps', 'gyro_y_radps', 'gyro_z_radps',
              'accel_x_mps2', 'accel_y_mps2', 'accel_z_mps2', 'gyro_theory_radps', 'accel_theory_mps2'],
              np.column_stack((tau, adev, theoretical_g, theoretical_a)))
    check = tau <= 100
    ratios = adev[check]/np.column_stack([theoretical_g]*3+[theoretical_a]*3)[check]
    assert np.all((ratios > 0.65) & (ratios < 1.45)), 'Allan curve deviates excessively from white+GM model'
    short = tau <= 0.5
    slopes = [float(np.polyfit(np.log10(tau[short]), np.log10(adev[short, i]), 1)[0]) for i in range(6)]
    assert np.all((np.array(slopes) > -0.6) & (np.array(slopes) < -0.35))
    fig, axes = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
    for offset, theory, ax, unit in [(0, theoretical_g, axes[0], 'rad/s'), (3, theoretical_a, axes[1], 'm/s²')]:
        ax.loglog(tau, adev[:, offset:offset+3]); ax.loglog(tau, theory, 'k--', linewidth=2)
        ax.set(xlabel='Averaging time (s)', ylabel=f'Allan deviation ({unit})')
        ax.grid(which='both', alpha=0.2); ax.legend(['X', 'Y', 'Z', 'White + GM theory'])
    axes[0].set_title('Stationary gyroscope'); axes[1].set_title('Stationary accelerometer')
    fig.savefig(out/'allan.png', dpi=150); plt.close(fig)
    return {'stationary_duration_s': c['stationary_duration_s'], 'stationary_samples': count,
            'short_tau_log_slopes_gyro_xyz_accel_xyz': slopes,
            'theory_ratio_range_tau_le_100s': [float(ratios.min()), float(ratios.max())],
            'validation': 'passed', 'note': 'finite-duration Allan analysis validates noise model, not constant bias or a flicker-noise plateau'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'config/sensors.json')
    args = parser.parse_args()
    c = json.loads(args.config.read_text())
    scenario = json.loads((ROOT/'outputs/step1/config_used.json').read_text())
    if scenario != json.loads((ROOT/'config/scenario.json').read_text()):
        raise ValueError('Scenario changed: rerun scripts/run_step1.sh before step 2')
    assert 0.5 <= c['camera']['pixel_noise_sigma'] <= 1
    assert np.allclose(np.array(c['camera']['rotation_camera_to_body']).T @
                       np.array(c['camera']['rotation_camera_to_body']), np.eye(3))
    assert np.linalg.det(c['camera']['rotation_camera_to_body']) > 0
    out = ROOT/'outputs/step2'
    for folder in ['measurements', 'truth']:
        (out/folder).mkdir(parents=True, exist_ok=True)
    truth = np.load(ROOT/'outputs/step1/truth.npz')
    city = json.loads((ROOT/'outputs/step1/buildings.json').read_text())
    streams = [np.random.default_rng(s) for s in np.random.SeedSequence(c['seed']).spawn(4)]
    summary = {'stage': 2, 'seed': c['seed'],
               'imu': generate_imu(truth, c['imu'], out, streams[0]),
               'gnss': generate_gnss(truth, scenario, c['gnss'], out, streams[1]),
               'camera': generate_camera(truth, scenario, c['camera'], city, out, streams[2]),
               'allan': stationary_allan(scenario, c['imu'], out, streams[3])}
    (out/'config_used.json').write_text(json.dumps(c, indent=2))
    summary['input_sha256'] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in [args.config.resolve(), ROOT/'outputs/step1/truth.npz',
                                          ROOT/'outputs/step1/buildings.json']}
    summary['checks'] = 'passed'
    (out/'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
