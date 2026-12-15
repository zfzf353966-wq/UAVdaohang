"""第三步：纯惯导和 GNSS/INS 对照，分段评估及图表。"""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from .navigation import run_navigation

ROOT = Path(__file__).resolve().parents[2]


def metric(error):
    norm = np.linalg.norm(error, axis=1)
    return {'position_3d_rmse_m': float(np.sqrt(np.mean(norm**2))),
            'position_3d_max_m': float(norm.max()), 'end_error_m': float(norm[-1]),
            'axis_rmse_enu_m': np.sqrt(np.mean(error**2, axis=0)).tolist()}


def main():
    output = ROOT/'outputs/step3'; output.mkdir(parents=True, exist_ok=True)
    data = ROOT/'outputs/step2'
    generation = json.loads((data/'summary.json').read_text())
    for relative, expected in generation['input_sha256'].items():
        if hashlib.sha256((ROOT/relative).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Step 2 input changed: {relative}. Regenerate step 1/2 before navigation evaluation.')
    sources = [data/'measurements/imu.npz', data/'measurements/gnss.npz',
               data/'config_used.json', ROOT/'config/filter.json']
    imu, gnss = np.load(sources[0]), np.load(sources[1])
    sensors, config = json.loads(sources[2].read_text()), json.loads(sources[3].read_text())
    summary = {'stage': 3, 'state_dimension': 15, 'state_order': ['dp', 'dv', 'dtheta_body', 'dba', 'dbg'],
               'input_sha256': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}}
    results = {}
    for label, use_gnss in [('pure_ins', False), ('gnss_ins', True)]:
        print(f'Running {label} ...', flush=True)
        results[label] = run_navigation(imu, gnss, config, sensors, use_gnss)
        np.savez_compressed(output/f'{label}.npz', **results[label])
    # Ground truth is loaded only by this evaluation layer, after both algorithms finish.
    truth = np.load(ROOT/'outputs/step1/truth.npz')
    t, p = truth['time_s'], truth['position_enu_m']
    assert np.array_equal(imu['time_s'], t)
    segments = [(0, 180, 'GNSS_available_1'), (180, 240, 'outage_1'),
                (240, 420, 'GNSS_available_2'), (420, 480, 'outage_2'), (480, 600, 'GNSS_available_3')]
    errors = {}
    for label, result in results.items():
        errors[label] = result['position_enu_m']-p
        summary[label] = {'all': metric(errors[label]), 'segments': []}
        for begin, end, name in segments:
            mask = (t >= begin) & ((t < end) if end < t[-1] else (t <= end))
            stats = metric(errors[label][mask]); stats.update({'name': name, 'begin_s': begin, 'end_s': end})
            if 'outage' in name:
                before = np.searchsorted(t, begin)-1
                final = np.searchsorted(t, end)-1
                stats['incremental_error_drift_m'] = float(np.linalg.norm(errors[label][final]-errors[label][before]))
            summary[label]['segments'].append(stats)
        assert np.isfinite(result['position_enu_m']).all()
        assert np.allclose(np.linalg.norm(result['quaternion_xyzw_body_to_enu'], axis=1), 1)
    updated = results['gnss_ins']['gnss_updated']
    assert updated.sum() == gnss['valid'].sum()
    for begin, end, name in segments:
        if 'outage' in name:
            assert not updated[(t >= begin) & (t < end)].any()
    summary['gnss_update_count'] = int(updated.sum())
    summary['outage_mode'] = 'inertial coasting; no visual update yet'
    summary['checks'] = 'passed'
    (output/'summary.json').write_text(json.dumps(summary, indent=2))
    (output/'config_used.json').write_text(json.dumps(config, indent=2))
    with (output/'metrics.csv').open('w') as f:
        w = csv.writer(f); w.writerow(['method', 'period', 'rmse_m', 'max_m', 'end_m'])
        for label in results:
            for stats in [dict(summary[label]['all'], name='all')]+summary[label]['segments']:
                w.writerow([label, stats['name'], stats['position_3d_rmse_m'], stats['position_3d_max_m'], stats['end_error_m']])
    fig, axes = plt.subplots(2, 1, figsize=(12, 8), constrained_layout=True)
    for label in results:
        axes[0].semilogy(t, np.maximum(np.linalg.norm(errors[label], axis=1), 1e-5), label=label)
    axes[0].set(ylabel='3D position error (m), logarithmic', title='Same measurements and initialization')
    axes[0].legend()
    axes[1].plot(t, errors['gnss_ins']); axes[1].legend(['East', 'North', 'Up'])
    axes[1].set(xlabel='Time (s)', ylabel='GNSS/INS position error (m)')
    for ax in axes:
        for b, e in [(180, 240), (420, 480)]: ax.axvspan(b, e, color='red', alpha=.12)
        ax.grid(alpha=.2)
    fig.savefig(output/'position_errors.png', dpi=150); plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5), constrained_layout=True)
    for ax in axes:
        ax.plot(p[:, 0], p[:, 1], 'k--', linewidth=2, label='Truth')
        ax.plot(results['gnss_ins']['position_enu_m'][:, 0], results['gnss_ins']['position_enu_m'][:, 1], label='GNSS/INS')
    axes[0].plot(results['pure_ins']['position_enu_m'][:, 0], results['pure_ins']['position_enu_m'][:, 1], label='Pure INS')
    axes[0].set_title('Full drift'); axes[1].set_title('GNSS/INS and truth')
    for ax in axes: ax.set(xlabel='East (m)', ylabel='North (m)'); ax.legend(); ax.grid(alpha=.2)
    fig.savefig(output/'trajectories.png', dpi=150); plt.close(fig)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
