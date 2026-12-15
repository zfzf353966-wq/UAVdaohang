"""第四步：视觉/惯性接续、连续反馈、失效对照与实际指标。"""
import csv
import hashlib
import json
from pathlib import Path
import time
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from .vio import run_switching
from .stage3 import metric

ROOT = Path(__file__).resolve().parents[2]


def main():
    out = ROOT/'outputs/step4'; out.mkdir(parents=True, exist_ok=True)
    measurements = ROOT/'outputs/step2/measurements'
    provenance = json.loads((ROOT/'outputs/step2/summary.json').read_text())
    for relative, expected in provenance['input_sha256'].items():
        if hashlib.sha256((ROOT/relative).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Data generation input changed: {relative}')
    prior = json.loads((ROOT/'outputs/step3/summary.json').read_text())
    for relative, expected in prior['input_sha256'].items():
        if hashlib.sha256((ROOT/relative).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Baseline input changed: {relative}; rerun step 3 before comparison')
    config = json.loads((ROOT/'config/filter.json').read_text())
    visual_config = json.loads((ROOT/'config/vio.json').read_text())
    sensors = json.loads((ROOT/'outputs/step2/config_used.json').read_text())
    imu = dict(np.load(measurements/'imu.npz'))
    gnss = dict(np.load(measurements/'gnss.npz'))
    camera = dict(np.load(measurements/'camera.npz'))
    (out/'config_used.json').write_text(json.dumps(visual_config, indent=2))
    result, logs, event_logs = {}, {}, {}
    for label, enabled, dropout in [('smooth_gnss_ins', False, ()), ('switching_vio', True, ()),
                                     ('vision_dropout', True, ((190, 230),))]:
        print(f'Running {label} ...', flush=True); start = time.monotonic()
        result[label], logs[label], event_logs[label] = run_switching(imu, gnss, camera, config, sensors,
            visual_config, enable_visual=enabled, drop_camera_intervals=dropout)
        np.savez_compressed(out/f'{label}.npz', **result[label])
        (out/f'{label}_visual_log.json').write_text(json.dumps(logs[label], indent=2))
        (out/f'{label}_events.json').write_text(json.dumps(event_logs[label], indent=2))
        print(f'  {time.monotonic()-start:.1f}s; visual updates={result[label]["visual_updated"].sum()}', flush=True)
    # Evaluate only after the algorithm has finished; truth never enters run_switching.
    truth = dict(np.load(ROOT/'outputs/step1/truth.npz'))
    t = truth['time_s']; p = truth['position_enu_m']
    for label in ['pure_ins', 'gnss_ins']:
        result[label] = dict(np.load(ROOT/f'outputs/step3/{label}.npz'))
    errors, summary = {}, {'stage': 4, 'methods': {}, 'visual_model': 'disjoint multi-state relative pose constraints'}
    rows = []
    for label, state in result.items():
        assert np.array_equal(state['time_s'], t)
        errors[label] = state['position_enu_m']-p
        method = {'all': metric(errors[label]), 'segments': []}
        for begin, end, period in [(0, 180, 'available_1'), (180, 240, 'outage_1'),
                                    (240, 420, 'available_2'), (420, 480, 'outage_2'), (480, 600, 'available_3')]:
            mask = (t >= begin) & ((t < end) if end < t[-1] else (t <= end))
            stats = dict(metric(errors[label][mask]), begin_s=begin, end_s=end, period=period)
            if period.startswith('outage'):
                first, last = np.searchsorted(t, begin)-1, np.searchsorted(t, end)-1
                stats['incremental_error_drift_m'] = float(np.linalg.norm(errors[label][last]-errors[label][first]))
            method['segments'].append(stats)
            rows.append([label, period, begin, end, stats['position_3d_rmse_m'], stats['position_3d_max_m'], stats['end_error_m']])
        if label in logs:
            method['visual_updates'] = int(state['visual_updated'].sum())
            method['gnss_updates'] = int(state['gnss_updated'].sum())
            method['max_position_feedback_per_sample_m'] = float(np.linalg.norm(state['position_feedback_m'], axis=1).max())
            method['max_sample_position_increment_m'] = float(np.linalg.norm(np.diff(state['position_enu_m'], axis=0), axis=1).max())
            assert method['gnss_updates'] == int(gnss['valid'].sum())
            assert method['max_position_feedback_per_sample_m'] <= visual_config['maximum_position_feedback_mps']/50+1e-10
        summary['methods'][label] = method
    improvements = []
    for i in [1, 3]:
        base = summary['methods']['smooth_gnss_ins']['segments'][i]
        vision = summary['methods']['switching_vio']['segments'][i]
        improvements.append({'period': base['period'],
            'rmse_reduction_vs_smooth_inertial_percent': 100*(1-vision['position_3d_rmse_m']/base['position_3d_rmse_m']),
            'incremental_drift_reduction_percent': 100*(1-vision['incremental_error_drift_m']/base['incremental_error_drift_m'])})
    summary['visual_improvement'] = improvements
    summary['checks'] = 'passed'
    summary['input_sha256'] = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in [measurements/'imu.npz', measurements/'gnss.npz', measurements/'camera.npz',
                     ROOT/'config/filter.json', ROOT/'config/vio.json']}
    (out/'summary.json').write_text(json.dumps(summary, indent=2))
    with (out/'metrics.csv').open('w') as f:
        writer = csv.writer(f); writer.writerow(['method', 'period', 'begin_s', 'end_s', 'rmse_m', 'max_m', 'end_m']); writer.writerows(rows)
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), constrained_layout=True)
    for label in ['gnss_ins', 'smooth_gnss_ins', 'switching_vio', 'vision_dropout']:
        axes[0].plot(t, np.linalg.norm(errors[label], axis=1), label=label)
    axes[0].set(ylabel='3D position error (m)', title='Same measurements; red bands = GNSS unavailable')
    axes[0].legend()
    axes[1].plot(t, result['switching_vio']['mode']); axes[1].set(xlabel='Time (s)', ylabel='Filter mode',
        yticks=[1, 2, 3, 4], yticklabels=['GNSS/INS', 'VIO', 'INS fallback', 'GNSS recovery'])
    for ax in axes:
        for begin, end in [(180, 240), (420, 480)]: ax.axvspan(begin, end, color='red', alpha=.1)
        ax.grid(alpha=.2)
    fig.savefig(out/'comparison.png', dpi=150); plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5), constrained_layout=True)
    for ax in axes:
        ax.plot(p[:, 0], p[:, 1], 'k--', linewidth=2, label='Truth')
        for label in ['gnss_ins', 'switching_vio']:
            ax.plot(result[label]['position_enu_m'][:, 0], result[label]['position_enu_m'][:, 1], label=label)
        ax.set(xlabel='East (m)', ylabel='North (m)'); ax.legend(); ax.grid(alpha=.2)
    axes[0].set(xlim=(350, 800), ylim=(-60, 180), title='First outage region')
    axes[1].set(xlim=(1200, 1700), ylim=(-60, 180), title='Second outage region')
    fig.savefig(out/'trajectories.png', dpi=150); plt.close(fig)
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), constrained_layout=True)
    for ax, transition in zip(axes.flat, [180, 240, 420, 480]):
        mask = (t >= transition-2) & (t <= transition+4)
        increments = np.linalg.norm(np.diff(result['switching_vio']['position_enu_m'], axis=0), axis=1)
        ax.plot(t[1:][mask[1:]], increments[mask[1:]], label='Actual position increment')
        ax.plot(t[mask], np.linalg.norm(result['switching_vio']['position_feedback_m'][mask], axis=1), label='State feedback')
        ax.axvline(transition, color='red', linestyle='--'); ax.set(title=f'Switch at {transition}s', xlabel='Time (s)', ylabel='m / IMU step')
        ax.legend(fontsize=8); ax.grid(alpha=.2)
    fig.savefig(out/'switch_continuity.png', dpi=150); plt.close(fig)
    print(json.dumps({'visual_improvement': improvements,
        'outages': {label: [summary['methods'][label]['segments'][i] for i in [1, 3]] for label in result}}, indent=2))


if __name__ == '__main__':
    main()
