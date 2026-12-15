"""将 PX4 实际动力学飞行记录绘为验收图。"""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args(); run = args.run.resolve()
    summary = json.loads((run/'flight_summary.json').read_text())
    flight = np.genfromtxt(run/'flight.csv', delimiter=',', names=True)
    actual = np.genfromtxt(run/'gazebo_truth.csv', delimiter=',', names=True)
    time = flight['trajectory_time_s']; mask = (time > 0) & (time <= summary['completed_trajectory_s'])
    assert summary['status'] == 'passed' and mask.any()
    fig, axes = plt.subplots(3, 1, figsize=(13, 11), constrained_layout=True)
    axes[0].plot(flight['target_east_m'][mask], flight['target_north_m'][mask], 'k--', label='Reference')
    axes[0].plot(flight['east_m'][mask], flight['north_m'][mask], label='Actual Gazebo model')
    axes[0].set(xlabel='East (m)', ylabel='North (m)', title='PX4 SITL + Gazebo physical flight')
    axes[0].legend()
    axes[1].plot(time[mask], flight['target_up_m'][mask], 'k--', label='Reference')
    axes[1].plot(time[mask], flight['up_m'][mask], label='Actual Gazebo model')
    axes[1].set(xlabel='Trajectory time (s)', ylabel='Altitude (m)'); axes[1].legend()
    for i in range(4):
        axes[2].plot(time[mask], flight[f'rotor{i}_joint_radps'][mask], linewidth=.6, label=f'rotor {i}')
    axes[2].set(xlabel='Trajectory time (s)', ylabel='Actual joint angular velocity (rad/s)',
                title='Measured rotor joints; native X500 visual slowdown factor = 10')
    axes[2].legend(ncol=4)
    for ax in axes: ax.grid(alpha=.2)
    fig.savefig(run/'physical_flight.png', dpi=150); plt.close(fig)
    # Independent stored-data checks: actual model displacement and actual joint motion.
    assert actual['east_m'].max() > 1900 or summary['completed_trajectory_s'] < 600
    assert np.max(np.abs(flight['rotor0_joint_radps'])) > 10
    assert np.max(flight['motor0_radps']) > 200
    assert not summary['building_collision']
    (run/'stored_record_check.json').write_text(json.dumps({'status': 'passed',
        'actual_pose_samples': len(actual), 'flight_samples': len(flight),
        'actual_east_span_m': float(np.ptp(actual['east_m'])),
        'actual_height_span_m': float(np.ptp(actual['up_m'])),
        'reference_point': 'Gazebo model origin; PX4 IMU/link frame has an approximately 0.24 m offset'}, indent=2))
    print(run/'physical_flight.png')


if __name__ == '__main__':
    main()
