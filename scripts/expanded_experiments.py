"""Expanded, paired experiments. Truth is used only by generator and evaluator."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'outputs/.matplotlib'))
import copy
import csv
import hashlib
import json
import time
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import t as student_t
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from usv_navigation.sensors import imu_errors, gauss_markov, project
from usv_navigation.vio import run_switching

OUT = ROOT/'deliverables/materials'
PERIODS = [('all', 0, 600), ('available_1', 0, 180), ('outage_1',180,240),
           ('available_2',240,420), ('outage_2',420,480), ('available_3',480,600)]

def write_csv(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, list(rows[0])); w.writeheader(); w.writerows(rows)

def metrics(state, truth, case, method):
    time_axis = truth['time_s']
    ep = state['position_enu_m']-truth['position_enu_m']
    ev = state['velocity_enu_mps']-truth['velocity_enu_mps']
    er = (Rotation.from_quat(truth['quaternion_xyzw_body_to_enu']).inv()*
          Rotation.from_quat(state['quaternion_xyzw_body_to_enu'])).magnitude()*180/np.pi
    rows = []
    for name, begin, end in PERIODS:
        m = (time_axis >= begin)&((time_axis < end) if end < 600 else (time_axis <= end))
        pos, vel, att = ep[m], ev[m], er[m]
        row = dict(case=case, method=method, period=name, begin_s=begin, end_s=end,
            position_rmse_m=float(np.sqrt(np.mean(np.sum(pos**2, axis=1)))),
            position_max_m=float(np.linalg.norm(pos, axis=1).max()),
            position_end_m=float(np.linalg.norm(pos[-1])),
            horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(pos[:,:2]**2, axis=1)))),
            vertical_rmse_m=float(np.sqrt(np.mean(pos[:,2]**2))),
            velocity_rmse_mps=float(np.sqrt(np.mean(np.sum(vel**2, axis=1)))),
            attitude_rmse_deg=float(np.sqrt(np.mean(att**2))),
            attitude_max_deg=float(att.max()), incremental_drift_m='')
        if name.startswith('outage'):
            a, b = np.searchsorted(time_axis, [begin,end])-1
            row['incremental_drift_m'] = float(np.linalg.norm(ep[b]-ep[a]))
        rows.append(row)
    return rows

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    sensors = json.loads((ROOT/'config/sensors.json').read_text())
    config = json.loads((ROOT/'config/filter.json').read_text())
    visual = json.loads((ROOT/'config/vio.json').read_text())
    full = dict(visual, smooth_velocity_attitude=True, velocity_feedback_time_constant_s=.10,
        attitude_feedback_time_constant_s=.10, maximum_velocity_feedback_mps2=2.,
        maximum_attitude_feedback_degps=2.)
    (OUT/'full_feedback_config.json').write_text(json.dumps(full, indent=2))
    truth = dict(np.load(ROOT/'outputs/step1/truth.npz'))
    measured = ROOT/'outputs/step2/measurements'
    camera = dict(np.load(measured/'camera.npz'))
    imu0, gnss0 = dict(np.load(measured/'imu.npz')), dict(np.load(measured/'gnss.npz'))
    rows, continuity = [], []
    for method, folder in [('pure_ins','step3'), ('gnss_ins','step3'),
                           ('smooth_gnss_ins','step4_position_only'), ('switching_vio','step4_position_only'), ('vision_dropout','step4_position_only')]:
        state = dict(np.load(ROOT/f'outputs/{folder}/{method}.npz'))
        rows += metrics(state, truth, 'reference', method)
    print('Running independent full-state feedback experiment', flush=True)
    for method, enabled in [('full_feedback_ins',False), ('full_feedback_vio',True)]:
        result, logs, events = run_switching(imu0, gnss0, camera, config, sensors, full, enable_visual=enabled)
        np.savez_compressed(OUT/f'{method}.npz', **result)
        (OUT/f'{method}_visual_log.json').write_text(json.dumps(logs, indent=2))
        (OUT/f'{method}_events.json').write_text(json.dumps(events, indent=2))
        rows += metrics(result, truth, 'reference', method)
        for boundary in [180,240,420,480]:
            mask = np.abs(result['time_s']-boundary) <= 2
            continuity.append(dict(method=method, boundary_s=boundary,
                maximum_position_feedback_m=float(np.linalg.norm(result['position_feedback_m'][mask],axis=1).max()),
                maximum_velocity_feedback_mps=float(np.linalg.norm(result['velocity_feedback_mps'][mask],axis=1).max()),
                maximum_attitude_feedback_deg=float(np.rad2deg(np.linalg.norm(result['attitude_feedback_rad'][mask],axis=1).max()))))
        assert np.isfinite(result['position_enu_m']).all()
        assert np.linalg.norm(result['position_feedback_m'],axis=1).max() <= .040000001
        assert np.linalg.norm(result['velocity_feedback_mps'],axis=1).max() <= .040000001
        assert np.rad2deg(np.linalg.norm(result['attitude_feedback_rad'],axis=1)).max() <= .040000001
    write_csv(OUT/'reference_extended_metrics.csv', rows)
    write_csv(OUT/'full_state_transition_checks.csv', continuity)
    # Recompute ideal pixels using exactly the recorded visibility/identities.
    # This is simulation generation, never an estimator input of 3-D landmarks.
    points = np.load(ROOT/'outputs/step2/truth/landmarks.npz')['position_enu_m']
    ideal = np.empty_like(camera['pixel_uv'])
    offsets = np.r_[0,np.cumsum(camera['feature_count'])]
    rotations = Rotation.from_quat(truth['quaternion_xyzw_body_to_enu'][::5]).as_matrix()
    positions = truth['position_enu_m'][::5]
    cb = sensors['camera']; rbc = np.array(cb['rotation_camera_to_body']); lever = np.array(cb['translation_body_m'])
    for frame, (p,r) in enumerate(zip(positions, rotations)):
        lo,hi = offsets[frame:frame+2]
        pc = (points[camera['landmark_id'][lo:hi]]-p-r@lever)@(r@rbc)
        ideal[lo:hi] = project(pc, cb)
    ideal_imu = dict(np.load(ROOT/'outputs/step2/truth/imu_components.npz'))
    scenarios = [(f'mc_{seed}',seed,{}, {}) for seed in range(31001,31011)]
    scenarios += [(f'pixel_{sigma}',31001,{'pixel_sigma':sigma},{}) for sigma in [.5,1.]]
    scenarios += [(f'multipath_{scale}',31001,{'multipath_scale':scale},{}) for scale in [.5,2.]]
    scenarios += [(f'imu_bias_{scale}',31001,{'imu_bias_scale':scale},{}) for scale in [.5,2.]]
    scenarios += [(f'dropout_{duration}s',31001,{}, {'drop_camera_intervals':((190,190+duration),)})
                   for duration in [10,20,40,60]]
    cases, all_rows = [], []
    for name, seed, change, options in scenarios:
        print(f'Running {name} ...', flush=True); started = time.monotonic()
        local = copy.deepcopy(sensors)
        sigma = change.get('pixel_sigma', .75)
        bias_scale = change.get('imu_bias_scale',1.)
        local['camera']['pixel_noise_sigma'] = sigma
        for key in ['gyro_constant_bias_degph','gyro_gm_sigma_degph','accel_constant_bias_mps2','accel_gm_sigma_mps2']:
            local['imu'][key] = (np.array(local['imu'][key])*bias_scale).tolist()
        local['gnss']['multipath_sigma_enu_m'] = (np.array(local['gnss']['multipath_sigma_enu_m'])*change.get('multipath_scale',1.)).tolist()
        rngs = [np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(3)]
        eg,ea,*_ = imu_errors(rngs[0],len(truth['time_s']),.02,local['imu'])
        imu = dict(time_s=truth['time_s'],gyro_radps=ideal_imu['gyro_ideal_radps']+eg,
                   specific_force_mps2=ideal_imu['specific_force_ideal_mps2']+ea)
        multipath = gauss_markov(rngs[1],601,1.,local['gnss']['multipath_sigma_enu_m'],25)
        observed = positions[::10]+multipath+rngs[1].normal(size=(601,3))*local['gnss']['white_sigma_enu_m']
        observed[~gnss0['valid']] = np.nan
        gnss = dict(time_s=gnss0['time_s'],position_enu_m=observed,valid=gnss0['valid'])
        cam = dict(camera, pixel_uv=ideal+rngs[2].normal(size=ideal.shape)*sigma)
        case_dir = OUT/'experiments'/name; case_dir.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(case_dir/'imu.npz', **imu)
        np.savez_compressed(case_dir/'gnss.npz', **gnss)
        # Full 10 Hz pixel data are retained, including frames not selected by the filter.
        np.savez_compressed(case_dir/'camera.npz', **cam)
        entry = dict(case=name,seed=seed,change=change,options=options,sensors=local,
                     visual=full,filter=config, visibility='fixed reference visibility and identities')
        for method, enabled in [('inertial',False),('vio',True)]:
            state, logs, events = run_switching(imu,gnss,cam,config,local,full,enable_visual=enabled,**options)
            np.savez_compressed(case_dir/f'{method}.npz', **state)
            (case_dir/f'{method}_visual_log.json').write_text(json.dumps(logs,indent=2))
            (case_dir/f'{method}_events.json').write_text(json.dumps(events,indent=2))
            all_rows += metrics(state,truth,name,method)
            entry[method+'_visual_updates'] = int(state['visual_updated'].sum())
            assert np.isfinite(state['position_enu_m']).all(), name
            assert not state['gnss_updated'][(state['time_s']>=180)&(state['time_s']<240)].any()
        entry['wall_seconds'] = time.monotonic()-started
        entry['measurement_sha256'] = {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in case_dir.glob('*.npz') if p.stem in ['imu','gnss','camera']}
        (case_dir/'config_and_provenance.json').write_text(json.dumps(entry,indent=2))
        cases.append(entry)
        write_csv(OUT/'expanded_metrics.csv', all_rows)
        print(f'  completed in {entry["wall_seconds"]:.1f}s',flush=True)
    statistics=[]
    for period in ['all','outage_1','outage_2']:
        for method in ['inertial','vio']:
            selected=[r for r in all_rows if r['case'].startswith('mc_') and r['method']==method and r['period']==period]
            values=np.array([r['position_rmse_m'] for r in selected]); n=len(values)
            half=float(student_t.ppf(.975,n-1)*values.std(ddof=1)/np.sqrt(n))
            statistics.append(dict(period=period,method=method,n=n,mean_rmse_m=float(values.mean()),
                std_rmse_m=float(values.std(ddof=1)),ci95_lower_m=float(values.mean()-half),
                ci95_upper_m=float(values.mean()+half),min_rmse_m=float(values.min()),max_rmse_m=float(values.max())))
    paired=[]
    for period in ['outage_1','outage_2']:
        a=np.array([r['position_rmse_m'] for r in all_rows if r['case'].startswith('mc_') and r['method']=='inertial' and r['period']==period])
        b=np.array([r['position_rmse_m'] for r in all_rows if r['case'].startswith('mc_') and r['method']=='vio' and r['period']==period])
        d=a-b;half=float(student_t.ppf(.975,9)*d.std(ddof=1)/np.sqrt(10))
        paired.append(dict(period=period,n=10,improved_cases=int((b<a).sum()),mean_reduction_m=float(d.mean()),
            paired_ci95_lower_m=float(d.mean()-half),paired_ci95_upper_m=float(d.mean()+half),
            mean_individual_reduction_percent=float(np.mean(100*(1-b/a)))))
    write_csv(OUT/'monte_carlo_statistics.csv',statistics)
    write_csv(OUT/'paired_improvements.csv',paired)
    (OUT/'expanded_summary.json').write_text(json.dumps(dict(cases=cases,statistics=statistics,paired=paired,
        reference_rows=rows,conditions='same geometry and fixed initial alignment; independent noise seeds; no failed runs removed'),indent=2))
    fig,axes=plt.subplots(1,2,figsize=(11,4),constrained_layout=True)
    for ax,period in zip(axes,['outage_1','outage_2']):
        for method,color in [('inertial','#b85042'),('vio','#226da1')]:
            vals=[r['position_rmse_m'] for r in all_rows if r['case'].startswith('mc_') and r['method']==method and r['period']==period]
            ax.plot(range(1,11),vals,'o-',label=method,color=color)
        ax.set(title=period,xlabel='Independent noise realization',ylabel='Position RMSE (m)');ax.legend();ax.grid(alpha=.2)
    fig.savefig(OUT/'monte_carlo.png',dpi=180);plt.close(fig)
    print(json.dumps(dict(statistics=statistics,paired=paired),indent=2),flush=True)

if __name__=='__main__':main()
