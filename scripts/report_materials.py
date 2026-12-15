"""Independent evaluation exports and reusable report illustrations."""
from pathlib import Path
import sys, os, csv, json, shutil, hashlib
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'outputs/.matplotlib'))
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
font_manager.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family']=['Noto Sans CJK JP','DejaVu Sans']
plt.rcParams['axes.unicode_minus']=False
from usv_navigation.navigation import ESKF
from expanded_experiments import metrics, write_csv
OUT=ROOT/'deliverables/materials'

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    truth=dict(np.load(ROOT/'outputs/step1/truth.npz'));t=truth['time_s']
    figures=OUT/'figures';figures.mkdir(exist_ok=True)
    # Coordinates and explicit transform convention.
    fig,ax=plt.subplots(figsize=(12,5),constrained_layout=True);ax.axis('off')
    boxes=[(.14,'导航系 n：ENU\nx 东，y 北，z 上'),(.50,'机体系 b：FLU\nx 前，y 左，z 上'),(.86,'相机系 c\nx 右，y 下，z 前')]
    for x,label in boxes:ax.text(x,.65,label,ha='center',va='center',bbox=dict(boxstyle='round,pad=.8',fc='#e9f1f8',ec='#385b80'))
    for a,b,label in [(.72,.60,'R_bc，t_bc'),(.36,.25,'R_nb，p_nb')]:
        ax.annotate('',xy=(b,.65),xytext=(a,.65),arrowprops=dict(arrowstyle='->',lw=2));ax.text((a+b)/2,.87,label,ha='center')
    ax.text(.5,.25,'P_n = R_nb (R_bc P_c + t_bc) + p_nb\nR_nc = R_nb R_bc；p_nc = p_nb + R_nb t_bc\n四元数存储顺序 xyzw；R_ab 将 b 系向量转换为 a 系向量',ha='center',va='center',fontsize=13)
    for suffix in ['png','svg']:fig.savefig(figures/f'coordinate_transforms.{suffix}',dpi=180)
    plt.close(fig)
    fig,axes=plt.subplots(2,1,figsize=(13,5),constrained_layout=True)
    labels=[['连续轨迹与建筑','IMU / GNSS / 像素量测','15维ESKF / 相机克隆','估计输出 / 独立真值评估'],
            ['同城市场景与参考航线','PX4 Offboard 与电机','Gazebo 刚体动力学','位姿 / 旋翼 / 降落日志']]
    for ax,row in zip(axes,labels):
        ax.axis('off')
        for i,label in enumerate(row):
            ax.text(.125+.25*i,.5,label,ha='center',bbox=dict(boxstyle='round,pad=.6',fc='#eef4e6'))
            if i<3:ax.annotate('',xy=(.27+.25*i,.5),xytext=(.23+.25*i,.5),arrowprops=dict(arrowstyle='->'))
    axes[0].set_title('课程组合导航：生成端与估计端分离');axes[1].set_title('附加物理飞行：PX4机载估计控制，不替代课程精度实验')
    for suffix in ['png','svg']:fig.savefig(figures/f'technical_route.{suffix}',dpi=180)
    plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(12,9),constrained_layout=True)
    exportrows=[];transition=[]
    for method in ['gnss_ins','position_only_vio','full_feedback_vio']:
        path=ROOT/'outputs/step3/gnss_ins.npz' if method=='gnss_ins' else ROOT/'outputs/step4_position_only/switching_vio.npz' if method=='position_only_vio' else OUT/'full_feedback_vio.npz'
        if not path.exists():continue
        state=dict(np.load(path));e=state['position_enu_m']-truth['position_enu_m']
        ev=state['velocity_enu_mps']-truth['velocity_enu_mps']
        er=np.rad2deg((Rotation.from_quat(truth['quaternion_xyzw_body_to_enu']).inv()*Rotation.from_quat(state['quaternion_xyzw_body_to_enu'])).magnitude())
        for ax,y in zip(axes,[np.linalg.norm(e,axis=1),np.linalg.norm(ev,axis=1),er]):ax.plot(t,y,label=method)
        for i in range(0,len(t),50):
            exportrows.append(dict(method=method,time_s=t[i],error_e_m=e[i,0],error_n_m=e[i,1],error_u_m=e[i,2],position_error_m=np.linalg.norm(e[i]),velocity_error_mps=np.linalg.norm(ev[i]),attitude_error_deg=er[i]))
        dq=np.rad2deg((Rotation.from_quat(state['quaternion_xyzw_body_to_enu'][:-1]).inv()*Rotation.from_quat(state['quaternion_xyzw_body_to_enu'][1:])).magnitude())
        dp=np.linalg.norm(np.diff(state['position_enu_m'],axis=0),axis=1);dv=np.linalg.norm(np.diff(state['velocity_enu_mps'],axis=0),axis=1)
        for boundary in [180,240,420,480]:
            i=np.searchsorted(t,boundary);m=np.abs(t[1:]-boundary)<=2
            transition.append(dict(method=method,boundary_s=boundary,position_step_at_boundary_m=dp[i-1],velocity_step_at_boundary_mps=dv[i-1],attitude_step_at_boundary_deg=dq[i-1],window_max_position_step_m=dp[m].max(),window_max_velocity_step_mps=dv[m].max(),window_max_attitude_step_deg=dq[m].max()))
    for ax,label in zip(axes,['三维位置误差 / m','速度误差 / (m/s)','姿态测地角误差 / deg']):
        ax.set_ylabel(label);ax.legend();ax.grid(alpha=.2)
        for a,b in [(180,240),(420,480)]:ax.axvspan(a,b,color='red',alpha=.08)
    axes[-1].set_xlabel('时间 / s');fig.savefig(figures/'position_velocity_attitude.png',dpi=180);plt.close(fig)
    write_csv(OUT/'error_timeseries_1hz.csv',exportrows);write_csv(OUT/'transition_steps.csv',transition)
    relative_rows=[]
    logs=json.loads((ROOT/'outputs/step4/switching_vio_visual_log.json').read_text())
    body_rotation=Rotation.from_quat(truth['quaternion_xyzw_body_to_enu'])
    camera_config=json.loads((ROOT/'config/sensors.json').read_text())['camera']
    camera_rotation=body_rotation*Rotation.from_matrix(camera_config['rotation_camera_to_body'])
    camera_position=truth['position_enu_m']+body_rotation.apply(camera_config['translation_body_m'])
    for entry in logs:
        if not entry.get('updated'):continue
        end=entry['time_s'];begin=end-entry['relative_pose_interval_s']
        a,b=np.searchsorted(t,[begin,end]);true_translation=camera_rotation[a].inv().apply(camera_position[b]-camera_position[a])
        true_rotation=camera_rotation[a].inv()*camera_rotation[b]
        estimated_translation=np.array(entry['relative_translation_camera0_m'])
        relative_rows.append(dict(begin_s=begin,end_s=end,
            translation_error_m=np.linalg.norm(estimated_translation-true_translation),
            rotation_error_deg=np.rad2deg((true_rotation.inv()*Rotation.from_quat(entry['relative_quaternion_xyzw'])).magnitude()),
            accepted_features=entry['accepted'],constraint_rank=entry['constraint_rank'],
            median_parallax_deg=entry['median_parallax_deg']))
    write_csv(OUT/'visual_relative_pose_errors.csv',relative_rows)
    # Finite-horizon linearized observability, with stated physical scaling.
    sensors=json.loads((ROOT/'config/sensors.json').read_text());config=json.loads((ROOT/'config/filter.json').read_text())
    filt=ESKF(config,sensors['imu'],sensors['gnss'])
    scale=np.diag([1]*3+[.2]*3+[np.deg2rad(.2)]*3+[.03]*3+[np.deg2rad(30/3600)]*3)
    r=Rotation.from_quat(truth['quaternion_xyzw_body_to_enu'])
    ideal=dict(np.load(ROOT/'outputs/step2/truth/imu_components.npz'))
    obsrows=[]
    for name,a,b in [('climb',0,60),('straight',100,160),('turn',240,300)]:
        transition_matrix=np.eye(15);blocks=[]
        for i in range(int(a*50),int(b*50)+1):
            if i%50==0:blocks.append(transition_matrix[:3]@scale)
            f,_=filt.error_matrices(r[i].as_matrix(),ideal['gyro_ideal_radps'][i],ideal['specific_force_ideal_mps2'][i])
            phi=np.eye(15)+f*.02+f@f*.02**2/2
            transition_matrix=phi@transition_matrix
        singular=np.linalg.svd(np.vstack(blocks),compute_uv=False)
        threshold=singular[0]*1e-6
        for i,s in enumerate(singular):obsrows.append(dict(window=name,begin_s=a,end_s=b,index=i+1,singular_value=s,relative_value=s/singular[0],threshold=threshold,numerical_rank_at_relative_1e_6=int((singular>threshold).sum())))
    write_csv(OUT/'observability_singular_values.csv',obsrows)
    fig,ax=plt.subplots(figsize=(8,4),constrained_layout=True)
    for name in ['climb','straight','turn']:
        ax.semilogy(range(1,16),[x['relative_value'] for x in obsrows if x['window']==name],'o-',label=name)
    ax.axhline(1e-6,color='black',ls='--',label='numerical threshold');ax.set(xlabel='奇异值序号',ylabel='相对奇异值');ax.legend();ax.grid(alpha=.2)
    fig.savefig(figures/'observability.png',dpi=180);plt.close(fig)
    expanded_rows=[]
    if (OUT/'expanded_metrics.csv').exists():
        with (OUT/'expanded_metrics.csv').open(encoding='utf-8-sig') as f:expanded_rows=list(csv.DictReader(f))
    if expanded_rows:
        fig,axes=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
        groups=[('pixel_', ['pixel_0.5','mc_31001','pixel_1.0'],['0.5','0.75','1.0'],'像素噪声标准差 / px'),
                ('multipath_', ['multipath_0.5','mc_31001','multipath_2.0'],['0.5','1','2'],'多路径标准差倍数'),
                ('imu_bias_', ['imu_bias_0.5','mc_31001','imu_bias_2.0'],['0.5','1','2'],'IMU偏置倍数'),
                ('dropout_', ['mc_31001','dropout_10s','dropout_20s','dropout_40s','dropout_60s'],['0','10','20','40','60'],'相机观测缺失时长 / s')]
        for ax,(_,cases,ticks,title) in zip(axes.flat,groups):
            for period in ['outage_1','outage_2']:
                values=[float(next(r['position_rmse_m'] for r in expanded_rows if r['case']==case and r['method']=='vio' and r['period']==period)) for case in cases]
                ax.plot(range(len(cases)),values,'o-',label=period)
            ax.set_xticks(range(len(cases)),ticks);ax.set(xlabel=title,ylabel='三维位置RMSE / m');ax.legend();ax.grid(alpha=.2)
        fig.savefig(figures/'sensitivity.png',dpi=180);plt.close(fig)
        shutil.copy2(OUT/'monte_carlo.png',figures/'monte_carlo.png')
    copies={'outputs/step1/scenario.png':'scenario.png','outputs/step2/allan.png':'allan.png',
            'outputs/step2/gnss_errors.png':'gnss_errors.png','outputs/step2/imu_errors.png':'imu_errors.png',
            'outputs/step2/camera_frames.png':'camera_frames.png','outputs/step2/camera_feature_counts.png':'camera_feature_counts.png',
            'outputs/step3/position_errors.png':'baseline_errors.png','outputs/step4/comparison.png':'nominal_comparison.png',
            'outputs/step4/trajectories.png':'outage_trajectories.png','outputs/step4/switch_continuity.png':'position_continuity.png',
            'outputs/city_scene/start_pad.png':'city_start.png','outputs/city_scene/city_cruise.png':'city_cruise.png','outputs/city_scene/finish_pad.png':'city_finish.png'}
    run=Path(json.loads((ROOT/'outputs/px4/latest_successful.json').read_text())['run_directory'])
    copies[str((run/'physical_flight.png').relative_to(ROOT))]='px4_physical_flight.png'
    for source,target in copies.items():
        p=ROOT/source
        if p.exists():shutil.copy2(p,figures/target)
    flight=json.loads((run/'flight_summary.json').read_text());flight['source_directory']=str(run.relative_to(ROOT))
    (OUT/'physical_flight_evidence.json').write_text(json.dumps(flight,indent=2))
    print('Illustrations, error series, transition metrics and observability exported.')

if __name__=='__main__':main()
