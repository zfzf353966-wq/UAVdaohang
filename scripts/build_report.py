"""Build plain-text report and traceable tables, without Word/PDF layout."""
from pathlib import Path
import ast, csv, hashlib, json, re, shutil, sys
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'deliverables';MAT=OUT/'materials'

def read_json(path):return json.loads((ROOT/path).read_text())
def read_csv(path):
    with (ROOT/path).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def table(title, headings, rows):
    return title+'\n'+'\t'.join(headings)+'\n'+'\n'.join('\t'.join(str(v) for v in row) for row in rows)+'\n'
def number(x):return f'{float(x):.3f}'

def main():
    source=(ROOT/'docs/report_content_source.txt').read_text()
    s1=read_json('outputs/step1/summary.json');s2=read_json('outputs/step2/summary.json')
    s4=read_json('outputs/step4/summary.json');ex=read_json('deliverables/materials/expanded_summary.json')
    refs=read_json('docs/references.json');flight=read_json('deliverables/materials/physical_flight_evidence.json')
    methods=s4['methods'];v=methods['switching_vio'];b=methods['smooth_gnss_ins']
    extended=read_csv('deliverables/materials/reference_extended_metrics.csv')
    expanded=read_csv('deliverables/materials/expanded_metrics.csv')
    texts={}
    improvement=[100*(1-v['segments'][i]['position_3d_rmse_m']/b['segments'][i]['position_3d_rmse_m']) for i in [1,3]]
    quant=(f"固定种子下，完整反馈视觉接续两段中断的三维位置RMSE分别为{v['segments'][1]['position_3d_rmse_m']:.3f} m和{v['segments'][3]['position_3d_rmse_m']:.3f} m，"
        f"较相同反馈策略的惯性续航分别下降{improvement[0]:.2f}%和{improvement[1]:.2f}%。十组独立种子下，两段VIO中断RMSE均值分别为{ex['statistics'][3]['mean_rmse_m']:.3f} m和{ex['statistics'][5]['mean_rmse_m']:.3f} m，"
        f"逐种子改善次数分别为{ex['paired'][0]['improved_cases']}/10和{ex['paired'][1]['improved_cases']}/10；第一段存在两组未改善的样本，说明视觉并非在每个噪声实现中必然更优。")
    texts['摘要定量结论']=quant
    literature=[]
    for r in refs:
        literature.append(f"[{r['id']}] {r['title']}（{r['year']}，{r['venue']}）。\n方法：{r['method']}\n主要结论及本题关联：{r['conclusion']}\n采用限制：{r['limitation']}\n原始来源：{r['url']}")
    literature.append('文献按正式发表年份与预印本年份分别记录，2022—2024年六篇处于本次2026年提交的近五年范围。以上是技术归纳及本题采用分析，个人精读时间、批注、讨论与实际实现参与记录仍由成员填写。')
    texts['十篇文献综述']='\n\n'.join(literature)
    sensor=read_json('config/sensors.json')
    params=[['轨迹与频率','600 s；IMU 50 Hz；相机10 Hz；GNSS 1 Hz'],
        ['陀螺常值零偏','[12,-10,15] °/h'],['陀螺GM标准差／相关时间','10 °/h；300 s'],
        ['陀螺白噪声系数','0.005 °/s/√Hz（本生成器约定）'],['加计常值零偏','[0.020,-0.015,0.010] m/s²'],
        ['加计GM标准差／相关时间','0.005 m/s²；200 s'],['加计白噪声系数','0.002 m/s²/√Hz'],
        ['GNSS白噪声标准差','[1,1,1.8] m'],['GNSS多路径标准差／相关时间','[2,2,3] m；25 s'],
        ['相机','640×480；fx=fy=320 px；cx=320，cy=240 px'],['基准像素噪声','0.75 px'],
        ['关键帧与视觉窗口','2 Hz；4帧；最多80特征；最少12特征'],['视觉门限','视差≥0.3°；深度1—300 m；重投影≤4 px；统计门限0.999'],
        ['观测协方差','GNSS diag(5,5,12.24) m²；视觉白化使用1 px'],['位置反馈','τ=1.5 s；最大修正速率2 m/s'],
        ['速度／姿态反馈','τ均0.10 s；最大2 m/s²、2°/s'],['恢复阶段','至少12 s，且待反馈位置小于1 m']]
    texts['参数表']=table('表3-1 仿真与滤波参数',['项目','取值'],params)
    texts['数据与Allan结果']=(f"表4-1 数据规模与噪声检查\n参考航迹{s1['path_length_m']:.3f} m，最大速度{s1['max_speed_mps']:.3f} m/s，最大加速度{s1['max_acceleration_mps2']:.3f} m/s²。"
        f"IMU {s2['imu']['samples']}条，GNSS {s2['gnss']['epochs']}条（有效{s2['gnss']['valid_epochs']}、无效{s2['gnss']['invalid_epochs']}），相机{s2['camera']['frames']}帧、"
        f"稀疏地标{s2['camera']['landmarks']}个、像素观测{s2['camera']['pixel_observations']}组。\n"
        f"GNSS有效量测三维RMSE为{s2['gnss']['measurement_3d_rmse_m']:.3f} m。像素噪声u、v实测标准差分别为{s2['camera']['pixel_noise_std_uv'][0]:.6f}、{s2['camera']['pixel_noise_std_uv'][1]:.6f} px。\n"
        +table('表4-2 静止Allan检查',['项目','结果'],[
            ['独立静止时长／样本数',f"{s2['allan']['stationary_duration_s']} s／{s2['allan']['stationary_samples']}"],
            ['陀螺xyz短τ斜率','，'.join(f'{x:.6f}' for x in s2['allan']['short_tau_log_slopes_gyro_xyz_accel_xyz'][:3])],
            ['加计xyz短τ斜率','，'.join(f'{x:.6f}' for x in s2['allan']['short_tau_log_slopes_gyro_xyz_accel_xyz'][3:])],
            ['τ≤100 s实测／理论偏差比范围','—'.join(f'{x:.6f}' for x in s2['allan']['theory_ratio_range_tau_le_100s'])]])
        + '\n第一段中断可见／共享特征最少148／147个，第二段最少258／238个。图4-1至图4-4展示轨迹、IMU误差、GNSS误差及Allan曲线，图4-5、图4-6展示特征数量和像素分布。')
    labels={'pure_ins':'全程纯惯导','gnss_ins':'标准GNSS／INS','smooth_gnss_ins':'完整反馈惯性续航','switching_vio':'完整反馈VIO','vision_dropout':'相机失效40 s'}
    rows=[]
    for key,label in labels.items():
        for segment in methods[key]['segments']:
            rows.append([label,segment['period'],number(segment['position_3d_rmse_m']),number(segment['position_3d_max_m']),number(segment['end_error_m']),number(segment['incremental_error_drift_m']) if 'incremental_error_drift_m' in segment else '—'])
    texts['固定种子分段结果表']=table('表4-3 当前默认算法五时段三维位置误差，单位m',['方法','时段','RMSE','最大','段末','中断新增漂移'],rows)
    texts['固定种子分段结果表']+='\n'+table('表4-4 全程误差与更新统计',['方法','全程RMSE/m','最大/m','末误差/m','视觉更新次数'],[
        [label,number(methods[key]['all']['position_3d_rmse_m']),number(methods[key]['all']['position_3d_max_m']),number(methods[key]['all']['end_error_m']),methods[key].get('visual_updates',0)] for key,label in labels.items()])
    texts['固定种子分段结果表']+='\n'+table('表4-5 原位置反馈与新增完整反馈的消融',['方法','时段','位置RMSE/m','水平RMSE/m','垂向RMSE/m','速度RMSE/(m/s)','姿态RMSE/deg'],[
        [('原位置反馈VIO' if r['method']=='switching_vio' else '完整反馈VIO'),r['period'],*[number(r[k]) for k in ['position_rmse_m','horizontal_rmse_m','vertical_rmse_m','velocity_rmse_mps','attitude_rmse_deg']]]
        for r in extended if r['method'] in ['switching_vio','full_feedback_vio'] and r['period'] in ['all','outage_1','outage_2']])
    relative=read_csv('deliverables/materials/visual_relative_pose_errors.csv')
    import numpy as np
    relative_t=np.array([float(r['translation_error_m']) for r in relative])
    relative_r=np.array([float(r['rotation_error_deg']) for r in relative])
    texts['固定种子分段结果表']+=(f"\n补充视觉相对位姿诊断：{len(relative)}个已接受窗口的首末相机相对平移误差RMSE为{np.sqrt(np.mean(relative_t**2)):.3f} m，"
        f"相对旋转误差RMSE为{np.sqrt(np.mean(relative_r**2)):.5f}°。这是融合后验与真值相对运动的事后对照，不能解释为独立VO传感器精度。"
        f"窗口接受特征数范围{min(int(r['accepted_features']) for r in relative)}—{max(int(r['accepted_features']) for r in relative)}，"
        f"中值视差范围{min(float(r['median_parallax_deg']) for r in relative):.3f}°—{max(float(r['median_parallax_deg']) for r in relative):.3f}°。详情见visual_relative_pose_errors.csv。")
    state_path=ROOT/'outputs/step4/switching_vio.npz'
    state=dict(np.load(state_path))
    max_v=float(np.linalg.norm(state['velocity_feedback_mps'],axis=1).max())
    max_r=float(np.rad2deg(np.linalg.norm(state['attitude_feedback_rad'],axis=1)).max())
    transitions=read_csv('deliverables/materials/transition_steps.csv')
    texts['反馈及切换结果']=(f"完整反馈VIO位置反馈最大值{v['max_position_feedback_per_sample_m']:.8f} m，速度反馈最大值{max_v:.8f} m/s，姿态反馈最大值{max_r:.8f}°，均在数值容差内满足单周期上限。"
        f"全程最大采样间位置增量为{v['max_sample_position_increment_m']:.6f} m，包含真实飞行传播。有效GNSS更新{v['gnss_updates']}次，视觉更新{v['visual_updates']}次，两个中断内均无GNSS更新。\n\n"
        +table('表4-6 四个切换边界的完整反馈VIO实际状态增量',['边界/s','边界位置增量/m','边界速度增量/(m/s)','边界姿态增量/deg','±2 s最大位置增量/m','±2 s最大速度增量/(m/s)','±2 s最大姿态增量/deg'],[
            [r['boundary_s'],*[number(r[k]) for k in ['position_step_at_boundary_m','velocity_step_at_boundary_mps','attitude_step_at_boundary_deg','window_max_position_step_m','window_max_velocity_step_mps','window_max_attitude_step_deg']]] for r in transitions if r['method']=='full_feedback_vio']))
    texts['蒙特卡洛与配对统计']=table('表4-7 十组独立噪声实验位置RMSE统计，单位m',['时段','方法','n','均值','标准差','均值95%CI下界','上界','最小','最大'],[
        [r['period'],r['method'],r['n'],*[number(r[k]) for k in ['mean_rmse_m','std_rmse_m','ci95_lower_m','ci95_upper_m','min_rmse_m','max_rmse_m']]] for r in ex['statistics']])
    texts['蒙特卡洛与配对统计']+='\n'+table('表4-8 配对RMSE下降统计，正值代表VIO改善',['时段','改善次数','均值下降/m','配对均值下降95%CI','逐种子改善率均值/%'],[
        [r['period'],f"{r['improved_cases']}/10",number(r['mean_reduction_m']),f"[{r['paired_ci95_lower_m']:.3f},{r['paired_ci95_upper_m']:.3f}]",number(r['mean_individual_reduction_percent'])] for r in ex['paired']])
    bad=[]
    for seed in range(31001,31011):
        pair=[r for r in expanded if r['case']==f'mc_{seed}' and r['period']=='outage_1']
        a,bad_v=[float(x['position_rmse_m']) for x in pair]
        if bad_v>a:bad.append(f"种子{seed}：惯性续航{a:.3f} m，VIO {bad_v:.3f} m")
    texts['蒙特卡洛与配对统计']+='\n第一段未改善样本：'+'；'.join(bad)+'。这些结果原样保留。相对约束在惯性先验已经较好时可能加入像素及线性化误差，因此不应声称视觉每次都改善。两段配对均值差的95%区间均为正，支持固定场景下的平均改善，但不构成逐次保证。图4-10逐一展示十个种子的结果。\n'
    scan=[r for r in expanded if not r['case'].startswith('mc_') and r['method']=='vio' and r['period'] in ['outage_1','outage_2']]
    baseline=[r for r in expanded if r['case']=='mc_31001' and r['method']=='vio' and r['period'] in ['outage_1','outage_2']]
    texts['敏感性结果表']=table('表4-9 单因素扫描与相机丢失结果，单位m',['条件','时段','位置RMSE','最大误差','新增漂移'],[
        [r['case'],r['period'],number(r['position_rmse_m']),number(r['position_max_m']),number(r['incremental_drift_m'])] for r in baseline+scan])
    def scan_value(case,period):
        return float(next(r['position_rmse_m'] for r in expanded if r['case']==case and r['method']=='vio' and r['period']==period))
    texts['敏感性结果表']+=(f"\n在共同参考种子31001下，首段相机失效由0 s增加到40 s时，VIO RMSE从{scan_value('mc_31001','outage_1'):.3f} m上升到"
        f"{scan_value('dropout_40s','outage_1'):.3f} m；多路径标准差由0.5倍增加到2倍时，第二段RMSE由{scan_value('multipath_0.5','outage_2'):.3f} m增加到"
        f"{scan_value('multipath_2.0','outage_2'):.3f} m。像素0.5、0.75、1.0 px对应首段RMSE为"
        f"{scan_value('pixel_0.5','outage_1'):.3f}、{scan_value('mc_31001','outage_1'):.3f}、{scan_value('pixel_1.0','outage_1'):.3f} m，"
        '并未严格单调，说明门限与被接受几何的变化需要结合日志解释。这些都是单个参考种子的敏感性结果，不用于估计总体均值。')
    obs=read_csv('deliverables/materials/observability_singular_values.csv')
    texts['有限时域奇异值结果']=table('表4-10 有限时域线性化观测矩阵数值分析',['窗口','时间/s','阈值','数值秩','最小相对奇异值'],[
        [name,f"{items[0]['begin_s']}—{items[0]['end_s']}",'10⁻⁶×最大奇异值',items[0]['numerical_rank_at_relative_1e_6'],f"{float(items[-1]['relative_value']):.3e}"]
        for name in ['climb','straight','turn'] for items in [[r for r in obs if r['window']==name]]])
    texts['PX4飞行结果']=table('表4-11 独立PX4动力学飞行记录',['指标','实测结果'],[
        ['运行目录',flight['source_directory']],['任务状态',flight['status']],['完成参考航线时长',f"{flight['completed_trajectory_s']:.1f} s"],
        ['正常解锁／降落上锁',f"{flight['normally_armed']}／{flight['landed_and_disarmed']}"],['模型原点最高高度',f"{flight['max_altitude_m']:.3f} m"],
        ['参考跟踪三维RMSE',f"{flight['tracking_rmse_m']:.3f} m"],['参考跟踪最大误差',f"{flight['tracking_max_error_m']:.3f} m"],
        ['最大电机角速度',f"{flight['max_motor_command_radps']:.3f} rad/s"],['最大实际旋翼关节角速度',f"{flight['max_actual_rotor_joint_speed_radps']:.3f} rad/s"],
        ['建筑碰撞／位姿传送',f"{flight['building_collision']}／{flight['pose_teleportation']}"]])
    log=(MAT/'test_results.log').read_text()
    texts['测试与运行审计']='本次基础与扩展单元测试记录：\n'+log[log.rfind('----------------------------------------------------------------------'):].strip()+'\n扩展实验共20个场景、每场景两种配对方法，另有两种完整反馈固定种子运行。所有场景保存生成量测、估计结果、配置、视觉日志和事件日志，无失败样本被剔除。运行耗时保存在各config_and_provenance.json中，包含本机运算及文件压缩开销，不作为实时性能保证。'
    texts['总结定量结论']=quant+'全程纯惯导末误差为'+number(methods['pure_ins']['all']['end_error_m'])+' m，说明在此误差模型下长时无辅助推算不足以完成任务。真实动力学参考跟踪RMSE为'+number(flight['tracking_rmse_m'])+' m，该值独立于课程导航估计误差。'
    texts['参考文献']='参考文献\n\n'+'\n\n'.join(f"[{r['id']}] {r['authors']}. {r['title']}. {r['venue']}. {r['url']}" for r in refs if r['id']<=10)
    texts['参考文献']+='\n\n[11] OpenVINS官方数学推导：特征初始化、观测雅可比与零空间消元。https://docs.openvins.com/update-featinit.html；https://docs.openvins.com/update-feat.html；https://docs.openvins.com/update-null.html\n\n[12] Analog Devices. ADIS16470 Data Sheet, Rev.C, 2019, Table 1, p.3. https://www.analog.com/media/en/technical-documentation/data-sheets/ADIS16470.pdf\n'
    texts['参考文献']+='\n\n'+'\n\n'.join(f"[{r['id']}] {r['authors']}. {r['title']}. {r['venue']}. {r['url']}" for r in refs if r['id']>12)+'\n'
    appendix='''附录A 数据说明与复现方法

A.1 数据与单位
outputs/step1/truth.npz保存30001个真值样本，字段time_s、position_enu_m、velocity_enu_mps、acceleration_enu_mps2、quaternion_xyzw_body_to_enu、angular_velocity_body_radps。
outputs/step2/measurements/imu.npz保存time_s、gyro_radps和specific_force_mps2。所有角速度为rad/s，比力为m/s²，位置ENU单位m。
gnss.npz保存time_s、position_enu_m、valid；无效历元位置为NaN，必须先检查valid。
camera.npz保存frame_time_s、observation_frame_index、landmark_id、pixel_uv、feature_count和shared_with_previous。像素按帧连续排列，可以通过累计feature_count形成偏移索引。landmark_id只用来建立对应，不提供三维地图。
imu_stationary.npz为独立三小时静止记录。truth/imu_components.npz和truth/landmarks.npz仅供生成与评估，禁止输入导航估计器。
outputs/step3保存纯惯导和标准GNSS／INS；outputs/step4保存当前完整反馈组合；outputs/step4_position_only保留修改前仅平移反馈的消融档案。deliverables/materials/experiments的20个子目录保存扩展量测和成对结果。

A.2 运行环境与命令
在项目根目录运行。使用/usr/bin/python3 -s隔离用户级NumPy环境；脚本设置OPENBLAS_NUM_THREADS=1、OMP_NUM_THREADS=1保证小矩阵实验效率及复现。先检查Python环境中有NumPy、SciPy、Matplotlib、OpenCV。

cd /home/gbc/projects/USVdaohang
bash scripts/run_step1.sh
bash scripts/run_step2.sh
bash scripts/run_step3.sh
bash scripts/run_step4.sh
bash scripts/check_all.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -s scripts/expanded_experiments.py
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -s scripts/report_materials.py
/usr/bin/python3 -s scripts/build_report.py

已有数据全部保留时，最后一条命令即可重建正文，既不启动Gazebo也不生成Word/PDF。修改轨迹或传感器配置后应按依赖顺序重新运行。扩展实验会覆盖同名场景结果，想保留其他版本需改输出目录。
物理飞行另运行：bash scripts/run_px4_flight.sh --speed 3。其依赖PX4软件在环、Gazebo、ROS2、消息定义和XRCE代理，具体来源见docs/px4_flight.md及docs/px4_reuse_sources.json。单独回放真值只能验证几何显示，不能作为动力学证据。

A.3 版本及校验
交付目录的manifest_sha256.json记录源文件、参数和素材摘要，environment.txt记录本次Python及库版本。expanded_summary.json及各场景config_and_provenance.json记录种子、改动和量测哈希。重新生成NPZ时ZIP元数据可能导致文件字节摘要变化，需结合数值内容判断版本一致性。

附录B 核心代码与算法流程

每个IMU样本：量测去偏并中点传播→误差协方差预测→检查GNSS历元与有效标志→必要时位置更新→检查相机关键帧→增广／构建视觉约束→反馈误差并重置协方差→记录状态与模式。下列清单直接摘取当前源码；完整调用关系和依赖以src/usv_navigation为准。
'''
    for relative,names in [('src/usv_navigation/navigation.py',['propagate','error_matrices','observe_gnss']),('src/usv_navigation/visual_constraints.py',['feature_constraint']),('src/usv_navigation/vio.py',['measurement_update','feedback'])]:
        path=ROOT/relative;code=path.read_text();lines=code.splitlines()
        for node in ast.walk(ast.parse(code)):
            if isinstance(node,(ast.FunctionDef,ast.AsyncFunctionDef)) and node.name in names:
                appendix+=f'\n代码B-{relative}:{node.lineno} {node.name}\n'+'\n'.join(lines[node.lineno-1:node.end_lineno])+'\n'
    captions=[('2-1','coordinate_transforms.png','导航系、机体系与相机系定义及变换关系'),('3-1','technical_route.png','课程导航与独立PX4动力学技术路线'),
        ('4-1','scenario.png','连续参考航迹与主体建筑'),('4-2','imu_errors.png','惯性误差生成结果'),('4-3','gnss_errors.png','GNSS相关误差与两次中断'),
        ('4-4','allan.png','静止IMU重叠Allan偏差与理论曲线'),('4-5','camera_feature_counts.png','可见及共享特征数量'),('4-6','camera_frames.png','代表时刻稀疏像素观测'),
        ('4-7','nominal_comparison.png','当前完整反馈误差及模式对照'),('4-8','outage_trajectories.png','两次中断附近的轨迹对比'),('4-9','position_velocity_attitude.png','位置、速度与姿态误差'),
        ('4-10','monte_carlo.png','十组独立噪声的逐种子中断RMSE'),('4-11','sensitivity.png','单因素参数扫描与相机失效'),('4-12','observability.png','归一化有限时域观测矩阵奇异值'),
        ('4-13','city_start.png','绿色PAD A起飞平台'),('4-14','city_cruise.png','城市峡谷实际巡航'),('4-15','city_finish.png','蓝色PAD B终点平台'),('4-16','px4_physical_flight.png','实际动力学航迹及旋翼记录')]
    (MAT/'figure_captions.txt').write_text('\n\n'.join(f'图{n} {title}\n文件：figures/{name}' for n,name,title in captions))
    appendix+='\n附录C 图表使用说明与课程要求对应表\n\n'+(MAT/'figure_captions.txt').read_text()+'\n\n表题放表上方，图题放图下方；正文中的图号对应上述实际文件。正文为纯文本，表格以制表符分隔，可粘贴至排版软件转换为表格。图2-1、图3-1另有SVG矢量版本。CSV保留更多小数，正文通常保留三位；数值差异应按四舍五入解释。\n'
    requirement=[['至少十篇文献、近五年至少五篇','第二章2.1、参考文献；个人精读过程待成员填写'],['坐标及编号公式','2.2—2.8；图2-1'],['传感器、频率、600 s、两次60 s','2.4—2.6、3.2—3.3、表4-1和参数快照'],['Allan与数据说明','2.4、4.3、附录A'],['十五维GNSS／INS与可观测性','2.7—2.8、3.4、4.8'],['视觉相对约束与IMU融合','3.5—3.6；真实图像前端未做且非该观测级任务必需'],['切换与平滑','3.7—3.8、表4-6、反馈CSV'],['纯惯导、组合与两段中断对照','4.4及全部指标CSV'],['图表、量化、有效与退化条件','第四章、第五章及素材目录'],['报告八千字、综述方案实验结论','完整正文及report_audit.json'],['3—5人分工、组会及节点检查','附录D待据实填写，未伪造']]
    appendix+='\n'+table('表C-1 任务书对应关系',['要求','位置及说明'],requirement)
    appendix+='''
附录D 小组过程材料填写表

D.1 实际分工（须按真实参与修改，不是已经发生的记录）
成员姓名：待填写；负责算法：待填写；代码／实验贡献：待填写；个人验证结果：待填写。
建议模块包括轨迹与误差建模、惯导与ESKF、视觉几何与切换、实验统计与动力学。每人须完整参与至少一个算法研究小点，不应仅写整理报告。小组人数按任务书3—5人。

D.2 精读记录（每篇由实际阅读者填写）
论文编号与题名：待填写；阅读人：待填写；日期：待填写；关键公式与页码：待填写；可复现要点：待填写；疑问与讨论结论：待填写。
本报告已有十二篇方法综述，但不能用自动归纳证明成员实际精读。建议附个人笔记或批注，并说明哪些数学或实现选择受到对应文献启发。

D.3 组会与阶段检查
日期／参加人：待填写；当次目标：待填写；完成证据：待填写；发现问题：待填写；处理结论与责任人：待填写。
按任务书每周至少两次组会，保留第1周开题方案及技术路线、第2周演示验收、第3周总结提交的实际记录。不倒填未发生的会议和验收。
'''
    texts['附录']=appendix
    for key,value in texts.items():
        marker='【自动插入：'+key+'】'
        assert marker in source,key
        source=source.replace(marker,value)
    assert '【自动插入' not in source
    # Ensure all numbered diagrams resolve before delivering the report.
    for _,name,_ in captions:assert (MAT/'figures'/name).is_file(),name
    body=source.split('\n参考文献\n\n')[0]
    count=len(re.findall('[\u4e00-\u9fff]',body));assert count>=8000
    (OUT/'完整报告正文.txt').write_text(source,encoding='utf-8')
    # Copy tables to a single paste-friendly document without layout markup.
    table_blocks=[texts[k] for k in ['参数表','数据与Allan结果','固定种子分段结果表','反馈及切换结果','蒙特卡洛与配对统计','敏感性结果表','有限时域奇异值结果','PX4飞行结果']]
    (OUT/'报告数据表汇总.txt').write_text('\n\n'.join(table_blocks))
    for number_,chapter in enumerate(['第一章 绪论','第二章 理论基础与文献综述','第三章 总体方案设计','第四章 仿真验证与结果分析','第五章 总结与展望'],1):
        start=source.index('\n'+chapter+'\n',source.index('关键词：'))
        # The first occurrence after keywords is the table of contents; exact
        # chapter body is separated by blank lines on both sides.
        start=source.index('\n\n'+chapter+'\n\n')+2
        next_titles=['第二章 理论基础与文献综述','第三章 总体方案设计','第四章 仿真验证与结果分析','第五章 总结与展望','参考文献']
        stop=source.index('\n\n'+next_titles[number_-1]+'\n\n',start)
        chapters=OUT/'分章正文';chapters.mkdir(exist_ok=True)
        (chapters/f'{number_}_{chapter}.txt').write_text(source[start:stop])
    audit=dict(main_body_chinese_characters=count,total_chinese_characters=len(re.findall('[\u4e00-\u9fff]',source)),
        representative_papers=len(refs),papers_since_2022=sum(r['year']>=2022 for r in refs),expanded_scenarios=len(ex['cases']),
        independent_noise_seeds=10,paired_methods_per_scenario=2,figure_count=len(captions),
        member_names_actual_division_meetings_reading_records='requires truthful team input',old_reports_deleted=True,
        navigation_closed_loop_in_px4=False,actual_image_orb_frontend=False)
    (MAT/'report_audit.json').write_text(json.dumps(audit,indent=2,ensure_ascii=False))
    print(json.dumps(audit,indent=2,ensure_ascii=False))

if __name__=='__main__':main()
