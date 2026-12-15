"""Audit and package the plain report, figures and compact evidence."""
from pathlib import Path
import csv, hashlib, json, platform, sys, zipfile
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'deliverables';MAT=OUT/'materials'

def main():
    import numpy, scipy, matplotlib, cv2
    versions={'python':sys.version,'platform':platform.platform(),'numpy':numpy.__version__,
              'scipy':scipy.__version__,'matplotlib':matplotlib.__version__,'opencv':cv2.__version__}
    (MAT/'environment.txt').write_text('\n'.join(f'{k}: {v}' for k,v in versions.items())+'\n')
    audit=json.loads((MAT/'report_audit.json').read_text())
    notes=f'''交付内容说明

一、直接用于排版的正文
完整报告正文.txt：包含摘要、目录、五章正文、参考文献及四个附录。正文（不含参考文献和附录）统计汉字{audit['main_body_chinese_characters']}个，超过任务书8000字要求；统计不含英文、数字和标点。内容是纯文本，公式已有编号，表格以制表符分隔，方便自行排版。
分章正文/：五章拆分版本，内容与完整正文一致。摘要、参考文献、附录请从完整正文取用。
报告数据表汇总.txt：集中提供参数、固定种子、连续性、随机统计、敏感性、可观测性及飞行表格。

二、图表素材
materials/figures/：正文18幅编号主图及补充图；materials/figure_captions.txt给出图号、完整图题与文件名。
坐标变换和技术路线另有SVG，适合矢量排版。中文新图已检查字体；原实验图保留英文图例，正文及图题给出解释。
图4-13至图4-15来自outputs/city_scene保存的实际场景截图；图4-16来自最新通过的物理飞行记录，二者未假称属于同一个截图时刻。

三、可导入Excel的数据表（CSV采用UTF-8 BOM）
reference_extended_metrics.csv：原位置反馈消融与完整反馈的全程／五分段位置、水平、垂向、速度和姿态指标。case=reference，完整反馈方法名full_feedback_ins、full_feedback_vio；switching_vio等原方法对应outputs/step4_position_only档案。
expanded_metrics.csv：20个扩展场景、每场景inertial及vio两种方法，共240行（20×2×6）。period=all为全程，其余五段与正文一致。position_max_m是三维范数最大值；incremental_drift_m只在outage_1、outage_2填写。
monte_carlo_statistics.csv：十种子均值、样本标准差和t分布均值95%区间。
paired_improvements.csv：同种子配对差与改善次数。第一段8/10改善、第二段10/10改善；两组反例未删除。
error_timeseries_1hz.csv：可重新作图的1 Hz各轴位置误差、三维范数、速度和姿态误差；精确分段指标来自50 Hz全数据，不能用该降采样CSV替代计算。
transition_steps.csv：四个切换边界的实际采样状态增量，以及±2 s内最大增量。
full_state_transition_checks.csv：完整反馈两种方法的各分组反馈量上限，不与真实运动总增量混淆。
visual_relative_pose_errors.csv：60个已接受视觉窗口首末相机相对运动误差、接受特征、约束秩及视差；为融合后验诊断，不是独立VO精度。
observability_singular_values.csv：三个60 s窗口、每窗15个奇异值，状态尺度和阈值见正文2.8。

四、完整原始数据与实验配方
materials/experiments/每个子目录含imu.npz、gnss.npz、camera.npz，完整10 Hz像素没有删减为关键帧；inertial.npz和vio.npz为成对50 Hz估计结果；config_and_provenance.json保存种子、参数、耗时与量测SHA256；visual_log和events分别记录视觉健康与模式变化。
mc_31001—mc_31010：十组独立噪声。其他目录是0.5／1.0像素、多路径0.5／2倍、IMU偏置0.5／2倍、相机缺失10／20／40／60 s。中间基准取mc_31001。
原固定种子量测和真值仍在outputs/step1、outputs/step2，当前默认完整反馈结果在outputs/step4；原位置反馈档案在outputs/step4_position_only。未删除可用于复核的实验数据。
扩展数据总计约1.2 GB，主要为空间较大的像素观测。报告与图表材料.zip只收录正文、图表、CSV和简要审计，完整量测仍在本目录，不在压缩包重复存储。

五、审计与复现
report_audit.json：汉字数、文献数、场景数及明确未实现的可选模块。
test_results.log：20项测试通过；expanded_run.log记录扩展运行；final_stage4_run.log记录当前默认算法重算。
expanded_summary.json：所有实验参数和统计；physical_flight_evidence.json：独立PX4完整航线结果及原始目录。
deleted_old_reports.json：按要求删除的旧报告路径及删除前摘要；旧Word/PDF/Markdown报告和旧排版导出器已删除，原任务书DOCX保留。
manifest_sha256.json：本交付相关文件摘要；environment.txt：实际Python及依赖版本。

六、仍需小组据实填写的内容
小组名、成员、指导教师、实际算法分工、个人精读日期和批注、每周组会及节点验收记录。正文提供填写模板，没有生成虚构过程。
技术报告清楚说明观测级稀疏像素与正确特征身份假设，未声称运行真实ORB图像前端；PX4机载估计与课程组合导航独立，未声称课程VIO已完成飞控闭环。这些可选增强不属于任务书强制硬件要求。

七、复现顺序
只查看成果无需重跑。仅重建正文：/usr/bin/python3 -s scripts/build_report.py。
重新扩展实验：OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -s scripts/expanded_experiments.py。
重新导图：OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -s scripts/report_materials.py。
修改配置后依次运行step1—step4及测试，再按扩展实验、导图、正文、finalize_deliverables.py顺序更新；首次从现有素材重建正文不依赖Gazebo启动。
'''
    (OUT/'交付内容说明.txt').write_text(notes)
    report=(OUT/'完整报告正文.txt').read_text()
    assert '【自动插入' not in report
    assert not (ROOT/'outputs/report').exists()
    assert len(list(ROOT.glob('*.docx')))>=1
    assert 'Ran 20 tests' in (MAT/'test_results.log').read_text()
    assert (MAT/'test_results.log').read_text().strip().endswith('OK')
    with (MAT/'expanded_metrics.csv').open(encoding='utf-8-sig') as f:assert len(list(csv.DictReader(f)))==240
    # Current full-feedback result must match the independently run reference.
    import numpy as np
    with np.load(ROOT/'outputs/step4/switching_vio.npz') as a,np.load(MAT/'full_feedback_vio.npz') as b:
        np.testing.assert_allclose(a['position_enu_m'],b['position_enu_m'],rtol=0,atol=1e-9)
    # Hash source, configurations, main numerical evidence and all deliverables.
    paths=[]
    for folder in ['src/usv_navigation','config','scripts','tests','deliverables']:
        paths.extend(p for p in (ROOT/folder).rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.zip' and p.name!='manifest_sha256.json')
    for folder in ['outputs/step1','outputs/step2','outputs/step3','outputs/step4','outputs/step4_position_only']:
        paths.extend(p for p in (ROOT/folder).rglob('*') if p.is_file() and p.suffix in ['.json','.npz','.csv'])
    paths += [ROOT/'docs/report_content_source.txt',ROOT/'docs/references.json',ROOT/'README.md']
    manifest={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(paths))}
    (MAT/'manifest_sha256.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
    archive=OUT/'报告与图表材料.zip'
    with zipfile.ZipFile(archive,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for p in sorted(OUT.rglob('*')):
            if p.is_file() and p!=archive and 'experiments' not in p.parts and p.suffix!='.npz':
                z.write(p,p.relative_to(OUT))
    print(json.dumps(dict(status='passed',report_chinese_characters=audit['main_body_chinese_characters'],
        tracked_files=len(manifest),compact_zip_bytes=archive.stat().st_size),ensure_ascii=False))

if __name__=='__main__':main()
