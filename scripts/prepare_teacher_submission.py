"""Create a compact, relocatable teacher hand-in; never modify reports."""
from pathlib import Path
import argparse, csv, hashlib, json, shutil, subprocess, zipfile
ROOT=Path(__file__).resolve().parents[1]
DESKTOP=Path('/home/gbc/桌面')
TARGET=DESKTOP/'城市峡谷无人机组合导航_提交版'
WORK=ROOT/'outputs/submission_preparation'

def copy(source,target):
    if source.is_dir():shutil.copytree(source,target,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__','*.pyc','browse.vc.db*'))
    else:target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--stage-only',action='store_true');args=parser.parse_args()
    TARGET.mkdir(parents=True,exist_ok=True)
    for name in ['src','scripts','tests','config','simulation','docs','.deps']:
        copy(ROOT/name,TARGET/name)
    # The machine-specific packaging helper is not needed inside the hand-in.
    (TARGET/'scripts/prepare_teacher_submission.py').unlink(missing_ok=True)
    for name in ['requirements.txt','.gitignore']:
        copy(ROOT/name,TARGET/name)
    for p in ROOT.glob('*.docx'):copy(p,TARGET/p.name)
    for name in ['step1','step2','step3','step4','step4_position_only','city_scene']:
        copy(ROOT/'outputs'/name,TARGET/'outputs'/name)
    mat=TARGET/'deliverables/materials';mat.mkdir(parents=True,exist_ok=True)
    excluded={'manifest_sha256.json','report_audit.json','deleted_old_reports.json','report_build.log'}
    for p in (ROOT/'deliverables/materials').iterdir():
        if p.name in excluded:continue
        if p.name=='experiments':
            for q in p.rglob('*.json'):copy(q,mat/q.relative_to(p.parent))
        elif p.is_file() or p.name=='figures':copy(p,mat/p.name)
    # Prior successful evidence remains available for published numerical results.
    selected=['flight_summary.json','flight.csv','gazebo_truth.csv','command_ack.csv','run_config.json','stored_record_check.json','physical_flight.png']
    for name in selected:
        p=ROOT/'outputs/px4/20261125_215807'/name
        if p.exists():copy(p,TARGET/'outputs/px4/20261125_215807'/name)
    readme='''# 城市峡谷四旋翼惯性／卫星／视觉组合导航

这是供课程验收的源码与数据提交版。报告由学生单独提交，本目录不改动或重新生成已完成报告。

## 建议查看顺序

1. 打开根目录“仿真演示_加速版.mp4”，查看实际起飞、城市巡航、自动降落及独立导航结果。
2. 查看“提交说明.txt”和“deliverables/materials/figures/”中的误差曲线、轨迹与统计图。
3. 查看“outputs/step4/summary.json”、metrics.csv及deliverables/materials中的扩展指标。
4. 在本目录打开终端，运行 `bash 一键运行.sh --check` 验证保存数据和核心算法。

## 软件与运行

已验证环境：Ubuntu 22.04、系统Python 3.10、NumPy 1.21.5、SciPy 1.8.0、Matplotlib 3.5.1、Pillow 9.0.1、OpenCV 4.5.4。普通导航实验不要求ROS、Gazebo或PX4。Ubuntu可使用python3-numpy、python3-scipy、python3-matplotlib、python3-pil、python3-opencv系统包；脚本使用/usr/bin/python3 -s隔离用户包。

```bash
bash 一键运行.sh --check       # 20项验证，约数秒
bash 一键运行.sh --nav         # 重算当前导航对照并验证
bash 一键运行.sh --regenerate  # 从轨迹起按step1至step4完整重算
bash 一键运行.sh --gazebo      # 可选：真实PX4/Gazebo飞行（设定3倍仿真速度）
```

所有入口根据脚本位置确定项目根目录；解压后可整体移动，不要求使用原电脑路径。Gazebo飞行还依赖ROS2 Humble、Gazebo Harmonic和PX4 SITL，.deps保存当前匹配的消息与XRCE代理运行依赖，并非完整飞控安装。其他电脑用环境变量PX4_AUTOPILOT_DIR指向已编译的PX4源码目录。没有该环境时仍可观看视频、验证数据和运行导航实验。

## 算法与结果范围

Python实现IMU50Hz、相机10Hz、GNSS1Hz，连续600秒航迹约2.05km。两次GNSS中断分别为[180,240)与[420,480)秒。GNSS有效时为15维ESKF松组合，无效时融合多状态相对视觉约束，视觉失效时惯性续航。位置、速度与姿态分别限幅反馈，四帧相机克隆最大增广维数39。

输出包含纯惯导、标准GNSS/INS、完整连续反馈无视觉、VIO及相机中途失效。outputs/step4_position_only是原仅平移反馈的消融证据，非无用副本。扩展实验有十组独立噪声种子和十组单因素/失效扫描，每组两种配对方法。

PX4/Gazebo视频是本次实际动力学飞行录屏，电机与旋翼运动有原始记录。课程导航基于独立生成量测，不声称课程VIO已接入PX4控制闭环。视觉量测提供稀疏像素与正确特征身份，未声称运行真实图像ORB前端。

## 提交版精简说明

保留：完整源代码、配置、测试、模型与许可、单次基础量测及真值、基础和消融估计、统计图表、所有扩展实验参数与日志、既有成功飞行及本次录屏飞行的原始证据。
省略：编辑器索引、Python缓存、失败试飞、临时渲染、重复报告压缩包，以及20组扩展实验中可由种子重新生成的大型量测与全状态副本。其源文件仍保留在原项目，未删除唯一实验数据；提交包保留全部汇总指标、每组配方与哈希。

完整扩展原始数据可在本目录运行：
```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -s scripts/expanded_experiments.py
```

这会按每组种子重建IMU/GNSS/相机与两种估计，并输出至deliverables/materials/experiments。几何、标定、初始对准保持固定，统计不能解释成任意城市场景成功率。

## 文件位置

- src/usv_navigation：生成器、惯导/ESKF、视觉几何、切换、飞控任务。
- config：轨迹、传感器、滤波、视觉和场景参数。
- simulation：城市世界、四旋翼模型和材质，资源均为本地文件。
- tests：传感器、惯性和视觉几何、状态反馈、失效回退验证。
- outputs/step1、step2：真值、地标、三类量测、Allan及数据说明快照。
- outputs/step3、step4、step4_position_only：基准与当前结果和消融档案。
- deliverables/materials：图表、CSV、十种子及敏感性统计、扩展配置和日志。
- outputs/px4：成功物理飞行的实际位姿、电机及旋翼数据。
- 验收记录：本提交版测试记录、视频来源与文件校验清单。

重算结果后原提交校验清单不再代表新生成版本；需要核对参数与数值内容。原任务书、模型许可和引用来源一并保留。
'''
    (TARGET/'README.md').write_text(readme)
    runner='''#!/usr/bin/env bash
set -euo pipefail
SUBMISSION_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SUBMISSION_DIR"
case "${1:---check}" in
  --check) exec bash scripts/check_all.sh ;;
  --nav) bash scripts/run_step4.sh; exec bash scripts/check_all.sh ;;
  --regenerate) bash scripts/run_step1.sh; bash scripts/run_step2.sh; bash scripts/run_step3.sh; bash scripts/run_step4.sh; exec bash scripts/check_all.sh ;;
  --gazebo) exec bash scripts/run_px4_flight.sh --speed 3 ;;
  *) echo '参数：--check / --nav / --regenerate / --gazebo'; exit 2 ;;
esac
'''
    (TARGET/'一键运行.sh').write_text(runner);(TARGET/'一键运行.sh').chmod(0o755)
    notes='''提交说明

本目录是可直接压缩交给老师的项目提交版。报告已由学生完成，未在本次整理中改动。

先看“仿真演示_加速版.mp4”；导航图表在deliverables/materials/figures；核心结果在outputs/step4；运行入口为“一键运行.sh”。详细依赖、实验条件和数据口径见README.md。

视频记录一次完整600秒参考航线的PX4/Gazebo真实动力学飞行，再加速剪辑，包含起飞、巡航和自动降落。片尾显示独立课程导航对照与统计，避免将飞控跟踪误差和定位误差混用。视频没有录制其他应用窗口，也不使用改位姿回放。

为减小提交体积，20组扩展实验的大型原始量测及全状态副本未重复复制，原项目仍保留。提交版保留其配置、随机种子、输入摘要、模式和视觉日志、全部统计表，附重新生成程序。基础量测、真值和核心对照结果完整保存，可直接复核和重算。

验收记录含20项测试日志、实际飞行摘要、录屏来源及文件SHA256。模型与第三方依赖的许可保留。跨电脑运行PX4需要对应飞控及仿真软件；纯Python导航部分可以独立运行。
'''
    (TARGET/'提交说明.txt').write_text(notes)
    print(f'Staged project: {TARGET}',flush=True)
    if args.stage_only:return
    video=WORK/'仿真演示_加速版.mp4'
    assert video.is_file()
    evidence=json.loads((WORK/'video_recording_evidence.json').read_text())
    run=ROOT/evidence['run_directory']
    for name in selected:
        if (run/name).exists():copy(run/name,TARGET/evidence['run_directory']/name)
    copy(video,TARGET/video.name)
    verify=TARGET/'验收记录';verify.mkdir(exist_ok=True)
    for name in ['video_recording_evidence.json','cleanup_manifest.json','video_edit_metadata.json','relocated_navigation_run.log']:
        if (WORK/name).exists():copy(WORK/name,verify/name)
    (TARGET/'outputs/px4/latest_successful.json').write_text(json.dumps({'run_directory':evidence['run_directory']},indent=2))
    with (verify/'20项测试.log').open('w') as f:
        subprocess.run(['bash','一键运行.sh','--check'],cwd=TARGET,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=120)
    # Check that original report artifacts were left byte-for-byte intact.
    for relative,expected in json.loads((WORK/'preserved_report_sha256.json').read_text()).items():
        assert hashlib.sha256((ROOT/relative).read_bytes()).hexdigest()==expected,relative
    paths=[p for p in TARGET.rglob('*') if p.is_file() and p.name!='文件校验_SHA256.json' and '__pycache__' not in p.parts]
    hashes={str(p.relative_to(TARGET)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
    (verify/'文件校验_SHA256.json').write_text(json.dumps(hashes,ensure_ascii=False,indent=2))
    archive=DESKTOP/(TARGET.name+'.zip')
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for p in sorted(TARGET.rglob('*')):
            if p.is_file() and '__pycache__' not in p.parts:z.write(p,p.relative_to(DESKTOP))
    with zipfile.ZipFile(archive) as z:assert z.testzip() is None
    result={'folder':str(TARGET),'zip':str(archive),'folder_MiB':sum(p.stat().st_size for p in TARGET.rglob('*') if p.is_file())/2**20,'zip_MiB':archive.stat().st_size/2**20,'file_count':len(hashes),'tests':'20 passed','reports':'unchanged'}
    (WORK/'submission_result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False));print(json.dumps(result,indent=2,ensure_ascii=False))

if __name__=='__main__':main()
