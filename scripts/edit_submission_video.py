"""Edit the actual GUI recording into an accelerated, captioned hand-in video."""
from pathlib import Path
import hashlib,json,subprocess,sys
from PIL import Image,ImageDraw,ImageFont
ROOT=Path(__file__).resolve().parents[1];WORK=ROOT/'outputs/submission_preparation'
FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
SIZE=(1280,800)

def font(n):return ImageFont.truetype(FONT,n)
def canvas(title,subtitle=''):
    im=Image.new('RGB',SIZE,'#0c1524');d=ImageDraw.Draw(im)
    d.rectangle((0,0,1280,8),fill='#4cc9bd')
    d.text((55,50),title,font=font(36),fill='white')
    if subtitle:d.text((55,108),subtitle,font=font(23),fill='#a6bdd2')
    return im,d

def run(command):
    with (WORK/'video_edit.log').open('a') as log:subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True)

def clip(image,seconds,name):
    path=WORK/name
    run(['ffmpeg','-hide_banner','-y','-loop','1','-i',str(image),'-t',str(seconds),'-r','30','-an','-c:v','libx264','-threads','6','-preset','fast','-crf','20','-pix_fmt','yuv420p',str(path)])
    return path

def main():
    evidence=json.loads((WORK/'video_recording_evidence.json').read_text())
    flight=evidence['flight_summary'];summary=json.loads((ROOT/'outputs/step4/summary.json').read_text())
    mc=json.loads((ROOT/'deliverables/materials/expanded_summary.json').read_text())
    im,d=canvas('城市峡谷无人机组合导航','课程综合实践 · Python导航仿真 + PX4 SITL / Gazebo')
    d.text((55,220),'完整实际飞行：起飞 → 城市巡航 → 自动降落',font=font(36),fill='#4cc9bd')
    for y,line in zip([320,380,440,500],['600 s 连续参考航线，约2.05 km','惯性 / 卫星 / 单目视觉三类传感器','独立导航实验：两次60 s GNSS中断','实录已加速；片尾附误差对照与随机统计']):d.text((65,y),line,font=font(29),fill='#e4edf7')
    d.text((55,715),'录制日期：2026年11月26日',font=font(23),fill='#a6bdd2');im.save(WORK/'video_intro.png')
    videos=[clip(WORK/'video_intro.png',4,'clip_intro.mp4')]
    (WORK/'video_header.txt').write_text('城市峡谷无人机导航仿真｜PX4 SITL 实录')
    (WORK/'video_footer.txt').write_text('600 s完整航线已加速｜机载PX4负责控制｜独立组合导航结果见片尾')
    width=evidence['recording_width'];height=evidence['recording_height']
    if width!=1400 or height!=880:raise ValueError('Review recording crop for changed window dimensions')
    vf=(f'crop=1400:720:0:48,scale=1280:658,pad=1280:800:0:70:color=0x0c1524,setpts=0.5*(PTS-STARTPTS),fps=30,'
        f'drawtext=fontfile={FONT}:textfile={WORK}/video_header.txt:fontcolor=white:fontsize=26:x=18:y=18,'
        f'drawtext=fontfile={FONT}:textfile={WORK}/video_footer.txt:fontcolor=white:fontsize=21:x=18:y=754')
    samples=evidence['progress_samples'];intervals=[]
    first_complete=next(p['recording_wall_s'] for p in samples if p['phase']=='complete')
    gui_only_end=first_complete+.15
    def label(p):
        phase=p['phase'];t=p.get('trajectory_s',0)
        if phase in ['waiting_preflight','offboard_entry']:return '正常解锁检查'
        if phase=='landing':return '自动降落'
        if phase=='complete':return '降落完成 · 已上锁'
        if phase=='settling':return '终点悬停'
        if t<60:return '起飞爬升'
        if t>570:return '终点减速'
        return '城市峡谷巡航'
    for p in samples:
        name=label(p);at=p['recording_wall_s']/2
        if not intervals or intervals[-1]['label']!=name:
            if intervals:intervals[-1]['end_s']=at
            intervals.append(dict(label=name,begin_s=max(0,at),end_s=evidence['recording_wall_seconds']/2+1))
    for i,period in enumerate(intervals):
        text=WORK/f'phase_{i}.txt';text.write_text(period['label'])
        vf+=f",drawtext=fontfile={FONT}:textfile={text}:fontcolor=0x4cc9bd:fontsize=23:x=w-tw-18:y=20:enable='between(t,{period['begin_s']:.3f},{period['end_s']:.3f})'"
    if '--reuse-flight' not in sys.argv:
        run(['ffmpeg','-hide_banner','-y','-i',str(WORK/'gazebo_recording_raw.mp4'),'-t',str(gui_only_end/2),'-vf',vf,'-an','-c:v','libx264','-threads','6','-preset','fast','-crf','20','-pix_fmt','yuv420p',str(WORK/'clip_flight.mp4')])
    else:
        raw_seconds=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','default=nw=1:nk=1',str(WORK/'gazebo_recording_raw.mp4')],text=True))
        clip_seconds=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','default=nw=1:nk=1',str(WORK/'clip_flight.mp4')],text=True))
        assert abs(clip_seconds-gui_only_end/2)<.15
    flight_duration=float(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','default=nw=1:nk=1',str(WORK/'clip_flight.mp4')],text=True))
    assert abs(flight_duration-gui_only_end/2)<.15
    videos.append(WORK/'clip_flight.mp4')
    # A separate graph panel makes the independence of navigation/flight explicit.
    im,d=canvas('独立导航实验：GNSS中断与视觉接续','相同IMU / GNSS量测；红色区间为两次60 s中断')
    graph=Image.open(ROOT/'outputs/step4/comparison.png').convert('RGB');graph.thumbnail((1160,555),Image.LANCZOS)
    im.paste(graph,((1280-graph.width)//2,155))
    v=summary['methods']['switching_vio']['segments']
    d.text((55,735),f"两段中断VIO位置RMSE：{v[1]['position_3d_rmse_m']:.3f} m / {v[3]['position_3d_rmse_m']:.3f} m",font=font(25),fill='#4cc9bd')
    im.save(WORK/'video_navigation.png');videos.append(clip(WORK/'video_navigation.png',10,'clip_navigation.mp4'))
    im,d=canvas('十组独立噪声实验','同种子配对比较；不删除未改善样本')
    rows=mc['statistics'];pair=mc['paired']
    lines=[f"第一段中断：惯性续航均值 {rows[2]['mean_rmse_m']:.3f} m → VIO {rows[3]['mean_rmse_m']:.3f} m",
           f"第二段中断：惯性续航均值 {rows[4]['mean_rmse_m']:.3f} m → VIO {rows[5]['mean_rmse_m']:.3f} m",
           f"逐种子改善次数：{pair[0]['improved_cases']}/10 与 {pair[1]['improved_cases']}/10",
           '完整数据表、参数与程序随项目提交',
           '结论限定于当前几何、初始对准和正确特征对应假设']
    for y,line in zip([240,330,420,535,610],lines):d.text((55,y),line,font=font(29 if y<500 else 25),fill='#e4edf7' if y!=420 else '#4cc9bd')
    im.save(WORK/'video_statistics.png');videos.append(clip(WORK/'video_statistics.png',8,'clip_statistics.mp4'))
    im,d=canvas('本次实际飞行验收通过','PX4机载估计与课程导航算法分别验证')
    lines=[f"完整参考航线：{flight['completed_trajectory_s']:.0f} s；正常解锁，自动降落上锁",
           f"实际旋翼关节最高转速：{flight['max_actual_rotor_joint_speed_radps']:.2f} rad/s",
           f"参考轨迹跟踪RMSE：{flight['tracking_rmse_m']:.3f} m",
           '未检测到建筑碰撞；未使用改位姿回放',
           '运行代码、关键量测、指标与验收记录均在提交目录']
    for y,line in zip([230,315,400,485,600],lines):d.text((55,y),line,font=font(29 if y<600 else 26),fill='#e4edf7')
    d.text((55,710),'跟踪误差 ≠ 导航定位误差；课程VIO未接入PX4控制闭环',font=font(24),fill='#4cc9bd')
    im.save(WORK/'video_outro.png');videos.append(clip(WORK/'video_outro.png',6,'clip_outro.mp4'))
    (WORK/'concat.txt').write_text(''.join(f"file '{p.name}'\n" for p in videos))
    output=WORK/'仿真演示_加速版.mp4'
    run(['ffmpeg','-hide_banner','-y','-f','concat','-safe','0','-i',str(WORK/'concat.txt'),'-c','copy','-movflags','+faststart',str(output)])
    result=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_streams','-show_format','-of','json',str(output)],text=True))
    s=next(x for x in result['streams'] if x['codec_type']=='video')
    assert s['codec_name']=='h264' and s['width']==1280 and s['height']==800
    assert abs(float(result['format']['duration'])-(gui_only_end/2+28))<.25
    run(['ffmpeg','-hide_banner','-v','error','-i',str(output),'-f','null','-'])
    metadata=dict(duration_s=float(result['format']['duration']),width=s['width'],height=s['height'],codec=s['codec_name'],
        fps=s['avg_frame_rate'],audio='none; Chinese explanatory captions',editing_playback_speed=2,
        simulation_speed_setting=3,full_flight_included=True,gui_only_source_end_s=gui_only_end,desktop_after_gui_close_removed=True,raw_recording_sha256=hashlib.sha256((WORK/'gazebo_recording_raw.mp4').read_bytes()).hexdigest(),
        final_sha256=hashlib.sha256(output.read_bytes()).hexdigest(),video_bytes=output.stat().st_size,phase_intervals_within_flight_segment=intervals,
        disclaimer='actual dynamics video; course navigation experiments are independent; no external VIO PX4 closed loop')
    (WORK/'video_edit_metadata.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2));print(json.dumps(metadata,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
