"""Record only the Gazebo window during an actual complete PX4 flight."""
from pathlib import Path
import json, os, re, subprocess, time, signal
ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/'outputs/submission_preparation'

def main():
    WORK.mkdir(parents=True,exist_ok=True)
    run=ROOT/'outputs/px4/20261126_video'
    if run.exists():
        run=ROOT/'outputs/px4'/f'20261126_video_{os.getpid()}'
    ready_file=WORK/'recording_ready.flag'
    ready_file.unlink(missing_ok=True)
    env=os.environ.copy();env['USV_RECORDING_READY_FILE']=str(ready_file)
    log=(WORK/'flight_launcher.log').open('w')
    flight=subprocess.Popen(['bash',str(ROOT/'scripts/run_px4_flight.sh'),'--speed','3','--output',str(run)],cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    capture=None;capture_log=None
    started=time.monotonic();stable_since=None;previous_geometry=None
    recording_start=None;windows=[]
    try:
        deadline=time.monotonic()+100
        while time.monotonic()<deadline:
            if flight.poll() is not None:
                raise RuntimeError('Flight exited before recording; see flight_launcher.log')
            tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
            candidates=re.findall(r'(0x[0-9a-f]+) "Gazebo Sim[^\n]*',tree)
            for window in candidates:
                info=subprocess.check_output(['xwininfo','-id',window],text=True)
                width=re.search(r'Width: (\d+)',info);height=re.search(r'Height: (\d+)',info)
                if width and height and int(width[1])>600 and 'IsViewable' in info:
                    x=int(re.search(r'Absolute upper-left X:\s+(-?\d+)',info)[1]);y=int(re.search(r'Absolute upper-left Y:\s+(-?\d+)',info)[1])
                    geometry=[window,int(width[1])//2*2,int(height[1])//2*2,x,y]
                    if geometry!=previous_geometry:previous_geometry=geometry;stable_since=time.monotonic()
                    elif time.monotonic()-stable_since>=4:windows=geometry
                    break
            if windows:break
            time.sleep(.15)
        if not windows:raise RuntimeError('Gazebo window not found')
        window,width,height,x,y=windows
        capture_log=(WORK/'screen_capture.log').open('w')
        capture=subprocess.Popen(['ffmpeg','-hide_banner','-y','-f','x11grab',
            '-video_size',f'{width}x{height}','-framerate','30','-draw_mouse','0','-i',os.environ.get('DISPLAY',':0')+f'+{x},{y}',
            '-an','-c:v','libx264','-preset','ultrafast','-crf','20','-pix_fmt','yuv420p',str(WORK/'gazebo_recording_raw.mp4')],
            stdin=subprocess.PIPE,stdout=capture_log,stderr=subprocess.STDOUT)
        recording_start=time.monotonic()
        time.sleep(.7)
        if capture.poll() is not None:raise RuntimeError('Recorder failed before arming')
        ready_file.touch()
        print(f'Recording Gazebo window {window}, {width}x{height}; full 600-second physical mission',flush=True)
        samples=[];last_print=0;capture_stopped=False;capture_end=None
        while flight.poll() is None:
            if (run/'progress.json').exists():
                try:
                    progress=json.loads((run/'progress.json').read_text());progress['recording_wall_s']=round(time.monotonic()-recording_start,3);samples.append(progress)
                    if time.monotonic()-last_print>15:print(json.dumps(progress,ensure_ascii=False),flush=True);last_print=time.monotonic()
                except (OSError,json.JSONDecodeError):pass
            if samples and samples[-1]['phase']=='complete' and not capture_stopped:
                capture.stdin.write(b'q\n');capture.stdin.flush();capture.wait(timeout=20)
                capture_end=time.monotonic();capture_stopped=True
            if capture.poll() is not None and not capture_stopped:raise RuntimeError('Screen capture stopped unexpectedly')
            time.sleep(.4)
        if capture.poll() is None:
            try:capture.stdin.write(b'q\n');capture.stdin.flush()
            except BrokenPipeError:pass
            capture.wait(timeout=20)
        if flight.returncode:raise RuntimeError('PX4 physical flight failed; recording kept for inspection')
        summary=json.loads((run/'flight_summary.json').read_text())
        assert summary['status']=='passed' and summary['full_600s_course_flight'] and summary['landed_and_disarmed']
        assert summary['max_actual_rotor_joint_speed_radps']>10
        evidence=dict(source='Actual Gazebo GUI screen recording; PX4 SITL physical flight',run_directory=str(run.relative_to(ROOT)),
            video_window_id=window,recording_width=width,recording_height=height,simulation_speed_setting=3,
            recording_wall_seconds=(capture_end or time.monotonic())-recording_start,flight_summary=summary,progress_samples=samples)
        (WORK/'video_recording_evidence.json').write_text(json.dumps(evidence,indent=2,ensure_ascii=False))
        print('Full flight and recording passed',flush=True)
    finally:
        if capture and capture.poll() is None:
            try:capture.stdin.write(b'q\n');capture.stdin.flush();capture.wait(timeout=10)
            except Exception:capture.terminate()
        if flight.poll() is None:
            os.killpg(flight.pid,signal.SIGINT)
            try:flight.wait(timeout=15)
            except subprocess.TimeoutExpired:os.killpg(flight.pid,signal.SIGTERM)
        log.close()
        if capture_log:capture_log.close()

if __name__=='__main__':main()
