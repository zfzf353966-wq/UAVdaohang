"""管理本次任务自有的 Gazebo、XRCE Agent、PX4 和 Offboard 进程。"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from .px4_world import ROOT, WORLD, MODEL, generate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--speed', type=float, default=1)
    parser.add_argument('--duration', type=float, default=600,
                        help='trajectory time in seconds; <600 is a smoke test only')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not (0 < args.speed <= 8 and 0 < args.duration <= 600):
        parser.error('speed must be (0,8], duration must be (0,600]')
    px4_root = Path(os.environ.get('PX4_AUTOPILOT_DIR', '/home/gbc/projects/PX4-Autopilot'))
    px4_build = px4_root/'build/px4_sitl_default'
    binary = px4_build/'bin/px4'
    for required in [binary, ROOT/'.deps/xrce_agent/bin/MicroXRCEAgent']:
        if not required.is_file():
            raise FileNotFoundError(required)
    # Refuse to attach to an existing simulation or change another run's params.
    existing = subprocess.run([str(px4_build/'bin/px4-param'), '--instance', '1', 'show', 'SYS_AUTOSTART'],
                              capture_output=True, timeout=3)
    if existing.returncode == 0:
        raise RuntimeError('PX4 instance 1 is already running. Finish that simulation before starting this one.')
    output = (args.output or ROOT/'outputs/px4'/time.strftime('%Y%m%d_%H%M%S')).resolve()
    if output.exists():
        raise FileExistsError(f'Choose a new output directory: {output}')
    output.relative_to(ROOT)
    output.mkdir(parents=True)
    work = output/'instance_1'; work.mkdir()
    if json.loads((ROOT/'outputs/step1/config_used.json').read_text()) != json.loads((ROOT/'config/scenario.json').read_text()):
        raise ValueError('Scenario changed: run scripts/run_step1.sh before PX4 flight')
    world_file = generate()
    env = os.environ.copy()
    env.update({'GZ_PARTITION': f'usv_px4_{os.getpid()}', 'ROS_DOMAIN_ID': '61',
                # Humble Fast DDS localhost-only discovery does not match this
                # existing XRCE Agent build. Keep a dedicated ROS domain instead.
                'ROS_LOCALHOST_ONLY': '0', 'GZ_IP': '127.0.0.1',
                'GZ_SIM_RESOURCE_PATH': str(ROOT/'simulation/models'),
                'GZ_SIM_SYSTEM_PLUGIN_PATH': str(px4_build/'src/modules/simulation/gz_plugins'),
                'GZ_HOMEDIR': str(ROOT/'outputs/.gz'), 'GZ_LOG_PATH': str(output/'gz_logs'),
                'ROS_LOG_DIR': str(output/'ros_logs'),
                'PX4_SYS_AUTOSTART': '4001', 'PX4_SIM_MODEL': 'gz_x500',
                'PX4_GZ_STANDALONE': '1', 'PX4_GZ_WORLD': WORLD, 'PX4_GZ_MODEL_NAME': MODEL,
                'PX4_GZ_MODELS': str(ROOT/'simulation/models'), 'PX4_GZ_WORLDS': str(ROOT/'simulation/worlds'),
                'PX4_UXRCE_DDS_NS': 'usv_px4', 'PX4_UXRCE_DDS_PORT': '8897',
                'PX4_SIM_SPEED_FACTOR': str(args.speed), 'PX4_PARAM_MAV_SYS_ID': '2',
                'PX4_PARAM_SDLOG_MODE': '0', 'PX4_PARAM_SDLOG_BACKEND': '0',
                'PX4_PARAM_NAV_DLL_ACT': '0', 'PX4_PARAM_COM_DLL_EXCEPT': '4',
                'PX4_PARAM_COM_RCL_EXCEPT': '4', 'PX4_PARAM_COM_RC_IN_MODE': '4',
                'PX4_PARAM_COM_DISARM_PRFLT': '30',
                'HEADLESS': '1' if args.headless else '0'})
    env.pop('GZ_SIM_SERVER_CONFIG_PATH', None)
    (output/'run_config.json').write_text(json.dumps({'mode': 'PX4 SITL physical flight',
        'world': WORLD, 'model': MODEL, 'duration_s': args.duration, 'speed_factor': args.speed,
        'headless': args.headless, 'partition': env['GZ_PARTITION'], 'ros_domain_id': 61,
        'px4_binary': str(binary), 'ros_namespace': '/usv_px4', 'agent_port': 8897,
        'airframe': 4001, 'force_arm': False, 'set_pose_used': False}, indent=2))
    processes, logs = [], []

    def start(label, command):
        log = (output/f'{label}.log').open('w'); logs.append(log)
        proc = subprocess.Popen(command, cwd=work if label == 'px4' else ROOT,
                                env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(proc)
        return proc

    def signal_stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, signal_stop)
    signal.signal(signal.SIGINT, signal_stop)
    print(f'PX4 SITL 动力学飞行，输出：{output}', flush=True)
    print('本入口不运行位姿回放。GUI 完成跟随、飞控检查通过后才解锁起飞。', flush=True)
    try:
        start('agent', [str(ROOT/'.deps/xrce_agent/bin/MicroXRCEAgent'), 'udp4', '-p', '8897'])
        start('gazebo', ['gz', 'sim', '-s', '-r', str(world_file)])
        time.sleep(2)
        start('px4', [str(binary), '-d', '-i', '1', '-w', str(work), str(px4_build/'etc')])
        deadline = time.monotonic()+45
        while time.monotonic() < deadline:
            if 'Startup script returned successfully' in (output/'px4.log').read_text(errors='replace'):
                break
            time.sleep(0.5)
        else:
            raise RuntimeError(f'PX4 startup timed out: {output}/px4.log')
        # The airframe sets a nonzero default after the initial environment
        # override. Apply the no-GCS setting after rcS, as this simulation has
        # no QGroundControl; Offboard-link-loss protection remains enabled.
        with (output/'parameter_setup.log').open('w') as log:
            subprocess.run([str(px4_build/'bin/px4-param'), '--instance', '1',
                            'set', 'NAV_DLL_ACT', '0'], env=env, cwd=work,
                           stdout=log, stderr=subprocess.STDOUT, check=True, timeout=5)
        with (output/'physics_setup.log').open('w') as log:
            subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_physics',
                            '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '3000', '--req', f'real_time_factor: {args.speed}'],
                           env=env, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=8)
        if not args.headless:
            start('gui', ['gz', 'sim', '-g', '--gui-config', str(ROOT/'simulation/px4_gui.config')])
        command = ['/usr/bin/python3', '-s', '-m', 'usv_navigation.px4_mission',
                   '--output', str(output), '--duration', str(args.duration)]
        if args.headless:
            command.append('--headless')
        mission = start('mission', command)
        announced = 0
        while mission.poll() is None:
            for proc in processes[:-1]:
                if proc.poll() is not None:
                    raise RuntimeError(f'A simulation process exited; inspect {output}')
            if time.monotonic()-announced > 10:
                status = output/'progress.json'
                if status.exists():
                    print(status.read_text(), flush=True)
                announced = time.monotonic()
            time.sleep(0.5)
        if mission.returncode:
            raise RuntimeError(f'Flight mission failed. See {output}/mission.log')
        subprocess.run(['/usr/bin/python3', '-s', str(ROOT/'scripts/plot_px4_flight.py'), str(output)],
                       env=env, cwd=ROOT, check=True, timeout=30)
        (ROOT/'outputs/px4/latest_successful.json').write_text(json.dumps({'run_directory': str(output)}, indent=2))
        print((output/'flight_summary.json').read_text(), flush=True)
    finally:
        for proc in reversed(processes):
            if proc.poll() is None:
                try: os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError: pass
        deadline = time.monotonic()+5
        for proc in processes:
            try: proc.wait(timeout=max(0.1, deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                try: os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError: pass
        for log in logs: log.close()


if __name__ == '__main__':
    main()
