"""启动独立 GUI，确认自动跟随与移动，并保存 Gazebo 原生截图。"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
os.environ['GZ_PARTITION'] = f'usv_gui_verify_{os.getpid()}'
os.environ['USV_GZ_PARTITION'] = os.environ['GZ_PARTITION']
os.environ['USV_REPLAY_SPEED'] = '6'
os.environ['USV_REPLAY_LOG'] = str(ROOT/'outputs/step1/gui_replay_commanded.csv')

import numpy as np
from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.boolean_pb2 import Boolean

node = Node()
state = {}


def camera(msg):
    state['camera'] = np.array([msg.position.x, msg.position.y, msg.position.z])


def vehicle(msg):
    for p in msg.pose:
        if p.name == 'navigation_uav':
            state['vehicle'] = np.array([p.position.x, p.position.y, p.position.z])


def replay(msg):
    state['truth_time'] = msg.header.stamp.sec+msg.header.stamp.nsec*1e-9


node.subscribe(Pose, '/gui/camera/pose', camera)
node.subscribe(Pose_V, '/model/navigation_uav/pose', vehicle)
node.subscribe(Pose, '/navigation/replay_pose', replay)
route = np.load(ROOT/'outputs/step1/truth.npz')['position_enu_m']
captures = []
(ROOT/'outputs/step1/gui_verification.json').unlink(missing_ok=True)
log = (ROOT/'outputs/step1/gui_check.log').open('w')
proc = subprocess.Popen([str(ROOT/'scripts/replay_truth.sh')], stdout=log,
                        stderr=subprocess.STDOUT, start_new_session=True, cwd=ROOT)
try:
    deadline = time.monotonic()+90
    for target in [120, 210]:
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError('Gazebo GUI exited early')
            camera_pos = state.get('camera', np.full(3, 1e6))
            distance = np.min(np.linalg.norm(route-camera_pos, axis=1))
            # Renderer can lag server telemetry. Check camera progress on the route
            # rather than comparing two unsynchronized topic arrival times.
            if (state.get('truth_time', 0) >= target and 2 < distance < 8
                    and camera_pos[0] >= route[target*50, 0]-15):
                break
            time.sleep(0.1)
        else:
            raise RuntimeError(f'Automatic camera follow failed: {state}')
        folder = ROOT/f'outputs/step1/screenshots/t{target}'
        folder.mkdir(parents=True, exist_ok=True)
        before = set(folder.glob('*.png'))
        result, response = node.request('/gui/screenshot', StringMsg(data=str(folder)), StringMsg, Boolean, 5000)
        # The service queues the request; the render thread writes the file later.
        screenshot_deadline = time.monotonic()+8
        while not (set(folder.glob('*.png'))-before) and time.monotonic() < screenshot_deadline:
            time.sleep(0.1)
        assert set(folder.glob('*.png'))-before, f'Screenshot not saved: {result}, {response}'
        captures.append({'target_truth_time_s': target, 'actual_truth_time_s': state['truth_time'],
                         'vehicle_enu_m': state['vehicle'].tolist(),
                         'camera_enu_m': state['camera'].tolist(),
                         'camera_distance_to_route_m': float(distance)})
    assert captures[1]['camera_enu_m'][0]-captures[0]['camera_enu_m'][0] > 100
    result = {'automatic_follow': 'passed', 'moving_x500': 'passed', 'captures': captures}
    (ROOT/'outputs/step1/gui_verification.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
finally:
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5)
    log.close()
