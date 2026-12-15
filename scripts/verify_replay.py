"""读取 Gazebo 实际 PosePublisher 位姿，验证整段真值航迹回放。"""
import csv
import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
os.environ['GZ_PARTITION'] = f'usv_replay_verify_{os.getpid()}'
os.environ['USV_GZ_PARTITION'] = os.environ['GZ_PARTITION']
os.environ['USV_REPLAY_SPEED'] = '60'
os.environ['USV_REPLAY_LOG'] = str(ROOT/'outputs/step1/replay_test_commanded.csv')

import numpy as np
from scipy.spatial.transform import Rotation
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V

node = Node()
received = []


def on_pose(msg):
    if not received:
        (ROOT/'outputs/step1/replay_first_message.txt').write_text(str(msg))
    for pose in msg.pose:
        if pose.name == 'navigation_uav':
            stamp = pose.header.stamp.sec + pose.header.stamp.nsec*1e-9
            received.append([stamp, pose.position.x, pose.position.y, pose.position.z,
                             pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])


node.subscribe(Pose_V, '/model/navigation_uav/pose', on_pose)
with (ROOT/'outputs/step1/replay_server.log').open('w') as log:
    proc = subprocess.Popen([str(ROOT/'scripts/replay_truth.sh'), '-s', '--iterations', '1100'],
                            stdout=log, stderr=subprocess.STDOUT, cwd=ROOT)
    try:
        proc.wait(timeout=35)
    except subprocess.TimeoutExpired:
        proc.terminate(); proc.wait(timeout=10)
        raise RuntimeError('Gazebo replay server timed out')
    if proc.returncode:
        raise RuntimeError(f'Gazebo exited {proc.returncode}; see replay_server.log')
assert len(received) > 50, f'Insufficient actual model poses: {len(received)}'
actual = np.array(received)
truth = np.load(ROOT/'outputs/step1/truth.npz')
indices = np.clip(np.rint(actual[:, 0]*60*50).astype(int), 0, len(truth['time_s'])-1)
with (ROOT/'outputs/step1/replay_server_poses.csv').open('w') as f:
    writer = csv.writer(f)
    writer.writerow(['sim_time_s', 'east_m', 'north_m', 'up_m', 'qx', 'qy', 'qz', 'qw'])
    writer.writerows(received)
error = np.linalg.norm(actual[:, 1:4]-truth['position_enu_m'][indices], axis=1)
angle_error = (Rotation.from_quat(actual[:, 4:8]).inv()*
               Rotation.from_quat(truth['quaternion_xyzw_body_to_enu'][indices])).magnitude()
assert error.max() < 0.01, f'Position mismatch: {error.max()} m'
assert angle_error.max() < 1e-4, f'Attitude mismatch: {angle_error.max()} rad'
assert actual[:, 1].max() > 1949 and actual[:, 3].max() > 24.99
result = {'actual_pose_samples': len(received), 'position_max_error_m': float(error.max()),
          'attitude_max_error_rad': float(angle_error.max()), 'entire_route_replayed': True,
          'source': 'Gazebo PosePublisher actual server model pose', 'status': 'passed'}
(ROOT/'outputs/step1/replay_verification.json').write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2))
