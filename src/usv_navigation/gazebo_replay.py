"""Gazebo 原生 Python system：按仿真时钟回放真值，不使用飞控。"""
import csv
import os
from pathlib import Path

import numpy as np
from gz.math7 import Pose3d, Quaterniond, Vector3d
from gz.sim8 import Model
from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.cameratrack_pb2 import CameraTrack


class TruthReplay:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.model = Model(entity)
        self.root = Path(__file__).resolve().parents[2]
        self.data = np.load(self.root/'outputs/step1/truth.npz')
        self.times = self.data['time_s']
        self.speed = float(os.environ.get('USV_REPLAY_SPEED', '6'))
        if not np.isfinite(self.speed) or self.speed <= 0:
            raise ValueError('USV_REPLAY_SPEED must be positive')
        self.node = Node()
        self.publisher = self.node.advertise('/navigation/replay_pose', Pose)
        self.camera_publisher = self.node.advertise('/gui/track', CameraTrack)
        self.camera_ready = False
        self.last_camera_try = -1
        self.headless = os.environ.get('USV_REPLAY_HEADLESS', '0') == '1'
        self.replay_origin = 0.0 if self.headless else None
        self.node.subscribe(CameraTrack, '/gui/currently_tracked', self.on_camera)
        self.last_log = -1
        log_path = Path(os.environ.get('USV_REPLAY_LOG', str(self.root/'outputs/step1/replay_commanded.csv')))
        self.log = log_path.open('w', buffering=1)
        self.writer = csv.writer(self.log)
        self.writer.writerow(['sim_time_s', 'truth_time_s', 'east_m', 'north_m', 'up_m'])
        print(f'[navigation] X500 truth replay ready, speed={self.speed}x', flush=True)

    def on_camera(self, msg):
        if msg.follow_target.name == 'navigation_uav' and msg.track_mode != CameraTrack.NONE:
            self.camera_ready = True

    def pre_update(self, info, ecm):
        if info.paused:
            return
        sim_t = info.sim_time.total_seconds()
        # GUI discovery/rendering can start after the server: retry until acknowledged.
        if not self.camera_ready and int(sim_t*2) != self.last_camera_try:
            self.last_camera_try = int(sim_t*2)
            tracking = CameraTrack(track_mode=CameraTrack.FOLLOW_LOOK_AT,
                                   follow_pgain=1, track_pgain=1)
            tracking.follow_target.name = tracking.track_target.name = 'navigation_uav'
            tracking.follow_offset.x, tracking.follow_offset.y, tracking.follow_offset.z = -3, -4, 2
            self.camera_publisher.publish(tracking)
        if self.replay_origin is None and self.camera_ready:
            self.replay_origin = sim_t+1.0
            print('[navigation] Camera follow ready; starting takeoff replay.', flush=True)
        elapsed = 0.0 if self.replay_origin is None else max(sim_t-self.replay_origin, 0.0)
        truth_t = min(elapsed*self.speed, self.times[-1])
        index = min(int(round(truth_t/(self.times[1]-self.times[0]))), len(self.times)-1)
        p = self.data['position_enu_m'][index]
        q = self.data['quaternion_xyzw_body_to_enu'][index]
        pose = Pose3d(Vector3d(*p), Quaterniond(q[3], q[0], q[1], q[2]))
        self.model.set_world_pose_cmd(ecm, pose)
        # Telemetry is the commanded truth pose; independent server pose is tested separately.
        if int(sim_t*10) != self.last_log:
            self.last_log = int(sim_t*10)
            self.writer.writerow([sim_t, float(self.times[index]), *p])
            msg = Pose(name='navigation_uav')
            msg.header.stamp.sec = int(self.times[index])
            msg.header.stamp.nsec = int(round((self.times[index] % 1)*1e9))
            msg.position.x, msg.position.y, msg.position.z = p
            msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
            self.publisher.publish(msg)

    def reset(self, info, ecm):
        self.last_log = -1
        self.replay_origin = 0.0 if self.headless else None


def get_system():
    return TruthReplay()
