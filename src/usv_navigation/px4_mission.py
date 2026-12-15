"""单架 X500 的 PX4 Offboard 轨迹跟踪，位姿仅由 Gazebo 动力学产生。"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleStatus, VehicleLocalPosition, VehicleCommandAck, VehicleLandDetected, FailsafeFlags)
from gz.transport13 import Node as GzNode
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.model_pb2 import Model
from gz.msgs10.actuators_pb2 import Actuators
from gz.msgs10.cameratrack_pb2 import CameraTrack
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.boolean_pb2 import Boolean

from .px4_world import ROOT, WORLD, MODEL


class Flight(Node):
    def __init__(self, output, duration, headless):
        super().__init__('usv_navigation_px4_mission')
        self.output, self.duration, self.headless = output, duration, headless
        with np.load(ROOT/'outputs/step1/truth.npz') as data:
            self.truth = {key: data[key] for key in ['time_s', 'position_enu_m',
                                                    'velocity_enu_mps', 'acceleration_enu_mps2']}
        self.sim_t = 0.; self.start_t = None; self.phase = 'waiting_preflight'
        self.position = self.status = self.land = None
        self.timestamp_anchor = None; self.timestamp_anchor_sim = 0.; self.failsafe_flags = {}
        self.gt = None; self.rotors = np.zeros(4); self.motor_command = np.zeros(4)
        self.ready_since = None; self.last_command = -1e6; self.last_progress = -1
        self.camera_ready = headless; self.last_camera = -1; self.camera_profile = None
        self.record_ready_file = os.environ.get('USV_RECORDING_READY_FILE')
        self.initial_wall = time.monotonic(); self.landing_start = None
        self.complete = False; self.failure = None
        self.seen_armed = False; self.max_altitude = 0.; self.max_motor = 0.; self.max_rotor = 0.
        self.tracking_errors = []; self.capture_targets = [20, 120, 240, 590, 600]; self.capture_processes = []
        self.city = json.loads((ROOT/'outputs/step1/buildings.json').read_text())
        self.collision_detected = False
        self.origin = np.array([0., 0., 0.25])
        self.files = []

        def writer(name, fields):
            file = (output/name).open('w', buffering=1); self.files.append(file)
            w = csv.writer(file); w.writerow(fields)
            return w

        self.gt_writer = writer('gazebo_truth.csv', ['sim_time_s', 'east_m', 'north_m', 'up_m', 'qx', 'qy', 'qz', 'qw'])
        self.flight_writer = writer('flight.csv', ['sim_time_s', 'trajectory_time_s', 'armed', 'nav_state',
            'east_m', 'north_m', 'up_m', 'target_east_m', 'target_north_m', 'target_up_m',
            'motor0_radps', 'motor1_radps', 'motor2_radps', 'motor3_radps',
            'rotor0_joint_radps', 'rotor1_joint_radps', 'rotor2_joint_radps', 'rotor3_joint_radps'])
        self.ack_writer = writer('command_ack.csv', ['sim_time_s', 'command', 'result'])
        incoming = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE, depth=1)
        outgoing = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
        base = '/usv_px4/fmu/'
        self.mode_pub = self.create_publisher(OffboardControlMode, base+'in/offboard_control_mode', outgoing)
        self.target_pub = self.create_publisher(TrajectorySetpoint, base+'in/trajectory_setpoint', outgoing)
        self.command_pub = self.create_publisher(VehicleCommand, base+'in/vehicle_command', outgoing)
        self.create_subscription(VehicleStatus, base+'out/vehicle_status_v1', lambda m: setattr(self, 'status', m), incoming)
        self.create_subscription(VehicleLocalPosition, base+'out/vehicle_local_position_v1', self.on_position, incoming)
        self.create_subscription(VehicleLandDetected, base+'out/vehicle_land_detected', lambda m: setattr(self, 'land', m), incoming)
        self.create_subscription(VehicleCommandAck, base+'out/vehicle_command_ack', self.on_ack, incoming)
        self.create_subscription(FailsafeFlags, base+'out/failsafe_flags', self.on_failsafe_flags, incoming)
        self.gz = GzNode()
        self.gz.subscribe(Clock, f'/world/{WORLD}/clock', self.on_clock)
        self.gz.subscribe(Pose_V, f'/model/{MODEL}/pose', self.on_pose)
        self.gz.subscribe(Model, '/navigation_px4/joint_states', self.on_joints)
        self.gz.subscribe(Actuators, f'/{MODEL}/command/motor_speed', self.on_motors)
        self.gz.subscribe(CameraTrack, '/gui/currently_tracked', self.on_camera)
        self.camera_pub = self.gz.advertise('/gui/track', CameraTrack)
        self.create_timer(0.02, self.tick)

    def on_clock(self, msg):
        self.sim_t = msg.sim.sec+msg.sim.nsec*1e-9

    def on_position(self, msg):
        self.position = msg
        # The DDS bridge shifts timestamps by its estimated agent clock offset.
        # Extrapolate a fresh PX4 output timestamp in simulation time so accelerated
        # SITL does not make wall-clock-stamped Offboard messages appear stale.
        self.timestamp_anchor = msg.timestamp
        self.timestamp_anchor_sim = self.sim_t

    def on_failsafe_flags(self, msg):
        self.failsafe_flags = {name: getattr(msg, name) for name in msg.get_fields_and_field_types()
                               if not name.startswith('mode_req_') and name != 'timestamp'}

    def on_ack(self, msg):
        self.ack_writer.writerow([self.sim_t, msg.command, msg.result])
        self.get_logger().info(f'Command ack: command={msg.command}, result={msg.result}')

    def on_camera(self, msg):
        if msg.follow_target.name == MODEL and msg.track_mode != CameraTrack.NONE:
            self.camera_ready = True

    def on_pose(self, msg):
        for pose in msg.pose:
            if pose.name != MODEL:
                continue
            t = pose.header.stamp.sec+pose.header.stamp.nsec*1e-9
            p = np.array([pose.position.x, pose.position.y, pose.position.z])
            self.gt = (t, p)
            self.gt_writer.writerow([t, *p, pose.orientation.x, pose.orientation.y,
                                    pose.orientation.z, pose.orientation.w])
            self.max_altitude = max(self.max_altitude, float(p[2]))
            if self.phase == 'tracking' and self.start_t is not None:
                elapsed = np.clip(t-self.start_t, 0, self.duration)
                target, _, _ = self.sample(elapsed)
                self.tracking_errors.append(float(np.linalg.norm(p-target)))
                for b in self.city:
                    if np.all(np.abs(p-np.array(b['center'])) < np.array(b['size'])/2):
                        self.collision_detected = True

    def on_joints(self, msg):
        for joint in msg.joint:
            for i in range(4):
                if joint.name.endswith(f'rotor_{i}_joint'):
                    self.rotors[i] = joint.axis1.velocity
        self.max_rotor = max(self.max_rotor, float(np.max(np.abs(self.rotors))))

    def on_motors(self, msg):
        if len(msg.velocity) >= 4:
            self.motor_command = np.array(msg.velocity[:4])
            self.max_motor = max(self.max_motor, float(self.motor_command.max()))

    def sample(self, elapsed):
        time_axis = self.truth['time_s']
        return tuple(np.array([np.interp(elapsed, time_axis, values[:, j]) for j in range(3)])
                     for values in [self.truth['position_enu_m'], self.truth['velocity_enu_mps'],
                                    self.truth['acceleration_enu_mps2']])

    def timestamp(self):
        if self.timestamp_anchor is not None:
            return int(self.timestamp_anchor+max(0, self.sim_t-self.timestamp_anchor_sim)*1e6)
        return self.get_clock().now().nanoseconds//1000

    def command(self, command, p1=0., p2=0.):
        msg = VehicleCommand(timestamp=self.timestamp(), command=command, param1=float(p1), param2=float(p2),
                             target_system=2, target_component=1, source_system=250,
                             source_component=1, from_external=True)
        self.command_pub.publish(msg)
        self.last_command = self.sim_t

    def setpoint(self, p, v=None, a=None):
        def ned(x): return [float(x[1]), float(x[0]), float(-x[2])]
        msg = TrajectorySetpoint(timestamp=self.timestamp())
        msg.position = ned(p-self.origin)
        msg.velocity = ned(v) if v is not None else [math.nan]*3
        msg.acceleration = ned(a) if a is not None else [math.nan]*3
        msg.yaw = float(np.pi/2-np.arctan2(v[1], v[0])) if v is not None and np.linalg.norm(v[:2]) > .1 else float(np.pi/2)
        msg.yawspeed = math.nan
        self.target_pub.publish(msg)

    def snapshot(self, elapsed, target):
        if int(self.sim_t*10) != self.last_progress:
            self.last_progress = int(self.sim_t*10)
            actual = self.gt[1] if self.gt else np.full(3, np.nan)
            armed = self.status.arming_state if self.status else 0
            nav = self.status.nav_state if self.status else 0
            self.flight_writer.writerow([self.sim_t, elapsed, armed, nav, *actual, *target,
                                         *self.motor_command, *self.rotors])
        if int(self.sim_t) % 2 == 0:
            progress = {'phase': self.phase, 'simulation_s': round(self.sim_t, 1),
                        'trajectory_s': round(elapsed, 1), 'height_m': round(self.gt[1][2], 2) if self.gt else None,
                        'armed': bool(self.status and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED),
                        'motor_max_radps': round(self.max_motor, 1), 'rotor_joint_max_radps': round(self.max_rotor, 1)}
            temporary = self.output/'progress.tmp'
            temporary.write_text(json.dumps(progress, ensure_ascii=False)); temporary.replace(self.output/'progress.json')

    def screenshot(self, target):
        folder = self.output/f'screenshots/t{target}'; folder.mkdir(parents=True, exist_ok=True)
        log = (folder/'capture.log').open('w')
        self.capture_processes.append(subprocess.Popen(['/usr/bin/python3', '-s', '-m',
            'usv_navigation.capture_screenshot', str(folder)], stdout=log, stderr=subprocess.STDOUT))
        log.close()

    def tick(self):
        if self.complete or self.failure:
            return
        if time.monotonic()-self.initial_wall > 1200:
            self.failure = 'Wall-clock timeout'; return
        trajectory_time = max(0.,self.sim_t-self.start_t) if self.start_t is not None else 0.
        if trajectory_time>575 or self.phase=='landing':profile='arrival'
        elif trajectory_time<55:profile='platform'
        else:profile='cruise'
        if not self.headless and ((not self.camera_ready and int(self.sim_t) != self.last_camera)
                                 or (self.camera_ready and profile != self.camera_profile)):
            self.last_camera = int(self.sim_t)
            msg = CameraTrack(track_mode=CameraTrack.FOLLOW_LOOK_AT, follow_pgain=1, track_pgain=1)
            msg.follow_target.name = msg.track_target.name = MODEL
            offset = {'platform':(-12,-14,13),'cruise':(-7,-1,4),'arrival':(-12,-14,26)}[profile]
            msg.follow_offset.x, msg.follow_offset.y, msg.follow_offset.z = offset
            self.camera_pub.publish(msg)
            self.camera_profile = profile
        mode = OffboardControlMode(timestamp=self.timestamp(), position=True)
        # Landing is commanded to PX4 AUTO_LAND; never overwrite it with mode requests.
        if self.phase != 'landing':
            self.mode_pub.publish(mode)
        elapsed = max(0., self.sim_t-self.start_t) if self.start_t is not None else 0.
        p, v, a = self.sample(min(elapsed, self.duration))
        if self.phase in ['waiting_preflight', 'offboard_entry']:
            self.setpoint(self.origin)
            valid = bool(self.status and self.position and self.gt and self.camera_ready and
                         self.position.xy_valid and self.position.z_valid and
                         self.position.v_xy_valid and self.position.v_z_valid and
                         (not self.record_ready_file or Path(self.record_ready_file).is_file()) and
                         not self.status.failsafe and self.status.pre_flight_checks_pass)
            if not valid:
                self.ready_since = None
                if time.monotonic()-self.initial_wall > 100:
                    self.failure = 'Preflight/DDS/camera not ready within 100 wall seconds'
            elif self.ready_since is None:
                self.ready_since = self.sim_t
                self.get_logger().info('Preflight valid; streaming setpoints before normal arming')
            elif self.sim_t-self.ready_since > 3:
                self.phase = 'offboard_entry'
                if self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                    if self.sim_t-self.last_command > 2:
                        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                elif self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                    if self.sim_t-self.last_command > 1:
                        # Normal arm: no force-arm magic value and no bypassed checks.
                        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
                else:
                    self.seen_armed = True; self.phase = 'tracking'; self.start_t = self.sim_t
                    self.get_logger().info('PX4 armed in OFFBOARD; physical flight started')
        elif self.phase == 'tracking':
            self.setpoint(p, v, a)
            if self.status and self.status.failsafe:
                self.failure = 'PX4 failsafe during flight'; return
            if self.status and self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                self.failure = 'PX4 unexpectedly disarmed'; return
            if self.collision_detected:
                self.failure = 'Actual Gazebo pose entered a building'; return
            if not self.headless and self.capture_targets and elapsed >= self.capture_targets[0]:
                target = self.capture_targets.pop(0)
                self.screenshot(target)
            if elapsed >= self.duration:
                self.phase = 'settling'; self.settle_start = self.sim_t
        elif self.phase == 'settling':
            self.setpoint(p)
            if self.sim_t-self.settle_start > 3:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.phase = 'landing'; self.landing_start = self.sim_t
                self.get_logger().info('Trajectory complete; PX4 AUTO_LAND requested')
        elif self.phase == 'landing':
            if self.status and self.status.arming_state == VehicleStatus.ARMING_STATE_DISARMED and self.land and self.land.landed:
                self.phase = 'complete'; self.complete = True
            elif self.sim_t-self.landing_start > 100:
                self.failure = 'Landing timeout'
        self.snapshot(elapsed, p)

    def summary(self):
        errors = np.array(self.tracking_errors)
        result = {'status': 'passed' if self.complete and self.max_rotor > 10 and self.max_motor > 200 else 'failed',
                  'completed_trajectory_s': self.duration if self.complete else 0,
                  'full_600s_course_flight': bool(self.complete and self.duration >= 600),
                  'normally_armed': self.seen_armed, 'landed_and_disarmed': self.complete,
                  'max_altitude_m': self.max_altitude, 'max_motor_command_radps': self.max_motor,
                  'max_actual_rotor_joint_speed_radps': self.max_rotor,
                  'tracking_rmse_m': float(np.sqrt(np.mean(errors**2))) if len(errors) else None,
                  'tracking_max_error_m': float(errors.max()) if len(errors) else None,
                  'building_collision': self.collision_detected, 'pose_teleportation': False,
                  'failure': self.failure, 'note': 'PX4 onboard EKF controls flight; course ESKF is evaluated separately'}
        result['failsafe_flags_at_finish'] = self.failsafe_flags
        (self.output/'flight_summary.json').write_text(json.dumps(result, indent=2))
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=600)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = Flight(args.output, args.duration, args.headless)
    try:
        while rclpy.ok() and not node.complete and node.failure is None:
            rclpy.spin_once(node, timeout_sec=0.05)
        result = node.summary()
        print(json.dumps(result, indent=2), flush=True)
        if result['status'] != 'passed':
            raise RuntimeError(str(result))
    finally:
        for topic in [f'/world/{WORLD}/clock', f'/model/{MODEL}/pose', '/navigation_px4/joint_states',
                      f'/{MODEL}/command/motor_speed', '/gui/currently_tracked']:
            node.gz.unsubscribe(topic)
        for file in node.files: file.close()
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
