"""带相机随机克隆的 ESKF。输入只有量测/标定，不导入真值或地图文件。"""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from .navigation import ESKF, skew
from .visual_constraints import build_constraints


class ClonedESKF(ESKF):
    def __init__(self, config, sensors, visual_config):
        super().__init__(config, sensors['imu'], sensors['gnss'])
        self.mean = np.zeros(15)
        self.clones = []
        self.camera = sensors['camera']; self.config_vio = visual_config
        self.position_feedback = np.zeros(3)
        self.velocity_feedback = np.zeros(3)
        self.attitude_feedback = np.zeros(3)

    def predict(self, gyro, specific_force, dt):
        rotation, omega, force = self.propagate(gyro, specific_force, dt)
        f, g = self.error_matrices(rotation, omega, force)
        phi = np.eye(15)+f*dt+f@f*dt**2/2
        noise_transport = (np.eye(15)+f*dt/2)@g
        qd = noise_transport@self.noise@noise_transport.T*dt
        self.P[:15, :15] = phi@self.P[:15, :15]@phi.T+qd
        if self.P.shape[0] > 15:
            self.P[:15, 15:] = phi@self.P[:15, 15:]
            self.P[15:, :15] = self.P[:15, 15:].T
        self.mean[:15] = phi@self.mean[:15]
        self.P = (self.P+self.P.T)/2

    def measurement_update(self, h, residual, covariance):
        innovation = residual-h@self.mean
        s = h@self.P@h.T+covariance
        k = np.linalg.solve(s, h@self.P).T
        self.mean += k@innovation
        a = np.eye(len(self.P))-k@h
        self.P = a@self.P@a.T+k@covariance@k.T
        self.P = (self.P+self.P.T)/2

    def observe_gnss(self, z):
        h = np.zeros((3, len(self.P))); h[:, :3] = np.eye(3)
        self.measurement_update(h, z-self.p, self.gnss_R)

    def feedback(self, dt):
        c = self.config_vio
        alpha = min(1., dt/c['feedback_time_constant_s'])
        alpha = min(alpha, c['maximum_position_feedback_mps']*dt/max(np.linalg.norm(self.mean[:3]), 1e-12))
        # Delay only the common global translation. Velocity, attitude and bias
        # must follow the posterior promptly; delaying them during a large
        # position recovery makes gravity compensation inconsistent.
        global_translation = self.mean[:3].copy()
        delta = self.mean.copy()
        delta[:3] = global_translation*alpha
        remaining_rotation = np.zeros(3)
        if c.get('smooth_velocity_attitude', False):
            # Independent bounds: a large position correction must never slow
            # the gravity/attitude correction by the position feedback ratio.
            for part, tau, rate in [(slice(3, 6), c['velocity_feedback_time_constant_s'],
                                    c['maximum_velocity_feedback_mps2']),
                                   (slice(6, 9), c['attitude_feedback_time_constant_s'],
                                    np.deg2rad(c['maximum_attitude_feedback_degps']))]:
                fraction = min(1., dt/tau, rate*dt/max(np.linalg.norm(self.mean[part]), 1e-12))
                delta[part] *= fraction
            remaining_rotation = self.r.apply(self.mean[6:9]-delta[6:9])
        for i in range(len(self.clones)):
            start = 15+6*i
            delta[start:start+3] -= global_translation*(1-alpha)
            if c.get('smooth_velocity_attitude', False):
                # Leave a common infinitesimal rotation in the pending mean;
                # inject relative clone corrections immediately.
                delta[start:start+3] -= np.cross(remaining_rotation, self.clones[i]['p']-self.p)
                delta[start+3:start+6] -= self.clones[i]['r'].inv().apply(remaining_rotation)
        self.p += delta[:3]; self.v += delta[3:6]
        self.r = self.r*Rotation.from_rotvec(delta[6:9])
        self.ba += delta[9:12]; self.bg += delta[12:15]
        reset = np.eye(len(self.P)); reset[6:9, 6:9] -= skew(delta[6:9])/2
        for i, clone in enumerate(self.clones):
            start = 15+6*i
            clone['p'] += delta[start:start+3]
            clone['r'] = clone['r']*Rotation.from_rotvec(delta[start+3:start+6])
            reset[start+3:start+6, start+3:start+6] -= skew(delta[start+3:start+6])/2
        self.mean = reset@(self.mean-delta)
        self.P = reset@self.P@reset.T
        self.P = (self.P+self.P.T)/2
        self.position_feedback = delta[:3]
        self.velocity_feedback = delta[3:6]
        self.attitude_feedback = delta[6:9]

    def add_camera(self, time, observations):
        rb = self.r.as_matrix(); rbc = np.array(self.camera['rotation_camera_to_body'])
        translation = np.array(self.camera['translation_body_m'])
        clone = {'time': time, 'p': self.p+rb@translation,
                 'r': self.r*Rotation.from_matrix(rbc), 'observations': observations}
        j = np.zeros((6, len(self.P))); j[:3, :3] = np.eye(3)
        j[:3, 6:9] = -rb@skew(translation); j[3:, 6:9] = rbc.T
        cross = self.P@j.T
        self.P = np.block([[self.P, cross], [cross.T, j@cross]])
        self.mean = np.r_[self.mean, j@self.mean]
        self.clones.append(clone)

    def clear_cameras(self):
        self.P = self.P[:15, :15].copy(); self.mean = self.mean[:15].copy(); self.clones = []

    def visual_update(self):
        h, residual, diagnostics = build_constraints(self.clones, self.P, self.mean, self.camera, self.config_vio)
        if h is not None and len(h):
            self.measurement_update(h, residual, np.eye(len(h)))
            diagnostics['updated'] = True
            first, last = self.clones[0], self.clones[-1]
            first_r = first['r']*Rotation.from_rotvec(self.mean[18:21])
            last_start = 15+6*(len(self.clones)-1)
            last_r = last['r']*Rotation.from_rotvec(self.mean[last_start+3:last_start+6])
            first_p = first['p']+self.mean[15:18]
            last_p = last['p']+self.mean[last_start:last_start+3]
            diagnostics['relative_translation_camera0_m'] = first_r.inv().apply(last_p-first_p).tolist()
            diagnostics['relative_quaternion_xyzw'] = (first_r.inv()*last_r).as_quat().tolist()
            diagnostics['relative_pose_interval_s'] = last['time']-first['time']
        else: diagnostics['updated'] = False
        self.clear_cameras()
        return diagnostics


def camera_frames(camera_data, calibration):
    counts = camera_data['feature_count']
    offsets = np.r_[0, np.cumsum(counts)]
    ids = camera_data['landmark_id']; pixels = camera_data['pixel_uv']
    k = np.array([[calibration['fx_px'], 0, calibration['cx_px']],
                  [0, calibration['fy_px'], calibration['cy_px']], [0, 0, 1.]])
    distortion = np.array(calibration['distortion_k1_k2_p1_p2_k3'])
    return offsets, ids, pixels, k, distortion


def run_switching(imu, gnss, camera_data, config, sensors, visual_config, enable_visual=True,
                  drop_camera_intervals=()):
    """Streaming switched filter; mode flags come only from GNSS validity and visual health."""
    imu = {key: imu[key] for key in ['time_s', 'gyro_radps', 'specific_force_mps2']}
    gnss = {key: gnss[key] for key in ['time_s', 'position_enu_m', 'valid']}
    offsets, feature_ids, pixels, camera_k, distortion = camera_frames(camera_data, sensors['camera'])
    frame_times = camera_data['frame_time_s']
    f = ClonedESKF(config, sensors, visual_config)
    t = imu['time_s']; n = len(t)
    positions = np.empty((n, 3)); velocities = np.empty((n, 3)); quaternions = np.empty((n, 4))
    std = np.empty((n, 3)); pending = np.empty((n, 15)); feedback = np.zeros((n, 3))
    velocity_feedback = np.zeros((n, 3)); attitude_feedback = np.zeros((n, 3))
    mode = np.zeros(n, dtype=np.int8); used_gnss = np.zeros(n, dtype=bool); used_visual = np.zeros(n, dtype=bool)
    visual_log, events = [], []
    gnss_epochs = {round(float(x), 8): i for i, x in enumerate(gnss['time_s'])}
    frame_epochs = {round(float(x), 8): i for i, x in enumerate(frame_times)}
    keyframe_stride = round((1/(frame_times[1]-frame_times[0]))/visual_config['keyframe_hz'])
    gnss_available = bool(gnss['valid'][0]); recovery_until = -1.; last_visual_ok = True
    recovery_pending = False
    last_mode = None
    for i, time in enumerate(t):
        dt = time-t[i-1] if i else 1/50
        if i:
            gyro = (imu['gyro_radps'][i-1]+imu['gyro_radps'][i])/2
            force = (imu['specific_force_mps2'][i-1]+imu['specific_force_mps2'][i])/2
            f.predict(gyro, force, dt)
        key = round(float(time), 8)
        epoch = gnss_epochs.get(key)
        if epoch is not None:
            available = bool(gnss['valid'][epoch])
            if available != gnss_available:
                events.append({'time_s': float(time), 'event': 'GNSS_recovered' if available else 'GNSS_lost',
                               'hard_position_reset_m': 0.})
                if available:
                    recovery_until = time+visual_config['recovery_duration_s']; f.clear_cameras()
                    recovery_pending = True
                else: last_visual_ok = True
            gnss_available = available
            if available:
                f.observe_gnss(gnss['position_enu_m'][epoch]); used_gnss[i] = True
        frame = frame_epochs.get(key)
        if enable_visual and frame is not None and frame % keyframe_stride == 0:
            begin, end = offsets[frame:frame+2]
            observations = {}
            dropped = any(b <= time < e for b, e in drop_camera_intervals)
            if end > begin and not dropped:
                uv = cv2.undistortPoints(pixels[begin:end].reshape(-1, 1, 2), camera_k, distortion, P=camera_k).reshape(-1, 2)
                observations = {int(id_): point for id_, point in zip(feature_ids[begin:end], uv)}
            if not gnss_available and len(observations) < visual_config['minimum_features']:
                last_visual_ok = False; f.clear_cameras()
            else:
                f.add_camera(float(time), observations)
                if len(f.clones) == visual_config['window_frames']:
                    if not gnss_available:
                        diagnostic = f.visual_update(); diagnostic['time_s'] = float(time)
                        visual_log.append(diagnostic)
                        last_visual_ok = diagnostic['updated']; used_visual[i] = last_visual_ok
                    else:
                        # Camera standby: keep most recent three unconsumed frames.
                        f.clones.pop(0)
                        indices = np.r_[np.arange(15), np.arange(21, f.P.shape[0])]
                        f.P = f.P[np.ix_(indices, indices)]; f.mean = f.mean[indices]
        f.feedback(dt)
        if recovery_pending and time >= recovery_until and np.linalg.norm(f.mean[:3]) < 1:
            recovery_pending = False
        code = (4 if recovery_pending else 1) if gnss_available else (2 if enable_visual and last_visual_ok else 3)
        mode[i] = code
        if code != last_mode:
            events.append({'time_s': float(time), 'event': 'mode_change', 'mode': int(code)})
            last_mode = code
        positions[i], velocities[i], quaternions[i] = f.p, f.v, f.r.as_quat()
        std[i] = np.sqrt(np.maximum(np.diag(f.P)[:3], 0)); pending[i] = f.mean[:15]
        feedback[i] = f.position_feedback
        velocity_feedback[i] = f.velocity_feedback
        attitude_feedback[i] = f.attitude_feedback
    result = {'time_s': t, 'position_enu_m': positions, 'velocity_enu_mps': velocities,
              'quaternion_xyzw_body_to_enu': quaternions, 'position_std_m': std,
              'pending_error_state': pending, 'position_feedback_m': feedback,
              'velocity_feedback_mps': velocity_feedback, 'attitude_feedback_rad': attitude_feedback,
              'mode': mode, 'gnss_updated': used_gnss, 'visual_updated': used_visual}
    return result, visual_log, events
