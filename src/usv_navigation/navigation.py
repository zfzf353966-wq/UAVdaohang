"""ENU / FLU 机械编排与 15 维右乘姿态误差 ESKF；不读取轨迹真值。"""
import numpy as np
from scipy.spatial.transform import Rotation


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


class INS:
    def __init__(self, config, gravity=9.80665):
        self.p = np.array(config['initial_position_enu_m'], dtype=float)
        self.v = np.array(config['initial_velocity_enu_mps'], dtype=float)
        self.r = Rotation.from_quat(config['initial_quaternion_xyzw'])
        self.ba = np.zeros(3); self.bg = np.zeros(3)
        self.g = np.array([0., 0., -gravity])

    def propagate(self, gyro, specific_force, dt):
        omega, force = gyro-self.bg, specific_force-self.ba
        mid = self.r*Rotation.from_rotvec(omega*dt/2)
        acceleration = mid.apply(force)+self.g
        self.p += self.v*dt+acceleration*dt*dt/2
        self.v += acceleration*dt
        self.r = self.r*Rotation.from_rotvec(omega*dt)
        return mid.as_matrix(), omega, force


class ESKF(INS):
    """Error order: dp, dv, dtheta_body, dba, dbg. Bias modeled as local random walks."""
    def __init__(self, config, imu, gnss):
        super().__init__(config, imu['gravity_mps2'])
        std = [config['initial_position_std_m']]*3+[config['initial_velocity_std_mps']]*3
        std += [np.deg2rad(config['initial_attitude_std_deg'])]*3
        std += [config['initial_accel_bias_std_mps2']]*3
        std += [np.deg2rad(config['initial_gyro_bias_std_degph']/3600)]*3
        self.P = np.diag(np.array(std)**2)
        self.noise = np.diag([imu['accel_white_density_mps2_sqrt_hz']**2]*3+
            [np.deg2rad(imu['gyro_white_density_degps_sqrt_hz'])**2]*3+
            [2*imu['accel_gm_sigma_mps2']**2/imu['accel_gm_correlation_s']]*3+
            [2*np.deg2rad(imu['gyro_gm_sigma_degph']/3600)**2/imu['gyro_gm_correlation_s']]*3)
        self.gnss_R = np.diag(np.array(gnss['white_sigma_enu_m'])**2+
                              np.array(gnss['multipath_sigma_enu_m'])**2)*config['gnss_covariance_scale']
        self.H = np.zeros((3, 15)); self.H[:, :3] = np.eye(3)
        self.updates = 0

    @staticmethod
    def error_matrices(rotation, omega, force):
        F = np.zeros((15, 15))
        F[:3, 3:6] = np.eye(3)
        F[3:6, 6:9] = -rotation@skew(force)
        F[3:6, 9:12] = -rotation
        F[6:9, 6:9] = -skew(omega)
        F[6:9, 12:15] = -np.eye(3)
        G = np.zeros((15, 12))
        G[3:6, :3] = -rotation
        G[6:9, 3:6] = -np.eye(3)
        G[9:12, 6:9] = np.eye(3)
        G[12:15, 9:12] = np.eye(3)
        return F, G

    def predict(self, gyro, specific_force, dt):
        rotation, omega, force = self.propagate(gyro, specific_force, dt)
        F, G = self.error_matrices(rotation, omega, force)
        eye = np.eye(15)
        phi = eye+F*dt+(F@F)*dt*dt/2
        # Midpoint noise transport gives a symmetric positive semidefinite Qd.
        noise_transport = (eye+F*dt/2)@G
        Qd = noise_transport@self.noise@noise_transport.T*dt
        self.P = phi@self.P@phi.T+Qd
        self.P = (self.P+self.P.T)/2

    def update_gnss(self, observed):
        residual = observed-self.p
        S = self.H@self.P@self.H.T+self.gnss_R
        K = np.linalg.solve(S, self.H@self.P).T
        delta = K@residual
        identity_minus_KH = np.eye(15)-K@self.H
        covariance = identity_minus_KH@self.P@identity_minus_KH.T+K@self.gnss_R@K.T
        self.p += delta[:3]; self.v += delta[3:6]
        self.r = self.r*Rotation.from_rotvec(delta[6:9])
        self.ba += delta[9:12]; self.bg += delta[12:15]
        reset = np.eye(15); reset[6:9, 6:9] -= skew(delta[6:9])/2
        self.P = reset@covariance@reset.T
        self.P = (self.P+self.P.T)/2
        self.updates += 1
        if np.linalg.eigvalsh(self.P).min() < -1e-10:
            raise FloatingPointError('Non-positive ESKF covariance')
        return residual, float(residual@np.linalg.solve(S, residual))


def run_navigation(imu, gnss, config, sensors, use_gnss):
    """Consumes measurements and initialization only; no ground truth argument."""
    # NpzFile decompresses on every indexing operation: materialize once.
    imu = {key: imu[key] for key in ['time_s', 'gyro_radps', 'specific_force_mps2']}
    gnss = {key: gnss[key] for key in ['time_s', 'position_enu_m', 'valid']}
    filter_ = ESKF(config, sensors['imu'], sensors['gnss']) if use_gnss else INS(config, sensors['imu']['gravity_mps2'])
    t = imu['time_s']; count = len(t)
    p, v, q, bias = np.empty((count, 3)), np.empty((count, 3)), np.empty((count, 4)), np.empty((count, 6))
    std = np.full((count, 3), np.nan)
    updated = np.zeros(count, dtype=bool); nis = np.full(count, np.nan)
    gnss_at = {round(float(time), 8): i for i, time in enumerate(gnss['time_s'])} if use_gnss else {}
    for k, current in enumerate(t):
        if k:
            dt = current-t[k-1]
            gyro = (imu['gyro_radps'][k-1]+imu['gyro_radps'][k])/2
            force = (imu['specific_force_mps2'][k-1]+imu['specific_force_mps2'][k])/2
            if use_gnss: filter_.predict(gyro, force, dt)
            else: filter_.propagate(gyro, force, dt)
        epoch = gnss_at.get(round(float(current), 8))
        if epoch is not None and gnss['valid'][epoch]:
            _, nis[k] = filter_.update_gnss(gnss['position_enu_m'][epoch])
            updated[k] = True
        p[k], v[k], q[k] = filter_.p, filter_.v, filter_.r.as_quat()
        bias[k] = np.r_[filter_.ba, filter_.bg]
        if use_gnss: std[k] = np.sqrt(np.maximum(np.diag(filter_.P)[:3], 0))
    return {'time_s': t, 'position_enu_m': p, 'velocity_enu_mps': v,
            'quaternion_xyzw_body_to_enu': q, 'bias_accel_then_gyro': bias,
            'position_std_m': std, 'gnss_updated': updated, 'gnss_nis': nis}
