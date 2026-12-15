"""传感器生成函数。输入真值，输出量测及仅供评估的误差分量。"""
import numpy as np
from scipy.signal import lfilter


def gauss_markov(rng, count, dt, sigma, correlation_s):
    """精确离散 OU 过程；初值从平稳分布抽取，sigma 为稳态标准差。"""
    sigma = np.broadcast_to(np.asarray(sigma, dtype=float), (3,))
    phi = np.exp(-dt/correlation_s)
    innovation = rng.normal(size=(count, 3))*sigma*np.sqrt(-np.expm1(-2*dt/correlation_s))
    innovation[0] = rng.normal(size=3)*sigma
    return lfilter([1], [1, -phi], innovation, axis=0)


def imu_errors(rng, count, dt, c):
    degph = np.pi/180/3600
    gyro_gm = gauss_markov(rng, count, dt, c['gyro_gm_sigma_degph']*degph,
                          c['gyro_gm_correlation_s'])
    accel_gm = gauss_markov(rng, count, dt, c['accel_gm_sigma_mps2'],
                           c['accel_gm_correlation_s'])
    gyro_white = rng.normal(size=(count, 3))*np.deg2rad(c['gyro_white_density_degps_sqrt_hz'])/np.sqrt(dt)
    accel_white = rng.normal(size=(count, 3))*c['accel_white_density_mps2_sqrt_hz']/np.sqrt(dt)
    gyro_bias = gyro_gm + np.array(c['gyro_constant_bias_degph'])*degph
    accel_bias = accel_gm + np.array(c['accel_constant_bias_mps2'])
    return gyro_bias+gyro_white, accel_bias+accel_white, gyro_bias, accel_bias, gyro_white, accel_white


def overlapping_allan(samples, dt):
    """重叠 Allan 偏差；输入为角速度/比力序列，输出保持相同单位。"""
    count = len(samples)
    m_values = np.unique(np.geomspace(1, min(int(500/dt), count//20), 55).astype(int))
    cumulative = np.vstack((np.zeros((1, samples.shape[1])), np.cumsum(samples, axis=0)))
    deviations = []
    for m in m_values:
        mean = (cumulative[m:]-cumulative[:-m])/m
        difference = mean[m:]-mean[:-m]
        deviations.append(np.sqrt(0.5*np.mean(difference*difference, axis=0)))
    return m_values*dt, np.array(deviations)


def allan_theory(tau, density, gm_sigma, correlation_s):
    """白噪声 + 连续 OU 理论曲线；最短 tau 的离散 OU 偏差可略有差异。"""
    a = tau/correlation_s
    term = (2*a+4*np.expm1(-a)-np.expm1(-2*a))/a**2
    small = a < 1e-3
    term[small] = (2/3*a[small] - a[small]**2/2 + 7/30*a[small]**3 - a[small]**4/12)
    return np.sqrt(density**2/tau + gm_sigma**2*term)


def make_landmarks(city, spacing):
    """建筑内侧墙、前后墙上的特征，不使用空中随机点。"""
    points, normals, owners = [], [], []
    for i, b in enumerate(city):
        x, y, z = b['center']; sx, sy, sz = b['size']
        side = 1 if b['name'].endswith('+1') else -1
        heights = np.arange(2, sz-1, spacing)
        xs = np.arange(x-sx/2+2, x+sx/2-1, spacing)
        ys = np.arange(y-sy/2+2, y+sy/2-1, spacing)
        for xx in xs:
            for zz in heights:
                points.append([xx, y-side*sy/2, zz]); normals.append([0, -side, 0]); owners.append(i)
        for sign in [-1, 1]:
            for yy in ys:
                for zz in heights:
                    points.append([x+sign*sx/2, yy, zz]); normals.append([sign, 0, 0]); owners.append(i)
    return np.array(points), np.array(normals), np.array(owners)


def project(points_camera, c):
    xy = points_camera[:, :2]/points_camera[:, 2, None]
    x, y = xy.T
    k1, k2, p1, p2, k3 = c['distortion_k1_k2_p1_p2_k3']
    r2 = x*x+y*y
    radial = 1+k1*r2+k2*r2*r2+k3*r2**3
    xd = x*radial+2*p1*x*y+p2*(r2+2*x*x)
    yd = y*radial+p1*(r2+2*y*y)+2*p2*x*y
    return np.column_stack((c['fx_px']*xd+c['cx_px'], c['fy_px']*yd+c['cy_px']))


def unoccluded(camera, points, boxes_min, boxes_max):
    """线段与所有建筑 AABB 求交；终点所在墙面不视为遮挡。"""
    if not len(points):
        return np.ones(0, dtype=bool)
    direction = points-camera
    direction = np.where(np.abs(direction) < 1e-12, 1e-12, direction)
    first = (boxes_min[None, :, :]-camera)/direction[:, None, :]
    second = (boxes_max[None, :, :]-camera)/direction[:, None, :]
    entry = np.minimum(first, second).max(axis=2)
    exit_ = np.maximum(first, second).min(axis=2)
    hit = (exit_ >= np.maximum(entry, 1e-7)) & (entry < 1-1e-7) & (exit_ > 1e-7)
    return ~hit.any(axis=1)


def observe_frame(position, rotation_body_to_nav, points, normals, city_bounds, c):
    rotation_camera_to_nav = rotation_body_to_nav @ np.array(c['rotation_camera_to_body'])
    camera = position + rotation_body_to_nav @ c['translation_body_m']
    delta = points-camera
    # Surface facing camera, range and front-facing optical depth.
    mask = ((np.sum(delta*normals, axis=1) < 0) &
            (np.sum(delta*delta, axis=1) < c['max_range_m']**2))
    ids = np.flatnonzero(mask)
    pc = delta[ids] @ rotation_camera_to_nav
    valid = pc[:, 2] > c['min_depth_m']
    ids, pc = ids[valid], pc[valid]
    uv = project(pc, c)
    valid = ((uv[:, 0] >= 3) & (uv[:, 0] < c['width_px']-3) &
             (uv[:, 1] >= 3) & (uv[:, 1] < c['height_px']-3))
    ids, uv = ids[valid], uv[valid]
    valid = unoccluded(camera, points[ids], *city_bounds)
    return ids[valid], uv[valid]
