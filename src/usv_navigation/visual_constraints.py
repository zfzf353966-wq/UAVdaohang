"""单目跨帧几何，未知深度三角化及结构无关的相对位姿约束。"""
import numpy as np
from scipy.linalg import qr
from scipy.stats import chi2
from .navigation import skew


def project(point, clone, camera):
    rotation = clone['r'].as_matrix()
    pc = rotation.T@(point-clone['p'])
    x, y, z = pc
    if z <= 0:
        return None
    fx, fy = camera['fx_px'], camera['fy_px']
    uv = np.array([fx*x/z+camera['cx_px'], fy*y/z+camera['cy_px']])
    jp = np.array([[fx/z, 0, -fx*x/z**2], [0, fy/z, -fy*y/z**2]])
    hf = jp@rotation.T
    hx = np.column_stack((-hf, jp@skew(pc)))
    return uv, hf, hx, z


def triangulate(clones, pixels, camera, config):
    """使用估计相机位姿；在首帧坐标系 DLT 初始化后优化三维点。"""
    first_r, first_p = clones[0]['r'].as_matrix(), clones[0]['p']
    rows, rays = [], []
    for clone, uv in zip(clones, pixels):
        r = clone['r'].as_matrix()
        rel_r, rel_t = r.T@first_r, r.T@(first_p-clone['p'])
        matrix = np.column_stack((rel_r, rel_t))
        x = (uv[0]-camera['cx_px'])/camera['fx_px']
        y = (uv[1]-camera['cy_px'])/camera['fy_px']
        rows.extend([x*matrix[2]-matrix[0], y*matrix[2]-matrix[1]])
        ray = r@np.array([x, y, 1.]); rays.append(ray/np.linalg.norm(ray))
    parallax = np.arccos(np.clip(np.dot(rays[0], rays[-1]), -1, 1))
    if parallax < np.deg2rad(config['minimum_parallax_deg']):
        return None
    _, _, vh = np.linalg.svd(np.array(rows))
    if abs(vh[-1, 3]) < 1e-10:
        return None
    point = first_p+first_r@(vh[-1, :3]/vh[-1, 3])
    for _ in range(4):
        residual, jacobian = [], []
        for clone, uv in zip(clones, pixels):
            prediction = project(point, clone, camera)
            if prediction is None: return None
            estimated, hf, _, depth = prediction
            if not config['minimum_depth_m'] < depth < config['maximum_depth_m']: return None
            residual.extend(uv-estimated); jacobian.extend(hf)
        step, _, rank, _ = np.linalg.lstsq(jacobian, residual, rcond=None)
        if rank < 3: return None
        point += step
        if np.linalg.norm(step) < 1e-5: break
    return point, float(parallax)


def feature_constraint(clones, pixels, point, camera, dimension):
    count = len(clones)
    residual = np.empty(2*count)
    hf = np.empty((2*count, 3)); hx = np.zeros((2*count, dimension))
    for i, (clone, pixel) in enumerate(zip(clones, pixels)):
        prediction = project(point, clone, camera)
        if prediction is None: return None
        uv, feature_jacobian, clone_jacobian, _ = prediction
        residual[2*i:2*i+2] = pixel-uv
        hf[2*i:2*i+2] = feature_jacobian
        hx[2*i:2*i+2, 15+6*i:21+6*i] = clone_jacobian
    q, _ = np.linalg.qr(hf, mode='complete')
    null = q[:, 3:].T
    return null@residual, null@hx, residual, float(np.linalg.norm(null@hf))


def build_constraints(clones, covariance, mean, camera, config):
    shared = set(clones[0]['observations'])
    for clone in clones[1:]: shared.intersection_update(clone['observations'])
    # Spatially cover the image; selection depends on measured pixels, never truth errors.
    ids = sorted(shared, key=lambda i: (int(clones[-1]['observations'][i][1]//60),
                                       int(clones[-1]['observations'][i][0]//80), i))
    if len(ids) > config['max_features']:
        ids = [ids[i] for i in np.linspace(0, len(ids)-1, config['max_features']).astype(int)]
    stack_h, stack_r, angles = [], [], []
    triangulated = 0; null_error = 0.
    sigma = config['pixel_sigma_for_filter']
    for id_ in ids:
        pixels = [clone['observations'][id_] for clone in clones]
        geometry = triangulate(clones, pixels, camera, config)
        if geometry is None: continue
        point, angle = geometry
        constraint = feature_constraint(clones, pixels, point, camera, covariance.shape[0])
        if constraint is None: continue
        r, h, raw_residual, null_norm = constraint
        triangulated += 1
        if np.max(np.abs(raw_residual)) > config['maximum_reprojection_px']: continue
        innovation = r-h@mean
        s = h@covariance@h.T+np.eye(len(r))*sigma**2
        statistic = innovation@np.linalg.solve(s, innovation)
        if statistic > chi2.ppf(config['feature_gate_probability'], len(r)): continue
        stack_h.append(h/sigma); stack_r.append(r/sigma); angles.append(angle)
        null_error = max(null_error, null_norm)
    diagnostics = {'shared_tracks': len(shared), 'triangulated': triangulated,
                   'accepted': len(stack_h), 'nullspace_max_error': null_error,
                   'median_parallax_deg': float(np.rad2deg(np.median(angles))) if angles else 0}
    if len(stack_h) < config['minimum_features']:
        return None, None, diagnostics
    h, residual = np.vstack(stack_h), np.concatenate(stack_r)
    # Whitened QR compression retains only informative relative-pose directions.
    q, r, permutation = qr(h, mode='economic', pivoting=True)
    rank = int(np.count_nonzero(np.abs(np.diag(r)) > 1e-7))
    compressed = np.zeros((rank, h.shape[1])); compressed[:, permutation] = r[:rank]
    diagnostics['constraint_rank'] = rank
    return compressed, q[:, :rank].T@residual, diagnostics
