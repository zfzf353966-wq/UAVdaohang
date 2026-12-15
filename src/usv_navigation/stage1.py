"""生成连续真值轨迹和与其一致的城市峡谷；不生成传感器或估计结果。"""
from pathlib import Path
import argparse
import csv
import json
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[2]


def smooth(u):
    u = np.clip(u, 0, 1)
    return 10*u**3 - 15*u**4 + 6*u**5


def dsmooth(u):
    u = np.clip(u, 0, 1)
    return 30*u**2 * (1-u)**2


def ddsmooth(u):
    u = np.clip(u, 0, 1)
    return 60*u - 180*u**2 + 120*u**3


def smooth_integral(u):
    clipped = np.clip(u, 0, 1)
    return 2.5*clipped**4 - 3*clipped**5 + clipped**6 + np.maximum(u-1, 0)


def centerline(x):
    return 120*(smooth((x-500)/250) - smooth((x-1200)/250))


def trajectory(c):
    t = np.arange(round(c['duration_s']*c['imu_hz'])+1) / c['imu_hz']
    start, end, ramp = c['takeoff_s'], c['duration_s'], c['speed_ramp_s']
    cruise = c['east_distance_m'] / (end-start-ramp)
    u, w = (t-start)/ramp, (t-(end-ramp))/ramp
    x = cruise*ramp*(smooth_integral(u)-smooth_integral(w))
    vx = cruise*(smooth(u)-smooth(w))
    ax = cruise/ramp*(dsmooth(u)-dsmooth(w))
    y = centerline(x)
    dydx = 120/250*(dsmooth((x-500)/250)-dsmooth((x-1200)/250))
    d2ydx2 = 120/250**2*(ddsmooth((x-500)/250)-ddsmooth((x-1200)/250))
    h = c['flight_height_m']-0.25
    z = 0.25 + h*smooth(t/start)
    p = np.column_stack((x, y, z))
    v = np.column_stack((vx, dydx*vx, h/start*dsmooth(t/start)))
    a = np.column_stack((ax, d2ydx2*vx**2+dydx*ax, h/start**2*ddsmooth(t/start)))
    # ENU navigation frame, FLU body frame. R_nb maps body vectors into ENU.
    # Body thrust points along +z; align it with a-g and track horizontal heading.
    yaw = np.arctan2(dydx, np.ones_like(x))
    thrust = a + np.array([0, 0, 9.80665])
    zb = thrust / np.linalg.norm(thrust, axis=1)[:, None]
    heading = np.column_stack((np.cos(yaw), np.sin(yaw), np.zeros_like(yaw)))
    yb = np.cross(zb, heading)
    yb /= np.linalg.norm(yb, axis=1)[:, None]
    xb = np.cross(yb, zb)
    rot = Rotation.from_matrix(np.stack((xb, yb, zb), axis=2))
    q = rot.as_quat()  # x,y,z,w
    omega = np.empty_like(v)
    omega[1:-1] = (rot[:-2].inv()*rot[2:]).as_rotvec()*c['imu_hz']/2
    omega[0] = (rot[0].inv()*rot[1]).as_rotvec()*c['imu_hz']
    omega[-1] = (rot[-2].inv()*rot[-1]).as_rotvec()*c['imu_hz']
    return t, p, v, a, q, omega


def buildings(c):
    rng = np.random.default_rng(c['seed'])
    result = []
    for i, x in enumerate(np.arange(65, c['east_distance_m']-30, 65)):
        for side in [-1, 1]:
            height = float(rng.uniform(38, 75))
            result.append({'name': f'building_{i}_{side:+d}',
                           'center': [float(x), float(centerline(x)+side*40), height/2],
                           'size': [44, 30, height]})
    return result


def box(world, name, center, size, color, collision=True):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(map(str, [*center, 0, 0, 0]))
    link = ET.SubElement(model, 'link', name='link')
    for kind in (['collision', 'visual'] if collision else ['visual']):
        element = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(element, 'geometry')
        ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = ' '.join(map(str, size))
        if kind == 'visual':
            material = ET.SubElement(element, 'material')
            for tag in ['ambient', 'diffuse']:
                ET.SubElement(material, tag).text = color


def write_world(city, p, show_route_markers=None):
    # Gazebo ignores pose commands on static physics models. Derive a kinematic
    # display model with gravity disabled; keep upstream PX4 assets untouched.
    derived = ROOT/'simulation/models/navigation_x500'
    derived.mkdir(parents=True, exist_ok=True)
    model_tree = ET.parse(ROOT/'simulation/models/x500_base/model.sdf')
    model = model_tree.getroot().find('model')
    model.set('name', 'navigation_x500')
    for link in model.findall('link'):
        for tag, value in [('gravity', 'false'), ('kinematic', 'true')]:
            element = link.find(tag)
            if element is None:
                element = ET.SubElement(link, tag)
            element.text = value
    ET.indent(model_tree)
    model_tree.write(derived/'model.sdf', encoding='utf-8', xml_declaration=True)
    (derived/'model.config').write_text('<model><name>Navigation X500 replay</name><version>1.0</version>'
                                       '<sdf version="1.9">model.sdf</sdf></model>')
    (derived/'LICENSE').write_bytes((ROOT/'simulation/models/x500_base/LICENSE').read_bytes())
    sdf = ET.Element('sdf', version='1.9')
    world = ET.SubElement(sdf, 'world', name='urban_canyon')
    for filename, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                            ('scene-broadcaster', 'SceneBroadcaster')]:
        ET.SubElement(world, 'plugin', filename=f'gz-sim-{filename}-system',
                      name=f'gz::sim::systems::{name}')
    ET.SubElement(world, 'gravity').text = '0 0 -9.80665'
    light = ET.SubElement(world, 'light', name='sun', type='directional')
    ET.SubElement(light, 'direction').text = '-0.45 -0.3 -0.85'
    ET.SubElement(light, 'diffuse').text = '1 1 1 1'
    ET.SubElement(light, 'cast_shadows').text = 'true'
    ET.SubElement(light, 'intensity').text = '1.0'
    scene = ET.SubElement(world, 'scene')
    ET.SubElement(scene, 'ambient').text = '0.55 0.55 0.55 1'
    ET.SubElement(scene, 'background').text = '0.70 0.82 0.93 1'
    ET.SubElement(scene, 'grid').text = 'false'
    ET.SubElement(scene, 'shadows').text = 'true'
    from .city_scene import add_city
    add_city(world, city, p, show_markers=show_route_markers)
    physics = ET.SubElement(world, 'physics', name='replay_physics', type='ignored')
    ET.SubElement(physics, 'max_step_size').text = '0.01'
    ET.SubElement(physics, 'real_time_factor').text = '1.0'
    # Kinematic truth replay: exact same X500 mesh, no closed-loop PX4 flight.
    inc = ET.SubElement(world, 'include')
    ET.SubElement(inc, 'uri').text = 'model://navigation_x500'
    ET.SubElement(inc, 'name').text = 'navigation_uav'
    ET.SubElement(inc, 'static').text = 'false'
    ET.SubElement(inc, 'pose').text = '0 0 0.25 0 0 0'
    plugin = ET.SubElement(inc, 'plugin', filename='gz-sim-python-system-loader-system',
                           name='gz::sim::systems::PythonSystemLoader')
    ET.SubElement(plugin, 'module_name').text = 'usv_navigation.gazebo_replay'
    # Publish actual model state for independent replay verification.
    publisher = ET.SubElement(inc, 'plugin', filename='gz-sim-pose-publisher-system',
                              name='gz::sim::systems::PosePublisher')
    ET.SubElement(publisher, 'publish_model_pose').text = 'true'
    ET.SubElement(publisher, 'publish_link_pose').text = 'false'
    ET.SubElement(publisher, 'use_pose_vector_msg').text = 'true'
    ET.SubElement(publisher, 'update_frequency').text = '20'
    gui = ET.SubElement(world, 'gui')
    camera = ET.SubElement(gui, 'camera', name='overview')
    ET.SubElement(camera, 'pose').text = '-90 -150 130 0 0.55 0.7'
    path = ROOT/'simulation/worlds/urban_canyon.sdf'
    ET.indent(sdf)
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'config/scenario.json')
    args = parser.parse_args()
    c = json.loads(args.config.read_text())
    assert c['duration_s'] >= 600
    assert c['imu_hz'] == 50 and c['camera_hz'] == 10 and c['gnss_hz'] == 1
    assert 0 < c['takeoff_s'] < c['duration_s']-2*c['speed_ramp_s']
    assert len(c['gnss_outages_s']) == 2
    previous_end = 0
    for begin, end in c['gnss_outages_s']:
        assert previous_end <= begin < end <= c['duration_s'] and end-begin == 60
        previous_end = end
    t, p, v, a, q, omega = trajectory(c)
    city = buildings(c)
    # Independent geometric and differential checks before exporting anything.
    for b in city:
        inside = np.all(np.abs(p-np.array(b['center'])) < np.array(b['size'])/2+2, axis=1)
        assert not inside.any(), f"Trajectory intersects {b['name']} with 2 m inflation"
    velocity_check = float(np.max(np.abs(np.gradient(p, 1/c['imu_hz'], axis=0)[1:-1]-v[1:-1])))
    acceleration_check = float(np.max(np.abs(np.gradient(v, 1/c['imu_hz'], axis=0)[1:-1]-a[1:-1])))
    assert velocity_check < 1e-3 and acceleration_check < 1e-3
    assert np.allclose(np.linalg.norm(q, axis=1), 1)
    assert np.all(np.isfinite(np.column_stack((p, v, a, q, omega))))
    assert np.allclose(v[[0, -1]], 0, atol=1e-10)
    output = ROOT/'outputs/step1'
    output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output/'truth.npz', time_s=t, position_enu_m=p,
                        velocity_enu_mps=v, acceleration_enu_mps2=a,
                        quaternion_xyzw_body_to_enu=q, angular_velocity_body_radps=omega)
    with (output/'truth.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['time_s', 'east_m', 'north_m', 'up_m', 've_mps', 'vn_mps', 'vu_mps',
                         'ae_mps2', 'an_mps2', 'au_mps2', 'qx', 'qy', 'qz', 'qw',
                         'wx_radps', 'wy_radps', 'wz_radps'])
        writer.writerows(np.column_stack((t, p, v, a, q, omega)))
    (output/'buildings.json').write_text(json.dumps(city, indent=2))
    (output/'config_used.json').write_text(json.dumps(c, indent=2))
    summary = {'stage': 1, 'duration_s': float(t[-1]), 'truth_samples': len(t),
               'path_length_m': float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()),
               'max_speed_mps': float(np.linalg.norm(v, axis=1).max()),
               'max_acceleration_mps2': float(np.linalg.norm(a, axis=1).max()),
               'building_count': len(city), 'velocity_check_max_mps': velocity_check,
               'acceleration_check_max_mps2': acceleration_check,
               'collision_check_2m_margin': 'passed', 'gnss_outages_s': c['gnss_outages_s'],
               'scope': 'truth and Gazebo kinematic replay; no navigation estimator or controlled flight'}
    (output/'summary.json').write_text(json.dumps(summary, indent=2))
    fig, axes = plt.subplots(3, 1, figsize=(14, 10), constrained_layout=True)
    for b in city:
        x, y, _ = b['center']; sx, sy, _ = b['size']
        axes[0].add_patch(Rectangle((x-sx/2, y-sy/2), sx, sy, color='slategray', alpha=0.6))
    axes[0].plot(p[:, 0], p[:, 1], color='tab:blue', label='Truth')
    for begin, end in c['gnss_outages_s']:
        mask = (t >= begin) & (t < end)
        axes[0].plot(p[mask, 0], p[mask, 1], color='tab:red', linewidth=3)
        axes[1].axvspan(begin, end, color='tab:red', alpha=0.15)
        axes[2].axvspan(begin, end, color='tab:red', alpha=0.15)
    axes[0].set(xlabel='East (m)', ylabel='North (m)', title='Urban canyon / red: planned GNSS outages')
    axes[0].axis('equal')
    axes[1].plot(t, p[:, 2]); axes[1].set(xlabel='Time (s)', ylabel='Height (m)')
    axes[2].plot(t, np.linalg.norm(v, axis=1), label='Speed (m/s)')
    axes[2].plot(t, np.linalg.norm(a, axis=1), label='Acceleration (m/s²)')
    axes[2].set(xlabel='Time (s)'); axes[2].legend()
    for ax in axes: ax.grid(alpha=0.2)
    fig.savefig(output/'scenario.png', dpi=150)
    plt.close(fig)
    write_world(city, p)
    print(json.dumps(summary, indent=2))
    print(f'Outputs: {output}')


if __name__ == '__main__':
    main()
