"""从课程场景生成 PX4 动力学世界，不包含回放插件或运动学模型。"""
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WORLD = 'urban_canyon_px4'
MODEL = 'navigation_px4'


def generate():
    tree = ET.parse(ROOT/'simulation/worlds/urban_canyon.sdf')
    world = tree.getroot().find('world')
    world.set('name', WORLD)
    for include in list(world.findall('include')):
        world.remove(include)
    for plugin in list(world.findall('plugin')):
        world.remove(plugin)
    for short, cls in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                       ('scene-broadcaster', 'SceneBroadcaster'), ('contact', 'Contact'),
                       ('imu', 'Imu'), ('air-pressure', 'AirPressure'), ('air-speed', 'AirSpeed'),
                       ('apply-link-wrench', 'ApplyLinkWrench'), ('navsat', 'NavSat'),
                       ('magnetometer', 'Magnetometer')]:
        ET.SubElement(world, 'plugin', filename=f'gz-sim-{short}-system',
                      name=f'gz::sim::systems::{cls}')
    world.find('physics/max_step_size').text = '0.004'
    world.find('physics/real_time_factor').text = '1'
    ET.SubElement(world, 'magnetic_field').text = '6e-06 2.3e-05 -4.2e-05'
    coordinates = ET.SubElement(world, 'spherical_coordinates')
    for tag, text in [('surface_model', 'EARTH_WGS84'), ('world_frame_orientation', 'ENU'),
                      ('latitude_deg', '47.397971'), ('longitude_deg', '8.546164'), ('elevation', '0')]:
        ET.SubElement(coordinates, tag).text = text
    inc = ET.SubElement(world, 'include')
    ET.SubElement(inc, 'uri').text = 'model://x500'
    ET.SubElement(inc, 'name').text = MODEL
    ET.SubElement(inc, 'pose').text = '0 0 0.25 0 0 0'
    p = ET.SubElement(inc, 'plugin', filename='gz-sim-pose-publisher-system', name='gz::sim::systems::PosePublisher')
    for tag, text in [('publish_model_pose', 'true'), ('publish_link_pose', 'false'),
                      ('use_pose_vector_msg', 'true'), ('update_frequency', '50')]:
        ET.SubElement(p, tag).text = text
    p = ET.SubElement(inc, 'plugin', filename='gz-sim-joint-state-publisher-system',
                      name='gz::sim::systems::JointStatePublisher')
    ET.SubElement(p, 'topic').text = '/navigation_px4/joint_states'
    gui = world.find('gui')
    if gui is not None:
        world.remove(gui)
    # Fail closed if any replay mechanism accidentally enters the flight world.
    xml = ET.tostring(tree.getroot(), encoding='unicode')
    assert 'navigation_x500' not in xml and 'gazebo_replay' not in xml
    ET.indent(tree)
    target = ROOT/'simulation/worlds/urban_canyon_px4.sdf'
    tree.write(target, encoding='utf-8', xml_declaration=True)
    config = (ROOT/'simulation/gui.config').read_text().replace('navigation_uav', MODEL)
    (ROOT/'simulation/px4_gui.config').write_text(config)
    return target
