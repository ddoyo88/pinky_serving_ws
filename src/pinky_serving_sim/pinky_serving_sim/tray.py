"""Add the real cafe accessories to the expanded Pinky URDF: cup holder v1 (behind the body, four ball
casters) and the front bumper v1, both from pinky_cafe_description (the CAD the robots really carry).

pinky_pro stays untouched: the launch file passes the patched URDF to both the MuJoCo bridge and
robot_state_publisher, so they show up in MuJoCo and RViz. Visuals are the CAD meshes; the holder's
collision is one box over its outline, lifted off the floor (the robot's own caster carries it in the
sim), so it collides with furniture but never drags on the floor. The MuJoCo lidar only ray-casts world
geoms, so neither appears in /scan. Colours: multi_sim.ACCESSORY_RGBA (MuJoCo drops URDF materials).
"""
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

from pinky_serving_sim.layout import LAYOUT, tray_box

BASE_Z = 0.028     # base_footprint -> base_link (pinky.urdf.xacro)
LIFT = 0.025       # holder collision box starts this high above the floor (m)
MM = '0.001 0.001 0.001'


def _visual(link, mesh, scale, xyz='0 0 0', rpy='0 0 0'):
    el = ET.SubElement(link, 'visual')
    ET.SubElement(el, 'origin', xyz=xyz, rpy=rpy)
    ET.SubElement(ET.SubElement(el, 'geometry'), 'mesh', filename=mesh, scale=scale)


def _fixed(root, name, child, xyz, rpy='0 0 0', parent='base_link'):
    j = ET.SubElement(root, 'joint', name=name, type='fixed')
    ET.SubElement(j, 'parent', link=parent)
    ET.SubElement(j, 'child', link=child)
    ET.SubElement(j, 'origin', xyz=xyz, rpy=rpy)


def _inertial(link, mass, xyz='0 0 0'):
    i = ET.SubElement(link, 'inertial')
    ET.SubElement(i, 'origin', xyz=xyz, rpy='0 0 0')
    ET.SubElement(i, 'mass', value=f'{mass:.5f}')
    ET.SubElement(i, 'inertia', ixx='1e-5', ixy='0', ixz='0', iyy='1e-5', iyz='0', izz='1e-5')


def add_tray(urdf_xml, layout_path=LAYOUT):
    raw = yaml.safe_load(Path(layout_path).read_text())
    t = tray_box(raw)                                   # footprint outline of the holder (layout robot.tray)
    share = Path(get_package_share_directory('pinky_cafe_description')) / 'config' / 'accessories'
    ch = yaml.safe_load((share / 'cup_holder_v1.yaml').read_text())['cup_holder']
    bu = yaml.safe_load((share / 'bumper_v1.yaml').read_text())['bumper']
    root = ET.fromstring(urdf_xml)

    # cup holder: mesh frame = base_link (mm)
    link = ET.SubElement(root, 'link', name='cup_holder_link')
    _visual(link, ch['mesh'], MM)
    col = ET.SubElement(link, 'collision')
    top = t['height'] - BASE_Z
    ET.SubElement(col, 'origin', xyz=f"{t['x']:.4f} 0 {(LIFT - BASE_Z + top) / 2:.4f}", rpy='0 0 0')
    ET.SubElement(ET.SubElement(col, 'geometry'), 'box',
                  size=f"{t['length']:.4f} {t['width']:.4f} {top - (LIFT - BASE_Z):.4f}")
    _inertial(link, ch['mass'], ' '.join(f'{v:.5f}' for v in ch['com']))
    _fixed(root, 'cup_holder_joint', 'cup_holder_link', '0 0 0')
    for i, (x, y, z, yaw) in enumerate(ch['casters']):       # visual only
        c = ET.SubElement(root, 'link', name=f'cup_holder_caster_{i}_link')
        _visual(c, ch['caster_mesh'], MM)
        _fixed(root, f'cup_holder_caster_{i}_joint', f'cup_holder_caster_{i}_link',
               f'{x} {y} {z}', f'3.14159265 0 {yaw}', parent='cup_holder_link')

    # front bumper (mesh in metres, frame = bumper_link)
    b = ET.SubElement(root, 'link', name='bumper_link')
    _visual(b, bu['visual_mesh'], ' '.join(str(v) for v in bu['mesh_scale']))
    _inertial(b, bu['mass'])
    _fixed(root, 'bumper_joint', 'bumper_link', f"{bu['offset_x']} {bu['offset_y']} {bu['offset_z']}")
    return ET.tostring(root, encoding='unicode')
