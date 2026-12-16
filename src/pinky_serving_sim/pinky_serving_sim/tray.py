"""Add the serving tray (config/cafe_layout.yaml robot.tray) to the expanded Pinky URDF.

pinky_pro stays untouched: the launch file passes the patched URDF to both the MuJoCo bridge
and robot_state_publisher, so the tray shows up in MuJoCo and RViz and collides with furniture.
The MuJoCo lidar only ray-casts world geoms, so the tray never appears in /scan.
"""
import xml.etree.ElementTree as ET

from pinky_serving_sim.layout import LAYOUT, tray_box

BASE_Z = 0.028     # base_footprint -> base_link (pinky.urdf.xacro)
PLATE = 0.005      # plate thickness (m)
WALL = 0.004       # rim / bracket thickness (m)


def _box(link, xyz, size, color_name, rgba):
    for tag in ('visual', 'collision'):
        el = ET.SubElement(link, tag)
        ET.SubElement(el, 'origin', xyz=' '.join(f'{v:.4f}' for v in xyz), rpy='0 0 0')
        g = ET.SubElement(el, 'geometry')
        ET.SubElement(g, 'box', size=' '.join(f'{v:.4f}' for v in size))
        if tag == 'visual':
            m = ET.SubElement(el, 'material', name=color_name)
            ET.SubElement(m, 'color', rgba=rgba)


def add_tray(urdf_xml, layout_path=LAYOUT):
    import yaml
    from pathlib import Path
    raw = yaml.safe_load(Path(layout_path).read_text())
    t = tray_box(raw)
    root = ET.fromstring(urdf_xml)
    link = ET.SubElement(root, 'link', name='tray_link')
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(inertial, 'mass', value='0.05')
    ET.SubElement(inertial, 'inertia', ixx='1e-4', ixy='0', ixz='0', iyy='1e-4', iyz='0', izz='1e-4')
    # tray_link frame: centre of the plate top surface
    L, W, rim = t['length'], t['width'], t['rim']
    white, rgba = 'tray_white', '0.95 0.95 0.92 1'
    _box(link, (0, 0, -PLATE / 2), (L, W, PLATE), white, rgba)
    for sx, sy, size in ((0, W / 2 - WALL / 2, (L, WALL, rim)), (0, -W / 2 + WALL / 2, (L, WALL, rim)),
                         (-L / 2 + WALL / 2, 0, (WALL, W, rim))):
        _box(link, (sx, sy, rim / 2), size, white, rgba)
    # bracket from the plate front edge down to the body's rear (just visual support, 30 mm tall)
    _box(link, (L / 2 + WALL / 2, 0, -0.015 - PLATE), (WALL, 0.08, 0.030), 'tray_grey', '0.6 0.6 0.62 1')
    joint = ET.SubElement(root, 'joint', name='tray_fixed_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='base_link')
    ET.SubElement(joint, 'child', link='tray_link')
    ET.SubElement(joint, 'origin', xyz=f"{t['x']:.4f} 0 {t['height'] - BASE_Z:.4f}", rpy='0 0 0')
    return ET.tostring(root, encoding='unicode')
