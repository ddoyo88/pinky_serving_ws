#!/usr/bin/env python3
"""Render the cafe MuJoCo scene to a PNG (README demo picture), no ROS needed.

  MUJOCO_GL=egl python3 scripts/render_scene.py        # 서빙 1 at serve_T6, 서빙 2 at waiting_2 -> docs/assets/cafe_mujoco.png
  MUJOCO_GL=egl python3 scripts/render_scene.py --pose serving1=pickup serving2=serve_T1 -o /tmp/x.png

Uses the two-robot scene the dashboard sim (multi_sim) last generated
(~/.cache/pinky_mujoco/cafe_multi/scene_multi.xml), so launch the sim once after changing the layout.
Each robot is placed at a pose from config/poses.yaml; the camera looks at the middle of the floor.
"""
import argparse
import math
import os
from pathlib import Path

import mujoco
import numpy as np
import yaml

WS = Path(__file__).resolve().parents[1]
POSES = WS / 'src/pinky_serving_sim/config/poses.yaml'
LAYOUT = WS / 'src/pinky_serving_sim/config/cafe_layout.yaml'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scene', default=str(Path(os.environ.get('PINKY_MODEL_DIR', Path.home() / '.cache/pinky_mujoco'))
                                           / 'cafe_multi' / 'scene_multi.xml'))
    ap.add_argument('--pose', nargs='+', default=['serving1=serve_T6', 'serving2=waiting_2'],
                    help='robot=pose (pose name in config/poses.yaml)')
    ap.add_argument('-o', '--out', default=str(WS / 'docs/assets/cafe_mujoco.png'))
    ap.add_argument('--size', type=int, nargs=2, default=[1080, 720], metavar=('W', 'H'))
    a = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(a.scene)
    d = mujoco.MjData(m)
    poses = yaml.safe_load(POSES.read_text())['poses']
    for item in a.pose:
        robot, name = item.split('=', 1)
        p = poses[name]
        adr = m.joint(f'{robot}_floating_base').qposadr[0]
        d.qpos[adr:adr + 2] = p['x'], p['y']
        d.qpos[adr + 3:adr + 7] = math.cos(p['yaw'] / 2), 0, 0, math.sin(p['yaw'] / 2)
    mujoco.mj_forward(m, d)
    fw, fh = (v / 1000 for v in yaml.safe_load(LAYOUT.read_text())['field']['size'])

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = fw / 2 + 0.05, fh / 2 + 0.05, 0.0       # floor centre
    cam.distance, cam.azimuth, cam.elevation = 1.25 * max(fw, fh * 1.5), 100, -50   # from the south, pickup on the left
    w, h = a.size
    with mujoco.Renderer(m, h, w) as r:
        r.update_scene(d, cam)
        img = r.render()
    from PIL import Image
    Image.fromarray(np.asarray(img)).save(a.out)
    print(f'{a.out} ({w}x{h}, {" · ".join(a.pose)})')


if __name__ == '__main__':
    main()
