#!/usr/bin/env python3
"""Render the cafe MuJoCo scene to a PNG (README demo picture), no ROS needed.

  MUJOCO_GL=egl python3 scripts/render_scene.py                    # robot at serve_T6 -> docs/assets/cafe_mujoco.png
  MUJOCO_GL=egl python3 scripts/render_scene.py --pose pickup -o /tmp/x.png

Uses the scene cafe_sim.launch.py last generated (~/.cache/pinky_mujoco/scene.xml, robot + tray + world),
so launch the sim once after changing the layout. The robot is placed at a pose from config/poses.yaml.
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scene', default=str(Path(os.environ.get('PINKY_MODEL_DIR', Path.home() / '.cache/pinky_mujoco'))
                                           / 'scene.xml'))
    ap.add_argument('--pose', default='serve_T6', help='robot pose name in config/poses.yaml')
    ap.add_argument('-o', '--out', default=str(WS / 'docs/assets/cafe_mujoco.png'))
    ap.add_argument('--size', type=int, nargs=2, default=[1080, 720], metavar=('W', 'H'))
    a = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(a.scene)
    d = mujoco.MjData(m)
    p = yaml.safe_load(POSES.read_text())['poses'][a.pose]
    adr = m.joint('floating_base').qposadr[0]
    d.qpos[adr:adr + 2] = p['x'], p['y']
    d.qpos[adr + 3:adr + 7] = math.cos(p['yaw'] / 2), 0, 0, math.sin(p['yaw'] / 2)
    mujoco.mj_forward(m, d)

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = 1.2, 0.95, 0.0       # field centre
    cam.distance, cam.azimuth, cam.elevation = 2.9, 100, -50   # from the south, pickup on the left
    w, h = a.size
    with mujoco.Renderer(m, h, w) as r:
        r.update_scene(d, cam)
        img = r.render()
    from PIL import Image
    Image.fromarray(np.asarray(img)).save(a.out)
    print(f'{a.out} ({w}x{h}, robot at {a.pose})')


if __name__ == '__main__':
    main()
