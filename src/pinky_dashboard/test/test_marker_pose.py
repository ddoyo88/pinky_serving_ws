"""상부 카메라 마커 -> 로봇 위치 (marker_pose): the real camera pose, synthetic marker corners."""
import math

import cv2
import numpy as np

from pinky_dashboard.marker_pose import fit, robot_pose, wrap

CAM = {'f': 640.0, 'c': [640.0, 400.0], 'rvec': [2.512348, -0.022924, 0.052497], 'tvec': [-689.75, 395.27, 582.74]}
TRUE = {'z': 0.118, 'dx': -0.02, 'dy': 0.005, 'dyaw': math.pi / 2}     # marker 118 mm up, 2 cm behind, turned 90°
SIDE = 0.04


def corners(pose, cal=TRUE, noise=0.0, rng=np.random.default_rng(1)):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    mx, my = x + c * cal['dx'] - s * cal['dy'], y + s * cal['dx'] + c * cal['dy']
    my_yaw = yaw + cal['dyaw']
    ux, uy = math.cos(my_yaw), math.sin(my_yaw)          # marker top edge (left -> right)
    vx, vy = -uy, ux                                     # marker "up" in the floor plane
    h = SIDE / 2
    pts = [(mx - h * ux + h * vx, my - h * uy + h * vy), (mx + h * ux + h * vx, my + h * uy + h * vy),
           (mx + h * ux - h * vx, my + h * uy - h * vy), (mx - h * ux - h * vx, my - h * uy - h * vy)]
    P = np.array([[px * 1000, py * 1000, cal['z'] * 1000] for px, py in pts])
    K = np.array([[CAM['f'], 0, CAM['c'][0]], [0, CAM['f'], CAM['c'][1]], [0, 0, 1.0]])
    out, _ = cv2.projectPoints(P, np.array(CAM['rvec']), np.array(CAM['tvec']), K, None)
    return out.reshape(4, 2) + rng.normal(0, noise, (4, 2))


def test_pose_from_known_calibration():
    for pose in ((0.19, 0.38, 0.0), (1.1, 0.75, 2.0), (0.6, 0.2, -1.2)):
        x, y, yaw = robot_pose(CAM, corners(pose), TRUE)
        assert math.dist((x, y), pose[:2]) < 0.002 and abs(wrap(yaw - pose[2])) < 0.01


def test_one_sample_fits_offset_at_default_z():
    res = fit(CAM, [{'pose': [0.19, 0.38, 0.0], 'corners': corners((0.19, 0.38, 0.0))}])
    assert res['z'] == 0.10 and abs(wrap(res['dyaw'] - TRUE['dyaw'])) < 0.02
    x, y, _ = robot_pose(CAM, corners((0.19, 0.38, 0.0)), res)     # right where it was calibrated
    assert math.dist((x, y), (0.19, 0.38)) < 0.003


def test_samples_far_apart_fit_height():
    poses = [(0.19, 0.38, 0.0), (0.19, 0.58, 0.0), (1.05, 0.80, 1.57), (0.55, 0.25, 3.1)]
    res = fit(CAM, [{'pose': list(p), 'corners': corners(p, noise=0.5)} for p in poses])
    assert abs(res['z'] - TRUE['z']) < 0.012 and res['err'] < 0.01
    for p in ((1.2, 0.5, 0.7), (0.4, 0.8, -2.0)):          # a pose not in the samples
        x, y, yaw = robot_pose(CAM, corners(p), res)
        assert math.dist((x, y), p[:2]) < 0.015 and abs(wrap(yaw - p[2])) < 0.05
