import math

import cv2
import numpy as np
import pytest

from pinky_dashboard import calib_camera as cam
from pinky_dashboard import calib_imu
from pinky_dashboard import calib_odom as odo


def trial(kind, odom, gt=None, manual=None):
    return {'kind': kind, 'state': 'done', 'odom': odom, 'gt': gt, 'imu': None, 'manual': manual}


def test_radius_and_separation_recover_true_geometry():
    r_true, sep_true = 0.0275, 0.0985
    r, sep = odo.DEFAULT_WHEEL_RADIUS, odo.DEFAULT_WHEEL_SEPARATION
    # odom reports distances scaled by r/r_true and angles by (r/r_true)*(sep_true/sep)
    trials = [trial('straight', 1.0 * r / r_true, gt=1.0),
              trial('rotate', 4 * math.pi * (r / r_true) * (sep_true / sep), gt=4 * math.pi)]
    s = odo.summarize(trials, r, sep)
    assert s['proposed']['wheel_radius'] == pytest.approx(r_true, rel=1e-9)
    assert s['proposed']['wheel_separation'] == pytest.approx(sep_true, rel=1e-9)


def test_manual_overrides_automatic():
    t = trial('straight', 1.0, gt=1.0, manual=1.02)
    assert odo.actual_of(t) == (1.02, 'manual')


def test_motion_plan_reaches_target_with_simple_integrator():
    for kind, target in (('straight', 1.0), ('rotate', 4 * math.pi)):
        pose = [0.3, -0.2, 0.7]
        plan = odo.MotionPlan(kind, target, -1, 0.1 if kind == 'straight' else 0.8, tuple(pose))
        for _ in range(5000):
            v, w, done = plan.step(tuple(pose), 1 / 30)
            if done:
                break
            pose[2] += w / 30
            pose[0] += v / 30 * math.cos(pose[2])
            pose[1] += v / 30 * math.sin(pose[2])
        assert done
        assert plan.progress == pytest.approx(target, abs=0.01)


def synthetic_views(K, D, size, cols=8, rows=6, square=0.025):
    """Render a checkerboard through a known camera from several poses."""
    images = []
    poses = [((0, 0, 0), (-0.09, -0.06, 0.35)), ((0.3, 0, 0), (-0.12, -0.05, 0.4)),
             ((0, 0.35, 0), (-0.05, -0.08, 0.38)), ((-0.3, 0.2, 0.1), (-0.1, -0.04, 0.45)),
             ((0.2, -0.3, -0.1), (-0.06, -0.07, 0.33)), ((0, 0, 0.3), (-0.02, -0.08, 0.5)),
             ((0.25, 0.25, 0), (-0.14, -0.02, 0.42)), ((-0.2, -0.25, 0.2), (-0.03, -0.09, 0.37))]
    w, h = size
    for rvec, tvec in poses:
        img = np.full((h, w), 255, np.uint8)
        # each square as a polygon; board has (cols+1) x (rows+1) squares
        sq = []
        for j in range(rows + 1):          # 9 x 7 squares -> 8 x 6 inner corners
            for i in range(cols + 1):
                if (i + j) % 2 == 0:
                    quad = np.array([[i, j, 0], [i + 1, j, 0], [i + 1, j + 1, 0], [i, j + 1, 0]], np.float32) * square
                    sq.append(quad)
        pts, _ = cv2.projectPoints(np.concatenate(sq), np.array(rvec, float), np.array(tvec, float), K, D)
        for k in range(len(sq)):
            cv2.fillConvexPoly(img, np.round(pts[4 * k:4 * k + 4, 0] * 16).astype(np.int32), 0, cv2.LINE_AA, 4)
        images.append(cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_GRAY2BGR))
    return images


def test_camera_calibration_recovers_intrinsics(tmp_path):
    size = (640, 360)
    K = np.array([[480.0, 0, 322.0], [0, 482.0, 178.0], [0, 0, 1]])
    D = np.array([-0.12, 0.05, 0.0, 0.0, 0.0])
    corners = []
    views = []
    for img in synthetic_views(K, D, size):
        c = cam.find_corners(img, 8, 6)
        if c is not None:
            corners.append(c)
            views.append(cam.view_params(c, 8, 6, size))
    assert len(corners) >= 6
    result = cam.calibrate(corners, 8, 6, 25.0, size)
    assert result['rms'] < 0.5
    assert result['K'][0][0] == pytest.approx(480.0, rel=0.02)
    assert result['K'][1][2] == pytest.approx(178.0, abs=4)
    cov = cam.coverage(views)
    assert all(0 <= v <= 1 for v in cov.values())
    path = cam.save(result, str(tmp_path))
    import yaml
    data = yaml.safe_load(open(path))
    assert data['camera_matrix']['rows'] == 3 and len(data['projection_matrix']['data']) == 12


def test_imu_rest_stats_and_unit():
    rng = np.random.default_rng(0)
    samples = [(0.01 + rng.normal(0, 0.001), 0, 0, 0.1, 0.0, 9.80) for _ in range(200)]
    st = calib_imu.rest_stats(samples)
    assert st['gyro_bias'][0] == pytest.approx(0.01, abs=1e-3)
    assert abs(st['accel_norm_error_pct']) < 0.5
    deg = calib_imu.gyro_unit([(math.degrees(0.8), 0.8)] * 10)
    rad = calib_imu.gyro_unit([(0.8, 0.8)] * 10)
    assert deg['unit'] == 'deg/s' and rad['unit'] == 'rad/s'
