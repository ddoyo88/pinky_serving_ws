"""Camera intrinsic calibration with a checkerboard (no ROS).

Same procedure as pinklab-art/pinky_study 1_pinky_blue/part3/01_calibration.md:
8 x 6 inner corners, 25 mm squares, about 10 views moved around the image.
pinkylib's Camera.calibration_camera() is not public, so this is the standard
OpenCV pipeline; the result is written in the ROS camera_info YAML format
(camera_calibration_parsers) so camera drivers and image_proc can load it.
"""
import math
import os
import time

import cv2
import numpy as np
import yaml

DEFAULT_COLS = 8
DEFAULT_ROWS = 6
DEFAULT_SQUARE_MM = 25.0
DETECT_WIDTH = 480          # live preview detection runs on a downscaled frame

FIND_FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
SUBPIX = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


def to_gray(image):
    return image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)


def find_corners(image, cols, rows, fast=False):
    """Inner corners (N x 1 x 2 float32, full resolution) or None."""
    gray = to_gray(image)
    scale = 1.0
    if fast and gray.shape[1] > DETECT_WIDTH:
        scale = DETECT_WIDTH / gray.shape[1]
        small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    else:
        small = gray
    flags = FIND_FLAGS | (cv2.CALIB_CB_FAST_CHECK if fast else 0)
    ok, corners = cv2.findChessboardCorners(small, (cols, rows), flags)
    if not ok:
        return None
    corners = corners / scale
    if not fast or scale != 1.0:
        corners = cv2.cornerSubPix(gray, corners.astype(np.float32), (11, 11), (-1, -1), SUBPIX)
    return corners.astype(np.float32)


def view_params(corners, cols, rows, size):
    """Where the board sits in the image, like ROS camera_calibration: x, y, size, skew in 0..1."""
    w, h = size
    pts = corners.reshape(-1, 2)
    hull = cv2.convexHull(pts)
    area = cv2.contourArea(hull)
    up_left, up_right = pts[0], pts[cols - 1]
    down_right, down_left = pts[-1], pts[-cols]

    def angle(a, b, c):
        ab, cb = a - b, c - b
        return math.acos(np.dot(ab, cb) / (np.linalg.norm(ab) * np.linalg.norm(cb) + 1e-9))

    skew = min(1.0, 2.0 * abs(math.pi / 2 - angle(up_left, up_right, down_right)))
    mean = pts.mean(axis=0)
    return {
        'x': float(np.clip((mean[0] - 0.0) / w, 0, 1)),
        'y': float(np.clip(mean[1] / h, 0, 1)),
        'size': float(math.sqrt(area / (w * h))),
        'skew': float(skew),
    }


def coverage(views):
    """Spread of each parameter over captured views, 0..1 (1 = well covered)."""
    if not views:
        return {'x': 0.0, 'y': 0.0, 'size': 0.0, 'skew': 0.0}
    out = {}
    # spans that ROS camera_calibration treats as "good": x/y 0.7, size 0.4, skew 0.5
    for key, good in (('x', 0.7), ('y', 0.7), ('size', 0.4), ('skew', 0.5)):
        vals = [v[key] for v in views]
        span = max(vals) - min(vals)
        if key in ('size', 'skew'):
            span = max(span, max(vals))   # one large / tilted view already counts
        out[key] = float(min(1.0, span / good))
    return out


def draw_overlay(image, corners, cols, rows):
    out = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    out = out.copy()
    if corners is not None:
        cv2.drawChessboardCorners(out, (cols, rows), corners, True)
    return out


def object_points(cols, rows, square_m):
    grid = np.zeros((rows * cols, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    return grid


def calibrate(samples, cols, rows, square_mm, size):
    """samples: list of corner arrays. Returns result dict (K, D, rms, per-view error)."""
    if len(samples) < 4:
        raise ValueError(f'need at least 4 views with the board found (have {len(samples)})')
    obj = object_points(cols, rows, square_mm / 1000.0)
    objs = [obj] * len(samples)
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(objs, samples, size, None, None)
    errors = []
    for corners, rvec, tvec in zip(samples, rvecs, tvecs):
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        errors.append(float(np.sqrt(np.mean(np.sum((proj - corners) ** 2, axis=2)))))
    distances = [float(np.linalg.norm(t)) for t in tvecs]
    new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, size, 0, size)
    return {
        'rms': float(rms),
        'width': int(size[0]),
        'height': int(size[1]),
        'K': K.tolist(),
        'D': D.ravel().tolist(),
        'P': new_K.tolist(),
        'per_view_error': errors,
        'board_distance_m': distances,
        'fov_deg': [
            float(math.degrees(2 * math.atan(size[0] / (2 * K[0][0])))),
            float(math.degrees(2 * math.atan(size[1] / (2 * K[1][1])))),
        ],
        'board': {'cols': cols, 'rows': rows, 'square_mm': square_mm},
        'views': len(samples),
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
    }


def camera_info_yaml(result, camera_name='front_camera'):
    """ROS camera_calibration_parsers YAML (same keys camera_calibration writes)."""
    K = np.array(result['K'])
    P = np.zeros((3, 4))
    P[:, :3] = np.array(result['P'])

    def mat(rows, cols, data):
        return {'rows': rows, 'cols': cols, 'data': [float(v) for v in np.ravel(data)]}

    return {
        'image_width': result['width'],
        'image_height': result['height'],
        'camera_name': camera_name,
        'camera_matrix': mat(3, 3, K),
        'distortion_model': 'plumb_bob',
        'distortion_coefficients': mat(1, len(result['D']), result['D']),
        'rectification_matrix': mat(3, 3, np.eye(3)),
        'projection_matrix': mat(3, 4, P),
    }


def save(result, directory, camera_name='front_camera'):
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, f'{camera_name}.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(camera_info_yaml(result, camera_name), f, sort_keys=False)
    # numpy copies for OpenCV / ArUco code (cv2.aruco.estimatePoseSingleMarkers(K, D))
    np.save(os.path.join(directory, 'camera_matrix.npy'), np.array(result['K']))
    np.save(os.path.join(directory, 'dist_coeffs.npy'), np.array(result['D']))
    return path


def undistorter(result):
    K, D, P = (np.array(result[k]) for k in ('K', 'D', 'P'))
    size = (result['width'], result['height'])
    maps = cv2.initUndistortRectifyMap(K, D, None, P, size, cv2.CV_16SC2)

    def apply(image):
        if (image.shape[1], image.shape[0]) != size:
            return image
        return cv2.remap(image, maps[0], maps[1], cv2.INTER_LINEAR)
    return apply
