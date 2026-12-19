#!/usr/bin/env python3
"""상부 카메라 위치 맞추기: where the overhead camera is, from the cafe floor's edges in one frame.

    ros2 run pinky_dashboard overhead_calib              # frame from the running dashboard, prints the pose
    ros2 run pinky_dashboard overhead_calib --write      # ...and saves it in config/overhead_cameras.yaml

The floor is a coloured board (green by default) inside the walls, field.size of cafe_layout.yaml (mm). The
far wall and the left / right walls meet it in straight lines; the near wall usually hides its own edge, so it
is not used. Those three lines and the field size fix the camera pose (pinhole, focal length --f px, centre
of the image). With the pose the dashboard draws where the tables, the pickup zone and the waiting zone go on
the live picture (관제 탭 '배치 자리 표시'). Run it again whenever the camera is moved.

Check: the floor / table markers (same printed size) come out the same size and square in mm (printed).
"""
import argparse
import json
import re
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np
import yaml


def floor_mask(img, lo, hi):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, tuple(lo), tuple(hi))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        raise RuntimeError('바닥 색이 안 보임 (--hsv-lo / --hsv-hi 확인)')
    return (lab == 1 + int(np.argmax(st[1:, 4]))).astype(np.uint8)


def ransac_line(pts, tol=2.0, iters=400, seed=0):
    """Inliers of the best straight line through pts (N×2): table notches, robots etc. are outliers."""
    pts = np.asarray(pts, float)
    if len(pts) < 8:
        return pts[:0]
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        a, b = pts[rng.choice(len(pts), 2, replace=False)]
        d = b - a
        n = np.linalg.norm(d)
        if n < 20:
            continue
        nrm = np.array([-d[1], d[0]]) / n
        inl = np.abs((pts - a) @ nrm) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    return pts[best] if best is not None else pts[:0]


def edges(m):
    """Pixels of the floor's far, left and right edges (inliers of a straight line each)."""
    h, w = m.shape
    cols = [x for x in range(0, w, 4) if m[:, x].any()]
    rows = [y for y in range(0, h, 4) if m[y, :].any()]
    far = [(x, np.where(m[:, x])[0].min()) for x in cols]
    left = [(np.where(m[y, :])[0].min(), y) for y in rows]
    right = [(np.where(m[y, :])[0].max(), y) for y in rows]
    left = [p for p in left if p[0] > 2]                 # leaving the picture is not the wall
    right = [p for p in right if p[0] < w - 3]
    far = [p for p in far if p[1] > 2]
    far = ransac_line(far)
    # the side walls: only below the far edge
    ytop = far[:, 1].max() if len(far) else 0
    left = ransac_line([p for p in left if p[1] > ytop - 5])
    right = ransac_line([p for p in right if p[1] > ytop - 5])
    return far, left, right


def K(f, cx, cy):
    return np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])


def to_floor(pose, px, z=0.0):
    """pixel(s) -> floor-frame (x, y) mm on the plane at height z"""
    R, _ = cv2.Rodrigues(np.asarray(pose['rvec'], float))
    t = np.asarray(pose['tvec'], float)
    C = -R.T @ t
    px = np.atleast_2d(np.asarray(px, float))
    rays = (R.T @ np.linalg.inv(K(pose['f'], *pose['c'])) @ np.c_[px, np.ones(len(px))].T).T
    s = (z - C[2]) / rays[:, 2]
    return C[:2] + rays[:, :2] * s[:, None]


def to_px(pose, P):
    """floor-frame points (x, y[, z]) mm -> pixels"""
    P = np.atleast_2d(np.asarray(P, float))
    if P.shape[1] == 2:
        P = np.c_[P, np.zeros(len(P))]
    p, _ = cv2.projectPoints(P, np.asarray(pose['rvec'], float), np.asarray(pose['tvec'], float),
                             K(pose['f'], *pose['c']), None)
    return p.reshape(-1, 2)


def look_at(C, target):
    z = np.asarray(target, float) - C
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.array([x, y, z])                               # rows: camera axes in the floor frame
    rvec, _ = cv2.Rodrigues(R)
    return rvec.ravel(), -R @ C


def fit(img, field, f=None, hsv_lo=(60, 60, 40), hsv_hi=(100, 255, 200)):
    from scipy.optimize import least_squares
    W, H = field
    h, w = img.shape[:2]
    f = f or w / 2.0                                       # 90° horizontal field of view (RealSense D455 colour)
    c = (w / 2.0, h / 2.0)
    far, left, right = edges(floor_mask(img, hsv_lo, hsv_hi))
    if min(len(far), len(left), len(right)) < 8:
        raise RuntimeError(f'바닥 가장자리가 부족함 (먼 벽 {len(far)}, 왼쪽 {len(left)}, 오른쪽 {len(right)} 점)')

    def res(v):
        pose = {'rvec': v[:3], 'tvec': v[3:6], 'f': f, 'c': c}
        return np.r_[to_floor(pose, far)[:, 1] - H, to_floor(pose, left)[:, 0], to_floor(pose, right)[:, 0] - W]
    best = None
    for back in (100, 400, 800):                         # a few starting guesses: above / behind the near wall
        for up in (500, 900, 1400):
            rv, tv = look_at(np.array([W / 2, -back, up]), [W / 2, H / 2, 0])
            try:
                sol = least_squares(res, np.r_[rv, tv])
            except Exception:
                continue
            if best is None or sol.cost < best.cost:
                best = sol
    pose = {'rvec': best.x[:3], 'tvec': best.x[3:6], 'f': f, 'c': c}
    R, _ = cv2.Rodrigues(best.x[:3])
    return pose, float(np.sqrt(np.mean(best.fun ** 2))), -R.T @ best.x[3:6], (far, left, right)


def grab(url, cam):
    with urllib.request.urlopen(f'{url}/api/overhead/snapshot?id={cam}&w=0', timeout=10) as r:
        data = np.frombuffer(r.read(), np.uint8)
    img = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError('대시보드에서 카메라 화면을 못 받음')
    return img


def save(path, cam, pose, rms):
    """pose: line under the camera in overhead_cameras.yaml (comments kept)"""
    text = Path(path).read_text()
    line = (f"    pose: {{f: {pose['f']:.1f}, c: [{pose['c'][0]:.1f}, {pose['c'][1]:.1f}], "
            f"rvec: [{', '.join(f'{v:.6f}' for v in pose['rvec'])}], "
            f"tvec: [{', '.join(f'{v:.2f}' for v in pose['tvec'])}]}}"
            f"   # overhead_calib {time.strftime('%Y-%m-%d %H:%M')}, 바닥 가장자리 오차 {rms:.1f} mm")
    start = re.search(rf'^  - id: {re.escape(cam)}\s*$', text, re.M)
    if not start:
        raise RuntimeError(f'{path}: 카메라 {cam} 없음')
    nxt = re.search(r'^  - id: ', text[start.end():], re.M)
    end = start.end() + (nxt.start() if nxt else len(text) - start.end())
    block = text[start.end():end]
    if re.search(r'^    pose: .*$', block, re.M):
        block = re.sub(r'^    pose: .*$', line, block, count=1, flags=re.M)
    else:
        block = block.rstrip('\n') + '\n' + line + '\n' + ('\n' if nxt else '')
    Path(path).write_text(text[:start.end()] + block + text[end:])


def main():
    from .server import find_paths
    ws = find_paths()[2].parents[1]                    # <ws>/config/robots.yaml -> <ws>
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--id', default='cam1')
    ap.add_argument('--url', default='http://localhost:8080', help='running dashboard (frame source)')
    ap.add_argument('--image', default='', help='use this picture instead of the dashboard')
    ap.add_argument('--f', type=float, default=0.0, help='focal length px (default: width / 2 = 90° view)')
    ap.add_argument('--write', action='store_true', help='save the pose in config/overhead_cameras.yaml')
    ap.add_argument('--debug', default='', help='write a picture with the found edges and the floor grid here')
    a = ap.parse_args()
    from ament_index_python.packages import get_package_share_directory
    layout = yaml.safe_load((Path(get_package_share_directory('pinky_serving_sim')) / 'config' / 'cafe_layout.yaml').read_text())
    field = [float(v) for v in layout['field']['size']]
    img = cv2.imread(a.image) if a.image else grab(a.url, a.id)
    pose, rms, C, (far, left, right) = fit(img, field, a.f or None)
    print(f'카메라 위치 (mm, 바닥 왼쪽 아래 모서리 기준): x {C[0]:.0f}, y {C[1]:.0f}, 높이 {C[2]:.0f} · '
          f'바닥 가장자리 오차 {rms:.1f} mm (먼 벽 {len(far)} · 왼쪽 {len(left)} · 오른쪽 {len(right)} 점)')
    try:                                                  # check: markers seen now, size in mm on the floor / at table height
        st = json.load(urllib.request.urlopen(f'{a.url}/api/state', timeout=5))
        cams = {c['id']: c for c in st['fleet']['overhead']}
        for mk in cams.get(a.id, {}).get('markers', []):
            p = to_floor(pose, [mk['center']])[0]
            q = to_floor(pose, [mk['center']], z=150.0)[0]
            print(f"  마커 {mk['id']:3d}: 바닥이면 ({p[0]:.0f}, {p[1]:.0f}) · 높이 150이면 ({q[0]:.0f}, {q[1]:.0f})")
    except Exception:
        pass
    if a.debug:
        out = img.copy()
        for pts, col in ((far, (0, 0, 255)), (left, (255, 0, 0)), (right, (255, 0, 255))):
            for x, y in pts.astype(int):
                cv2.circle(out, (int(x), int(y)), 2, col, -1)
        W, H = field
        for x in np.arange(0, W + 1, 100):
            p = to_px(pose, [[x, 0], [x, H]]).astype(int)
            cv2.line(out, tuple(p[0]), tuple(p[1]), (0, 200, 255), 1)
        for y in np.arange(0, H + 1, 100):
            p = to_px(pose, [[0, y], [W, y]]).astype(int)
            cv2.line(out, tuple(p[0]), tuple(p[1]), (0, 200, 255), 1)
        cv2.imwrite(a.debug, out)
        print(f'확인 그림: {a.debug}')
    if a.write:
        path = Path(ws) / 'config' / 'overhead_cameras.yaml'
        save(path, a.id, pose, rms)
        print(f'저장: {path} ({a.id} pose) — 대시보드를 다시 켜면 적용')


if __name__ == '__main__':
    main()
