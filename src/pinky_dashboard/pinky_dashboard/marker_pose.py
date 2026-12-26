"""상부 카메라로 로봇 위치 잡기: the ArUco marker on each robot's top -> the robot's pose on the cafe map.

Why: after a reboot '실물로 시작' starts AMCL at the robot's pickup spot (robots.yaml start_pose). When the robot
stands somewhere else, Nav2 believes it is already home ("Reached the goal" at once) and the lidar does not
pull a 0.3 m error back. The overhead camera sees where it really is.

- robots.yaml `marker: 20` = the id of the robot's marker (DICT_5X5_100, as config/overhead_cameras.yaml).
- calibration/markers.yaml per robot: z (marker height over the floor), dx · dy (marker centre in the robot frame)
  and dyaw (marker top edge direction minus robot heading). Made by `calibrate`: stand the robot where AMCL is
  right (its pickup spot after a fresh start, or after serving) and press the button; each press adds a sample.
  One sample fits dx · dy · dyaw at the default z, samples ≥ 0.3 m apart fit z too.
- `pose` = map (x, y, yaw) from the marker seen now; the dashboard sends it to AMCL as /initialpose.
"""
import math
import os
import threading
import time

import numpy as np
import yaml

Z_DEFAULT = 0.10          # m: marker height before a two-place calibration
Z_RANGE = (0.0, 0.25)
FRESH_S = 1.0             # marker detections older than this are not used
SPREAD_M = 0.3            # samples this far apart can fit z
KEEP = 12                 # samples kept per robot


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def to_floor(cam_pose, px, z):
    """pixels (N×2) -> map (x, y) metres on the plane at height z (metres). cam_pose: overhead_cameras.yaml pose."""
    import cv2
    R, _ = cv2.Rodrigues(np.asarray(cam_pose['rvec'], float))
    t = np.asarray(cam_pose['tvec'], float)
    C = -R.T @ t
    f, (cx, cy) = cam_pose['f'], cam_pose['c']
    K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])
    px = np.atleast_2d(np.asarray(px, float))
    rays = (R.T @ np.linalg.inv(K) @ np.c_[px, np.ones(len(px))].T).T
    s = (z * 1000.0 - C[2]) / rays[:, 2]
    return (C[:2] + rays[:, :2] * s[:, None]) / 1000.0


def marker_frame(P):
    """4 corner points (map, ArUco order: top-left, top-right, bottom-right, bottom-left) -> centre, top-edge yaw"""
    P = np.asarray(P, float)
    v = (P[1] - P[0]) + (P[2] - P[3])
    return P.mean(axis=0), math.atan2(v[1], v[0])


def robot_pose(cam_pose, corners, cal):
    """the robot's map pose (x, y, yaw) from its marker corners (px) and its calibration"""
    c, myaw = marker_frame(to_floor(cam_pose, corners, cal['z']))
    yaw = wrap(myaw - cal['dyaw'])
    co, si = math.cos(yaw), math.sin(yaw)
    return (float(c[0] - (co * cal['dx'] - si * cal['dy'])), float(c[1] - (si * cal['dx'] + co * cal['dy'])), yaw)


def fit(cam_pose, samples, z=None):
    """samples [{'pose': [x, y, yaw], 'corners': 4×2 px}] -> {'z', 'dx', 'dy', 'dyaw', 'err'} (err: metres, rms)."""
    spread = max((math.dist(a['pose'][:2], b['pose'][:2]) for a in samples for b in samples), default=0.0)
    zs = [z] if z is not None else (np.arange(Z_RANGE[0], Z_RANGE[1] + 1e-9, 0.002) if spread >= SPREAD_M
                                     else [Z_DEFAULT])
    best = None
    for zz in zs:
        offs, yaws = [], []
        for s in samples:
            x, y, yaw = s['pose'][:3]
            c, myaw = marker_frame(to_floor(cam_pose, s['corners'], zz))
            co, si = math.cos(yaw), math.sin(yaw)
            d = c - (x, y)
            offs.append((co * d[0] + si * d[1], -si * d[0] + co * d[1]))
            yaws.append(wrap(myaw - yaw))
        offs = np.asarray(offs)
        dyaw = math.atan2(np.mean(np.sin(yaws)), np.mean(np.cos(yaws)))
        mean = offs.mean(axis=0)
        err = float(np.sqrt(np.mean(np.sum((offs - mean) ** 2, axis=1))))
        if best is None or err < best['err']:
            best = {'z': round(float(zz), 3), 'dx': round(float(mean[0]), 4), 'dy': round(float(mean[1]), 4),
                    'dyaw': round(dyaw, 4), 'err': round(err, 4), 'samples': len(samples),
                    'spread': round(spread, 3)}
    return best


class Locator:
    """Robot poses from the overhead camera's marker detections; /initialpose to AMCL."""

    def __init__(self, fleet, cam, path):
        self.fleet, self.cam, self.path = fleet, cam, path
        self.lock = threading.Lock()
        self.data = {}
        try:
            with open(path) as f:
                self.data = yaml.safe_load(f) or {}
        except OSError:
            pass
        self.last = {}        # rid -> {'pose', 't', 'applied'}

    def marker_id(self, rid):
        m = self.fleet.get(rid).robot.get('marker')
        return None if m is None else int(m)

    def corners(self, rid):
        mid = self.marker_id(rid)
        if mid is None:
            raise RuntimeError(f"{self.fleet.get(rid).robot['name']}: robots.yaml에 marker 번호가 없음")
        if not self.cam or not self.cam.pose:
            raise RuntimeError('상부 카메라 자세(pose)가 없음 (overhead_calib)')
        if time.time() - self.cam.marker_t > FRESH_S:
            raise RuntimeError('상부 카메라 마커 인식이 멈춤')
        for m, c in list(self.cam.markers):
            if int(m) == mid:
                return np.asarray(c, float).reshape(4, 2)
        raise RuntimeError(f"{self.fleet.get(rid).robot['name']}: 상부 카메라에 마커 {mid}번이 안 보임")

    def pose(self, rid):
        cal = self.data.get(rid)
        if not cal:
            raise RuntimeError(f"{self.fleet.get(rid).robot['name']}: 마커 맞추기를 아직 안 함 (픽업 자리에서 '마커 맞추기')")
        return robot_pose(self.cam.pose, self.corners(rid), cal)

    def apply(self, rid):
        """send the marker pose to AMCL. Returns {'pose', 'was'} (was = the pose the robot believed)."""
        node = self.fleet.get(rid)
        x, y, yaw = self.pose(rid)
        was = node.map_pose()
        node.set_initial_pose(x, y, yaw)
        moved = math.dist(was[:2], (x, y)) if was else None
        self.last[rid] = {'pose': [round(x, 3), round(y, 3), round(yaw, 3)], 't': time.time(),
                          'moved': None if moved is None else round(moved, 3)}
        node.note(f'상부 카메라로 위치 잡음: ({x:.2f}, {y:.2f}) {math.degrees(yaw):.0f}°'
                  + (f' · {moved * 100:.0f} cm 옮김' if moved is not None else ''), 'info')
        return self.last[rid]

    def calibrate(self, rid):
        """add a sample: the robot's AMCL pose now (it must be right) + its marker -> refit"""
        node = self.fleet.get(rid)
        p = node.map_pose()
        if not p or p[3] != 'amcl':
            raise RuntimeError(f"{node.robot['name']}: AMCL 위치가 없음")
        sample = {'pose': [round(v, 4) for v in p[:3]], 'corners': self.corners(rid).round(1).tolist(),
                  't': time.strftime('%Y-%m-%d %H:%M:%S')}
        with self.lock:
            entry = self.data.get(rid) or {}
            samples = (entry.get('samples') or [])[-(KEEP - 1):] + [sample]
            res = fit(self.cam.pose, samples)
            self.data[rid] = {**res, 'marker': self.marker_id(rid), 'samples': samples}
            self.save()
        node.note(f"마커 맞춤: 높이 {res['z'] * 1000:.0f} mm · 중심 ({res['dx'] * 1000:.0f}, {res['dy'] * 1000:.0f}) mm · "
                  f"방향 {math.degrees(res['dyaw']):.0f}° · 오차 {res['err'] * 1000:.0f} mm ({res['samples']}개)", 'info')
        return {k: v for k, v in self.data[rid].items() if k != 'samples'}

    def save(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        with open(self.path, 'w') as f:
            f.write('# 상부 카메라 로봇 마커 맞춤 (marker_pose.py) — 대시보드 "마커 맞추기"가 씀\n')
            yaml.safe_dump(self.data, f, allow_unicode=True, sort_keys=False, default_flow_style=None)

    def state(self):
        out = {}
        for rid in self.fleet.order:
            cal = self.data.get(rid) or {}
            seen = None
            try:
                seen = [round(v, 3) for v in self.pose(rid)]
            except Exception:     # noqa: BLE001 — not seen / not calibrated
                pass
            mp = self.fleet.get(rid).map_pose()
            off = None
            if seen and mp and mp[3] == 'amcl':
                off = [round(math.dist(seen[:2], mp[:2]), 3), round(math.degrees(wrap(seen[2] - mp[2])), 1)]
            out[rid] = {'marker': self.marker_id(rid), 'calibrated': bool(cal),
                        'cal': {k: cal[k] for k in ('z', 'dx', 'dy', 'dyaw', 'err', 'samples') if k in cal and k != 'samples'}
                        | ({'n': len(cal.get('samples') or [])} if cal else {}),
                        'seen': seen, 'off': off, 'last': self.last.get(rid)}
        return out
