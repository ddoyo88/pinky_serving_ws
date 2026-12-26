"""받음 by the ceiling camera (cup_watch): a cup moved from the tray onto the table top answers 받음 once;
a hand moving over the table does not."""
import threading
import time

import cv2
import numpy as np

from pinky_dashboard import cup_watch
from pinky_dashboard.cup_watch import CupWatch

POSE = {'f': 640.0, 'c': [640.0, 400.0], 'rvec': [2.512348, -0.022924, 0.052497], 'tvec': [-689.75, 395.27, 582.74]}
INFO = {'tables': [{'name': 'T1', 'x': 0.538, 'y': 0.879, 'w': 0.15, 'h': 0.15}],
        'footprint': [[0.042, 0.055], [0.042, -0.055], [-0.153, -0.055], [-0.153, 0.055]]}
ROBOT = (0.30, 0.70, 0.0)       # west of T1's bottom-left corner, facing +x: the tray is behind it


class Cam:
    def __init__(self):
        self.pose, self.lock, self.frame, self.seq = POSE, threading.Lock(), None, 0

    def project(self, pts, k=1.0):
        P = np.atleast_2d(np.asarray(pts, float)) * 1000.0
        K = np.array([[640.0, 0, 640.0], [0, 640.0, 400.0], [0, 0, 1.0]])
        out, _ = cv2.projectPoints(P, np.asarray(POSE['rvec']), np.asarray(POSE['tvec']), K, None)
        return out.reshape(-1, 2) * k


class Node:
    def __init__(self):
        self.notes = []

    def map_pose(self):
        return ROBOT + ('amcl',)

    def note(self, text, level):
        self.notes.append(text)


class Service:
    def __init__(self):
        self.st, self.taken_by = {'state': 'at_table', 'table': 'T1', 't': 1.0}, []

    def state_of(self, rid):
        return self.st

    def taken(self, rid, by):
        self.taken_by.append(by)


class Fleet:
    order = ['serving2']

    def __init__(self):
        self.map, self.node, self.service = {'info': INFO}, Node(), Service()

    def get(self, rid):
        return self.node


def scene(cam, cup_on_tray=True, cup_on_table=False, hand=None):
    img = np.full((800, 1280, 3), 90, np.uint8)
    if cup_on_tray:
        c = cam.project([(ROBOT[0] - 0.115, ROBOT[1], 0.15)])[0]
        cv2.circle(img, tuple(int(v) for v in c), 30, (250, 250, 250), 4)
    if cup_on_table:
        c = cam.project([(0.50, 0.85, 0.15)])[0]
        cv2.circle(img, tuple(int(v) for v in c), 30, (250, 250, 250), 4)
    if hand is not None:
        c = cam.project([(0.50 + hand, 0.85, 0.20)])[0]
        cv2.circle(img, tuple(int(v) for v in c), 45, (40, 60, 160), -1)
    return img


def run(w, cam, frames, monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(cup_watch.time, 'time', lambda: clock[0])
    for img in frames:
        cam.frame = img
        cam.seq += 1
        w.tick()
        clock[0] += cup_watch.TICK_S


def make(monkeypatch):
    monkeypatch.setattr(CupWatch, 'loop', lambda self: None)
    cam, fleet = Cam(), Fleet()
    return CupWatch(fleet, cam), cam, fleet


def test_cup_to_table_is_taken_once(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    before = [scene(cam)] * 10                                 # settle + steady + baseline
    after = [scene(cam, cup_on_tray=False, cup_on_table=True)] * 12
    run(w, cam, before + after, monkeypatch)
    assert fleet.service.taken_by == ['상부 카메라']
    assert w.watch == {} and w.overlays() == []          # answered once, then stops watching


def test_moving_hand_is_not_taken(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    before = [scene(cam)] * 10
    hand = [scene(cam, hand=0.04 * (i % 3 - 1)) for i in range(16)]   # waving over the table, cup still on the tray
    run(w, cam, before + hand, monkeypatch)
    assert fleet.service.taken_by == []


def test_cup_still_on_tray_is_not_taken(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    run(w, cam, [scene(cam)] * 20, monkeypatch)
    assert fleet.service.taken_by == []
    st = w.state()['serving2']
    assert st['ready'] and st['table'] == 'T1'


def test_camera_reconnect_then_exposure_settling_is_not_taken(monkeypatch):
    """2026-12-26 11:17: the RealSense dropped off USB, its first frames back were dark (exposure settling) and became
    the baseline -> 'tray 71 % changed' -> false 받음 with the cup still on the tray"""
    w, cam, fleet = make(monkeypatch)
    gap = [None] * 8
    dark = [np.clip(scene(cam).astype(int) - 60, 0, 255).astype(np.uint8)] * 2   # settling: whole picture darker
    back = [scene(cam)] * 20                                                       # settled, cup still on the tray
    run(w, cam, gap + dark + back, monkeypatch)
    assert fleet.service.taken_by == []


def test_whole_picture_brighter_is_not_taken(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    lit = [np.clip(scene(cam).astype(int) + 60, 0, 255).astype(np.uint8)] * 12    # light switched on, nothing moved
    run(w, cam, [scene(cam)] * 10 + lit, monkeypatch)
    assert fleet.service.taken_by == []
