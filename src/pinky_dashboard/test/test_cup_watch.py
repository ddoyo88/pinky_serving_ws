"""받음 by the ceiling camera (cup_watch): a cup put on the table answers 받음 once — also when it was taken off
the tray the moment the robot stopped; a hand moving, the cup staying on the tray, a camera reconnect or a light
change do not."""
import threading

import cv2
import numpy as np

from pinky_dashboard import cup_watch
from pinky_dashboard.cup_watch import CupWatch

POSE = {'f': 640.0, 'c': [640.0, 400.0], 'rvec': [2.512348, -0.022924, 0.052497], 'tvec': [-689.75, 395.27, 582.74]}
INFO = {'tables': [{'name': 'T1', 'x': 0.538, 'y': 0.879, 'w': 0.15, 'h': 0.15}],
        'footprint': [[0.042, 0.055], [0.042, -0.055], [-0.153, -0.055], [-0.153, 0.055]]}
AWAY = (0.30, 0.40, 0.0)        # on its way (more than APPROACH_M from T1)
HERE = (0.30, 0.70, 0.0)        # stopped west of T1's corner, facing +x: the tray is behind it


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
        self.notes, self.pose = [], HERE

    def map_pose(self):
        return self.pose + ('amcl',)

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


def scene(cam, robot=True, cup_on_tray=True, cup_on_table=False, hand=None):
    img = np.full((800, 1280, 3), 90, np.uint8)
    if robot:                                   # the robot body + tray, dark
        pts = cup_watch.robot_outline(HERE, INFO)
        px = cam.project([(a, b, z) for a, b in pts for z in (0.0, 0.13)]).astype(np.int32)
        cv2.fillConvexPoly(img, cv2.convexHull(px), (30, 30, 30))
        if cup_on_tray:
            c = cam.project([(HERE[0] - 0.115, HERE[1], 0.15)])[0]
            cv2.circle(img, tuple(int(v) for v in c), 30, (250, 250, 250), 4)
    if cup_on_table:
        c = cam.project([(0.50, 0.85, 0.20)])[0]
        cv2.circle(img, tuple(int(v) for v in c), 30, (250, 250, 250), 4)
    if hand is not None:
        c = cam.project([(0.50 + hand, 0.85, 0.22)])[0]
        cv2.circle(img, tuple(int(v) for v in c), 45, (40, 60, 160), -1)
    return img


class Clock:
    t = 100.0


def run(w, fleet, cam, frames, monkeypatch, state='at_table', pose=HERE):
    monkeypatch.setattr(cup_watch.time, 'time', lambda: Clock.t)
    fleet.service.st = {'state': state, 'table': 'T1', 't': 1.0 if state == 'at_table' else 0.5}
    fleet.node.pose = pose
    for img in frames:
        cam.frame = img
        if img is not None:
            cam.seq += 1
        w.tick()
        Clock.t += cup_watch.TICK_S


def make(monkeypatch):
    monkeypatch.setattr(CupWatch, 'loop', lambda self: None)
    cam, fleet = Cam(), Fleet()
    return CupWatch(fleet, cam), cam, fleet


def drive_in(w, fleet, cam, monkeypatch):
    run(w, fleet, cam, [scene(cam, robot=False)] * 4, monkeypatch, state='to_table', pose=AWAY)


def test_cup_to_table_is_taken_once(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    run(w, fleet, cam, [scene(cam)] * 8 + [scene(cam, cup_on_tray=False, cup_on_table=True)] * 12, monkeypatch)
    assert fleet.service.taken_by == ['상부 카메라']
    assert w.watch == {} and w.overlays() == []          # answered once, then stops watching


def test_cup_taken_off_at_once_is_still_seen(monkeypatch):
    """2026-12-26 T4: the cup left the tray before the at-arrival baseline -> no change -> no 받음"""
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    run(w, fleet, cam, [scene(cam, cup_on_tray=False, cup_on_table=True)] * 16, monkeypatch)
    assert fleet.service.taken_by == ['상부 카메라']


def test_moving_hand_is_not_taken(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    hand = [scene(cam, hand=0.04 * (i % 3 - 1)) for i in range(20)]   # waving over the table, cup still on the tray
    run(w, fleet, cam, [scene(cam)] * 6 + hand, monkeypatch)
    assert fleet.service.taken_by == []


def test_cup_still_on_tray_is_not_taken(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    run(w, fleet, cam, [scene(cam)] * 20, monkeypatch)
    assert fleet.service.taken_by == []
    st = w.state()['serving2']
    assert st['ready'] and st['table'] == 'T1' and st['from'] == 'before'


def test_no_drive_in_baseline_at_arrival(monkeypatch):
    w, cam, fleet = make(monkeypatch)                     # dashboard started with the robot already at the table
    run(w, fleet, cam, [scene(cam)] * 10 + [scene(cam, cup_on_tray=False, cup_on_table=True)] * 12, monkeypatch)
    assert fleet.service.taken_by == ['상부 카메라']


def test_camera_reconnect_then_exposure_settling_is_not_taken(monkeypatch):
    """2026-12-26 11:17: the RealSense dropped off USB, its first frames back were dark (exposure settling)"""
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    dark = [np.clip(scene(cam).astype(int) - 60, 0, 255).astype(np.uint8)] * 2
    run(w, fleet, cam, [None] * 8 + dark + [scene(cam)] * 20, monkeypatch)
    assert fleet.service.taken_by == []


def test_whole_picture_brighter_is_not_taken(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    lit = [np.clip(scene(cam).astype(int) + 60, 0, 255).astype(np.uint8)] * 12    # light switched on, nothing moved
    run(w, fleet, cam, [scene(cam)] * 10 + lit, monkeypatch)
    assert fleet.service.taken_by == []


def test_people_moving_elsewhere_do_not_stop_the_drive_in_baseline(monkeypatch):
    """2026-12-26 T1: people at the desk (top of the picture) kept moving -> no baseline from before"""
    w, cam, fleet = make(monkeypatch)
    busy = []
    for i in range(4):
        img = scene(cam, robot=False)
        cv2.rectangle(img, (100 + 60 * i, 0), (400 + 60 * i, 120), (200, 150, 120), -1)   # someone moving far away
        busy.append(img)
    run(w, fleet, cam, busy, monkeypatch, state='to_table', pose=AWAY)
    run(w, fleet, cam, [scene(cam, cup_on_tray=False, cup_on_table=True)] * 16, monkeypatch)
    assert fleet.service.taken_by == ['상부 카메라']


def test_cup_taken_by_hand_is_taken(monkeypatch):
    """2026-12-26 serving 1 at T3: the cup was taken off the tray by hand, not put on the table"""
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    run(w, fleet, cam, [scene(cam)] * 4 + [scene(cam, cup_on_tray=False)] * 12, monkeypatch)
    assert fleet.service.taken_by == ['상부 카메라']


def test_cup_taken_while_the_camera_was_away_is_taken(monkeypatch):
    """2026-12-26 serving 1 at T4: the RealSense dropped off USB as the robot stopped, the cup was taken meanwhile"""
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    run(w, fleet, cam, [scene(cam)] * 4 + [None] * 8 + [scene(cam, cup_on_tray=False)] * 12, monkeypatch)
    assert fleet.service.taken_by == ['상부 카메라']


def test_left_without_taken_says_why(monkeypatch):
    w, cam, fleet = make(monkeypatch)
    drive_in(w, fleet, cam, monkeypatch)
    run(w, fleet, cam, [scene(cam)] * 8, monkeypatch)
    notes = []
    fleet.node.note = lambda text, *a: notes.append(text)
    run(w, fleet, cam, [scene(cam)], monkeypatch, state='returning')
    assert notes and '받음을 못 봄' in notes[0]
