"""받음 by the ceiling camera: the cup went from the robot's tray onto the table (2026-12-26).

The cup is a clear plastic one: the lidar sees it only now and then, but from above its rim and reflections show.

    table  the table the robot serves: its top (150 mm cube) up to cup height (+120 mm, a tall cup on the far side
           of the top shows above the top's outline), minus the robot itself (body + tray + cup, a margin around)
    tray   the robot's tray at cup height, compared with right after the robot stopped (cup still on it)

The table's baseline is taken while the robot is still on its way (more than APPROACH_M from the table, picture
still), so a cup taken off the tray the moment the robot stops is not in the baseline either (2026-12-26 T4: the
cup was gone before the old at-arrival baseline -> "nothing changed" -> no 받음). Without one (the robot was
already there, the picture kept moving, the light changed) the baseline is taken after arrival as before.

받음 = (the cup left the tray: TRAY_FRAC of the tray part changed since right after the robot stopped — taken by
hand, 2026-12-26 — OR something new on the table: TABLE_PX changed pixels) AND the picture is still (no hand moving)
for HOLD_S.
Same pixels before and after: a few cm of AMCL error only shifts where we look, not what we compare.
"""
import threading
import time

import cv2
import numpy as np

SETTLE_S = 0.3        # after at_table: the robot has stopped, its pose is final -> the masks and the tray baseline
HOLD_S = 1.0          # the verdict must hold (and the picture be still) this long
TICK_S = 0.25
DIFF = 28             # grey-level change that counts as "changed" (after a 5x5 blur)
TRAY_FRAC = 0.10      # share of the tray part that changed = the cup left the tray
TABLE_PX = 250        # changed pixels on / above the table top (a 70 mm cup ~ 3000 px at 1280x800)
STILL_FRAC = 0.02     # at most this share may change between two ticks = nobody's hand is moving
GLOBAL_FRAC = 0.08    # more than this share of the whole picture changed = light / exposure, not a cup -> new baseline
STEADY_N = 4          # an at-arrival baseline only after this many still ticks in a row (camera settled)
APPROACH_M = 0.35     # table baseline while the robot is farther than this from the table centre
CUP_Z = (0.09, 0.20)  # tray top .. cup rim, m above the floor
TABLE_Z = 0.15
CUP_H = 0.12          # tallest cup above the table top
BODY_MARGIN_PX = 15


def grey(img):
    return cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0)


def changed(a, b, mask):
    """pixels inside mask whose grey level moved more than DIFF, and the mask's size"""
    d = (cv2.absdiff(a, b) > DIFF) & mask
    return int(d.sum()), int(mask.sum())


def global_change(a, b):
    """share of the whole picture (every 4th pixel) whose grey level moved more than DIFF"""
    return float((cv2.absdiff(a[::4, ::4], b[::4, ::4]) > DIFF).mean())


def poly_mask(shape, polys):
    m = np.zeros(shape[:2], np.uint8)
    for p in polys:
        cv2.fillPoly(m, [np.asarray(p, np.int32)], 1)
    return m.astype(bool)


def place(pose, pts):
    x, y, th = pose[:3]
    c, s = np.cos(th), np.sin(th)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in pts]


def robot_outline(pose, info):
    """(x, y) map points of the robot body + tray outline, metres"""
    fp = info.get('footprint') or [[0.042, 0.055], [0.042, -0.055], [-0.153, -0.055], [-0.153, 0.055]]
    return place(pose, fp)


def tray_outline(pose, tray=(-0.153, -0.076, 0.048)):
    x0, x1, hw = tray
    return place(pose, ((x0, -hw), (x1, -hw), (x1, hw), (x0, hw)))


def hull(cam, pts3):
    px = cam.project(pts3)
    return cv2.convexHull(np.asarray(px, np.float32).astype(np.int32)).reshape(-1, 2)


class CupWatch:
    def __init__(self, fleet, cam):
        self.fleet, self.cam = fleet, cam
        self.watch = {}       # rid -> the at_table watch
        self.pre = {}         # rid -> {'table', 'img'}: the table before the robot got there
        self.prev_img = {}    # rid -> last picture while driving (for "still")
        self.zones = {}       # (table, shape) -> the table's part of the picture
        self.done = set()     # (rid, state t) already answered
        self.running = True
        self.error = ''
        cam.overlays = self.overlays
        threading.Thread(target=self.loop, daemon=True, name='cup-watch').start()

    def frame(self):
        with self.cam.lock:
            img = self.cam.frame
        return None if img is None else grey(img)

    def table_of(self, table):
        info = self.fleet.map['info'] if self.fleet.map else {}
        return next((t for t in info.get('tables', []) if t['name'] == table), None)

    def masks(self, rid, table, shape):
        info = self.fleet.map['info'] if self.fleet.map else {}
        pose = self.fleet.get(rid).map_pose()
        t = self.table_of(table)
        if not pose or not t:
            return None
        tray = hull(self.cam, [(a, b, z) for a, b in tray_outline(pose) for z in CUP_Z])
        body = hull(self.cam, [(a, b, z) for a, b in robot_outline(pose, info) for z in (0.0, CUP_Z[1])])
        m = 0.005
        x, y, w, d = t['x'], t['y'], t['w'] / 2 - m, t['h'] / 2 - m
        sq = [(x - w, y - d), (x + w, y - d), (x + w, y + d), (x - w, y + d)]
        top = self.cam.project([(a, b, TABLE_Z) for a, b in sq])
        zone = hull(self.cam, [(a, b, z) for a, b in sq for z in (TABLE_Z, TABLE_Z + CUP_H)])
        body_m = cv2.dilate(poly_mask(shape, [body]).astype(np.uint8), np.ones((2 * BODY_MARGIN_PX + 1,) * 2, np.uint8)) > 0
        return {'tray': poly_mask(shape, [tray]), 'table': poly_mask(shape, [zone]) & ~body_m,
                'polys': {'tray': tray, 'table': zone, 'top': np.asarray(top, np.int32)}}

    def loop(self):
        while self.running:
            time.sleep(TICK_S)
            try:
                self.tick()
            except Exception as error:               # noqa: BLE001 — never take the dashboard down
                self.error = str(error)

    def approach(self, rid, st, img):
        """on the way to a table: keep its latest still picture while the robot is not near it yet"""
        t = self.table_of(str(st.get('table') or ''))
        pose = self.fleet.get(rid).map_pose()
        prev, self.prev_img[rid] = self.prev_img.get(rid), img
        if not t or not pose or prev is None:
            return
        if np.hypot(pose[0] - t['x'], pose[1] - t['y']) <= APPROACH_M:
            return                                   # near: keep the one from before
        # still = the table's own part (not the whole picture: people at the desk and the other robot move all the
        # time, so a whole-picture test almost never passed -> no baseline from before -> 2026-12-26 T1 missed)
        zone = self.zone_mask(t, img.shape)
        if changed(img, prev, zone)[0] <= STILL_FRAC * int(zone.sum()):
            self.pre[rid] = {'table': t['name'], 'img': img}

    def zone_mask(self, t, shape):
        key = (t['name'], shape)
        if key not in self.zones:
            m = 0.005
            x, y, w, d = t['x'], t['y'], t['w'] / 2 - m, t['h'] / 2 - m
            sq = [(x - w, y - d), (x + w, y - d), (x + w, y + d), (x - w, y + d)]
            self.zones[key] = poly_mask(shape, [hull(self.cam, [(a, b, z) for a, b in sq for z in (TABLE_Z, TABLE_Z + CUP_H)])])
        return self.zones[key]

    def tick(self):
        if not self.cam.pose:
            return
        now = time.time()
        img = self.frame()
        for rid in self.fleet.order:
            st = self.fleet.service.state_of(rid)
            key = (rid, st.get('t'))
            if st.get('state') == 'to_table':
                self.watch.pop(rid, None)
                if img is not None:
                    self.approach(rid, st, img)
                continue
            if st.get('state') != 'at_table' or key in self.done:
                w = self.watch.pop(rid, None)
                if w and w['key'] not in self.done and st.get('state') == 'returning':   # left without 받음: say why
                    sc = w.get('scores') or {}
                    self.fleet.get(rid).note(
                        f"{w['table']}: 상부 카메라가 받음을 못 봄 — 기준 {sc.get('from') or '없음'}, 테이블 {sc.get('top_px', '-')} px "
                        f"(필요 {TABLE_PX}), 트레이 {sc.get('tray', '-')} (필요 {TRAY_FRAC}), 멈춰 있음 {sc.get('still', '-')}", 'warn')
                if st.get('state') not in ('at_table',):
                    self.pre.pop(rid, None)
                    self.prev_img.pop(rid, None)
                continue
            w = self.watch.get(rid)
            if not w or w['key'] != key:
                table = str(st.get('table') or '')
                pre = self.pre.get(rid)
                self.watch[rid] = w = {'key': key, 'table': table, 'since': now, 'base': None, 'tray_base': None,
                                       'pre': pre['img'] if pre and pre['table'] == table else None,
                                       'ok_since': None, 'scores': {}, 'steady': 0, 'cand': None, 'seq': None}
            self.check(rid, w, img, now)

    def check(self, rid, w, img, now):
        if img is None or self.cam.seq == w['seq']:
            # no picture (the RealSense drops off USB now and then): start the at-arrival baseline over once it
            # is back — 2026-12-26 the first frames after a reconnect (exposure settling) became the baseline
            # and the next ones looked like "tray 71 % changed" -> a false 받음 with the cup still on the tray
            # keep the baselines from before the drop, though (2026-12-26 T4: the camera dropped as serving 1 arrived,
            # the cup was taken meanwhile, the new baselines had no cup either -> never 받음): only judge again once
            # the picture is steady (STEADY_N); a real exposure jump still resets them (GLOBAL_FRAC below)
            if img is None:
                w.update(steady=0, cand=None, outage=True)
            return
        w['seq'] = self.cam.seq
        if now - w['since'] < SETTLE_S:
            return
        if not w.get('masks'):
            m = self.masks(rid, w['table'], img.shape)
            if not m or not m['tray'].any() or not m['table'].any():
                return
            w['masks'] = m
        m = w['masks']
        both = m['tray'] | m['table']
        cand = w['cand']
        still = cand is not None and changed(img, cand, both)[0] <= STILL_FRAC * int(both.sum()) \
            and global_change(img, cand) <= GLOBAL_FRAC
        w['steady'] = w['steady'] + 1 if still else 0
        w['cand'] = img
        if w.get('outage'):
            if w['steady'] < STEADY_N:
                return
            w['outage'] = False
        if w['tray_base'] is None and w['steady'] >= 1:     # two frames alike: not a reconnect / exposure jump
            # the tray right after the robot stops, cup still on it: a hand takes it within seconds (2026-12-26 serving 1
            # at T3: taken by hand, not put on the table -> the table-only test never fired)
            w['tray_base'] = img
        if w['tray_base'] is not None and global_change(img, w['tray_base']) > GLOBAL_FRAC:
            w['tray_base'] = None                                # taken during an exposure jump: take it again
            return
        if w['base'] is None:
            if w['pre'] is not None and global_change(img, w['pre']) <= GLOBAL_FRAC:
                w['base'], w['from'] = w['pre'], 'before'
            elif w['steady'] >= STEADY_N:
                w['base'], w['from'] = img, 'arrival'
            else:
                return
        if global_change(img, w['base']) > GLOBAL_FRAC:          # the whole picture moved: light / exposure / camera
            w.update(base=None, tray_base=None, pre=None, ok_since=None, scores={'relit': True})
            return
        table_n, _ = changed(img, w['base'], m['table'])
        tray_n, tray_a = changed(img, w['tray_base'], m['tray']) if w['tray_base'] is not None else (0, 1)
        table_ok = table_n >= TABLE_PX
        w['scores'] = {'from': w.get('from'), 'top_px': table_n, 'tray': round(tray_n / max(tray_a, 1), 3),
                       'tray_ok': tray_n >= TRAY_FRAC * tray_a, 'table_ok': table_ok, 'still': still}
        tray_ok = w['scores']['tray_ok']
        if (table_ok or tray_ok) and still:
            w['ok_since'] = w['ok_since'] or now
            if now - w['ok_since'] >= HOLD_S:
                self.done.add(w['key'])
                try:
                    self.fleet.service.taken(rid, by='상부 카메라')
                    self.fleet.get(rid).note(f"{w['table']}: {'테이블 위에 컵이 놓임' if table_ok else '트레이에서 컵을 가져감'} (상부 카메라) — 받음", 'info')
                except Exception as error:   # noqa: BLE001 — someone pressed 받음 first
                    self.fleet.get(rid).note(f'상부 카메라 받음: {error}', 'warn')
        else:
            w['ok_since'] = None

    def state(self):
        return {rid: {'table': w['table'], 'ready': w['base'] is not None, **w['scores']}
                for rid, w in self.watch.items()}

    def overlays(self):
        """(polygon px, BGR) for the overhead picture: tray (orange / green when the cup left) and table (blue / green)"""
        out = []
        for w in list(self.watch.values()):
            m = w.get('masks')
            if not m:
                continue
            s = w.get('scores', {})
            out.append((m['polys']['tray'], (60, 220, 90) if s.get('tray_ok') else (0, 160, 255)))
            out.append((m['polys']['table'], (60, 220, 90) if s.get('table_ok') else (255, 200, 0)))
        return out

    def stop(self):
        self.running = False
