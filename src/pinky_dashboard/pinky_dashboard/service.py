"""서빙 운영 (drink-triggered service) for the two serving robots.

Each robot runs `serve_tour --service` and decides for itself: the one whose tray gets a drink leaves at once
for that drink's table (no dispatcher), waits there until the drink is taken (no time limit since 2026-12-26: --pickup-wait 0), U-turns and backs
into the pickup zone on the side it comes out on.

Topics on each robot's domain (JSON strings, latched):
  tray/loaded  {"table": "T3"}   real robot: the arm / tray sensor.  simulator: the dashboard's 음료 올림
  tray/taken   {}                real robot: the tray sensor.        simulator: the dashboard's 음료 가져감
  service/move {"zone": ...}     the dashboard: move to the other pickup zone (see moves())
  service/state {"state": ...}   from serve_tour: idle / to_table / at_table / returning / waiting_zone /
                                 waiting_cross / moving / failed

The dashboard only keeps the two from blocking each other: a robot coming back to the zone the other one is
parked in (waiting_zone) gets it freed by moving the parked one to the other zone, when that one is free.
It also keeps a record of every trip (table, times, taken or timed out).
"""
import json
import os
import threading
import math
import time

TICK = 0.5
MOVE_AGAIN_S = 10.0     # do not repeat a move request sooner than this
GATE_R = 0.45           # free driving: a robot within this of its own pickup front uses the pickup area (m)
GATE_MAX_S = 120.0      # never hold a robot at the gate longer than this
NEAR_HOLD_M = 0.10       # m: two moving robots' bodies closer than this -> the one that left later stops
NEAR_FREE_M = 0.18       # m: ...and goes again when they are this far apart (or the other has parked)
NEAR_SWAP_S = 15.0       # s: still this close after this long (the later one stands in the way) -> swap once
NEAR_MAX_S = 60.0
PLAN_AHEAD = 1.0         # m of each moving robot's Nav2 plan compared (both robots, every tick)
PLAN_D = 0.20            # m: plan points closer than this (body 0.195 x 0.11 m; T5 stop - T4 lane 0.24 m apart) ...
PLAN_COS = 0.5           # ...going across or against each other (direction cosine below this; following = Nav2's job)
PLAN_MAX_S = 45.0        # s: a robot waits at most this long for the other one's path to clear
PERSON_AHEAD = 0.50      # m of the robot's path checked for something new standing on it (a person figure)
PERSON_W = 0.09          # m: ...this close to the path (body half width 0.055 + margin)
PERSON_MIN = 0.06        # m: ...and at least this far ahead of the robot's centre (its own front is 0.042)
PERSON_N = 5             # lidar points needed (a few stray points are noise)
PERSON_STATIC = 0.07     # m: points this close to the map's walls / tables / chairs are those, not a person
                         # (0.04 saw chairs / tables as a person on the real robots, 2026-12-26: chairs 1-2 cm off + AMCL)
PERSON_ROBOT = 0.15      # m: points this close to the other robot's body are that robot (its AMCL pose is cm off too)
PERSON_NEAR_ROBOT = 0.50 # m: never go round while the other robot is this close (real 2026-12-26 17:53: went round into it)
PERSON_SEEN = 2          # ticks in a row (1 s) before stopping
PERSON_WAIT_S = 5.0      # s: stop this long; still there -> go round it (serve_tour plans again with it in the costmap)
PERSON_COOL_S = 20.0     # s: after going round, no new stop for this long (the detour passes it closely)
GATE_KEEP_S = 6.0        # s: the pickup area does not change hands again sooner than this
PLAN_SWAP_S = 8.0
ON_PATH = 0.14           # m: a standing robot this close to a path is on it (body 0.11 wide; 0.17 passes by)
ASIDE_ROOM = 0.13        # m: a give-way spot has this much open floor around it (body half 0.055 x 0.10 + margin)
ASIDE_AWAY = 0.25        # m: ...and is this far from the other robot's path (its next 3 m) and body
ASIDE_MAX = 0.60         # m: ...and at most this far from the robot (straight line)
YIELD_COOL_S = 3.0       # s: after going on again, no new 'yield' stop this long        # s: the one going first has not moved and the waiting one is in its way -> swap once
DOCK_R = 0.20           # m: a robot turns in front of its pickup spot within this of the front pose (body 0.163 + margin)
FOOTPRINT = ((0.042, 0.055), (0.042, -0.055), (-0.153, -0.055), (-0.153, 0.055))
KEEP = 200              # trip records kept
STALE_S = 5.0           # service/state older than this while serve_tour is not running = not in service


def sides(info):
    """{table: [(side, return, stop), ...]}: for each serving stop of the table (T2 has one in each aisle),
    side = pickup zone on that aisle (leaving from the other one crosses it), return = where it parks after."""
    poses, exits = info.get('poses', {}), info.get('exits', {})
    zones = sorted(n for n in poses if n.startswith('pickup_'))
    if not zones:
        return {}
    near = lambda y: min(zones, key=lambda z: abs(poses[z]['y'] - y))  # noqa: E731
    serves = info.get('serves') or {}
    if not serves:                                   # older poses.yaml: one stop per table
        for t in info.get('tables', []):
            name = t['name'] if isinstance(t, dict) else t
            serves[f'serve_{name}'] = name
    out = {}
    for stop, table in serves.items():
        serve = poses.get(stop)
        if not serve:
            continue
        side = near(serve['y'])
        then = (exits.get(stop) or {}).get('then') or []
        end = poses.get(then[-1]) if then else None
        out.setdefault(table, []).append((side, near(end['y']) if end else side, stop))
    return out


def stats(trips, robots=()):
    """서빙 통계 from finished trips: overall, per table, per robot, today."""
    def summary(ts):
        done = [t for t in ts if t.get('result') == 'done']
        avg = lambda xs: round(sum(xs) / len(xs), 1) if xs else None  # noqa: E731
        span = lambda t, a, b: t[b] - t[a] if t.get(a) and t.get(b) else None  # noqa: E731
        go = [x for x in (span(t, 'start', 'arrive') for t in done) if x is not None]
        wait = [x for x in (span(t, 'arrive', 'leave') for t in done) if x is not None]
        back = [x for x in (span(t, 'leave', 'end') for t in done) if x is not None]
        total = [x for x in (span(t, 'start', 'end') for t in done) if x is not None]
        taken = [t for t in done if t.get('taken') is not None]
        return {'trips': len(ts), 'done': len(done), 'failed': len(ts) - len(done),
                'avg_go': avg(go), 'avg_wait': avg(wait), 'avg_back': avg(back), 'avg_total': avg(total),
                'taken_rate': round(sum(1 for t in taken if t['taken']) / len(taken), 2) if taken else None}
    day = time.strftime('%Y-%m-%d')
    today = [t for t in trips if t.get('start') and time.strftime('%Y-%m-%d', time.localtime(t['start'])) == day]
    tables = sorted({t.get('table') for t in trips if t.get('table')})
    return {'all': summary(trips), 'today': summary(today),
            'tables': {tb: summary([t for t in trips if t.get('table') == tb]) for tb in tables},
            'robots': {r: summary([t for t in trips if t.get('robot') == r]) for r in robots}}


def moves(robots, zones):
    """robots: {id: {'state': ..., 'zone': ...}} (service/state). Returns [(id, zone)]: parked robots to move
    so that a robot waiting for its pickup zone (waiting_zone) can come in. Only to a zone nobody holds."""
    held = {r['zone'] for r in robots.values() if r.get('zone') and r.get('state') in ('idle', 'moving', 'waiting_zone')}
    out = []
    for rid, r in robots.items():
        if r.get('state') != 'waiting_zone':
            continue
        z = r.get('zone')
        blocker = next((b for b, o in robots.items()
                        if b != rid and o.get('state') == 'idle' and o.get('zone') == z), None)
        if blocker is None:
            continue
        free = [q for q in zones if q != z and q not in held]
        if free:
            out.append((blocker, free[0]))
            held.add(free[0])
    return out


def placed(pose, pts):
    x, y, th = pose[:3]
    c, si = math.cos(th), math.sin(th)
    return [(x + c * a - si * b, y + si * a + c * b) for a, b in pts]


def point_poly_dist(pt, poly):
    """distance from a point to a polygon (0 inside)"""
    x, y = pt
    inside = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    if inside:
        return 0.0
    best = float('inf')
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        dx, dy = x2 - x1, y2 - y1
        t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / ((dx * dx + dy * dy) or 1e-12)))
        best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
    return best



def _dirs(pts):
    """unit direction at each point of a path (a one-point path, standing, has none)"""
    out = []
    for k in range(len(pts)):
        a, b = (pts[k], pts[k + 1]) if k + 1 < len(pts) else (pts[k - 1], pts[k]) if k else (None, None)
        if a is None:
            out.append(None)
            continue
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy)
        out.append((dx / n, dy / n) if n > 1e-6 else None)
    return out


def crossing(pa, pb, d=PLAN_D, cos=PLAN_COS):
    """two paths come within d of each other going across / against each other (a standing robot = across)"""
    if not pa or not pb:
        return False
    da, db = _dirs(pa), _dirs(pb)
    gap = math.dist(pa[0], pb[0]) - 0.02          # only where they get closer than they are now (not moving apart)
    for i, p in enumerate(pa):
        for j, q in enumerate(pb):
            if abs(p[0] - q[0]) < d and abs(p[1] - q[1]) < d and math.dist(p, q) < min(d, gap):
                u, v = da[i], db[j]
                if u is None or v is None or u[0] * v[0] + u[1] * v[1] < cos:
                    return True
    return False


def in_way(path, pt, d=PLAN_D):
    """the point (a robot) lies on the path, past its first 5 cm"""
    return any(math.dist(p, pt) < d for p in path[1:] if math.dist(p, path[0]) > 0.05)

class Service:
    def __init__(self, fleet):
        self.fleet = fleet
        self.stamp = None
        self.sides, self.zones, self.free = {}, [], None
        self.trips = []                 # records, oldest first
        self.open = {}                  # robot -> the trip in progress
        self.last = {}                  # robot -> last service/state seen (by its 't')
        self.sent = {}                  # robot -> time of the last move request
        self.pending = {}               # robot -> (table, by): drink on the tray, every stop of that table blocked
        self.gate = None                # free driving: robot using the pickup area now (the other waits outside)
        self.gated = {}                 # robot -> since when the dashboard holds it at the pickup area
        self.gate_skip = set()          # held GATE_MAX_S already: not again until it has left the area
        self.gate_state = None          # the state the gate robot had when it took the area (one leg)
        self.near_held = {}             # robot -> since when it is stopped because the other moving robot is right there
        self.lock = threading.Lock()
        self.file = os.path.join(getattr(fleet, 'data_dir', '.'), 'service_trips.jsonl')   # every finished trip
        self.history = self.load()
        self.refresh()
        threading.Thread(target=self.loop, daemon=True, name='service').start()

    def load(self):
        try:
            with open(self.file) as f:
                return [json.loads(line) for line in f if line.strip()]
        except (OSError, ValueError):
            return []

    def save(self, trip):
        self.history.append(dict(trip))
        try:
            os.makedirs(os.path.dirname(self.file), exist_ok=True)
            with open(self.file, 'a') as f:
                f.write(json.dumps(trip, ensure_ascii=False) + '\n')
        except OSError as error:
            print(f'[pinky_dashboard] 서빙 기록 저장 실패: {error}')

    def refresh(self):
        stamp = getattr(self.fleet, 'map_stamp', None)
        if self.stamp is not None and stamp == self.stamp:
            return
        info = self.fleet.map['info'] if self.fleet.map else {}
        self.sides = sides(info)
        self.zones = sorted(n for n in info.get('poses', {}) if n.startswith('pickup_'))
        self.free = info.get('free') or None
        self.stamp = stamp or 0

    # ------------------------------------------------------------------ API
    def start(self, rid, pickup_wait=0):
        """serve_tour --service on this robot (it must be parked in a pickup zone, Nav2 up)."""
        return self.fleet.procs.start(rid, 'serve_tour', {'service': True, 'pickup_wait': pickup_wait})

    def stop(self, rid):
        return self.fleet.procs.stop(rid, 'serve_tour')

    def home(self, rid, pickup_wait=0, delay=0.0):
        """픽업존으로: send the robot to its own pickup spot (put down somewhere else, or after stopping). serve_tour
        --service drives home first when it starts, so this (re)starts it. Not while it carries a drink."""
        node = self.fleet.get(rid)
        st = self.state_of(rid).get('state')
        if st in ('to_table', 'at_table'):
            raise RuntimeError(f"{node.robot['name']}: 서빙 중입니다 ({st}) — 먼저 정지하세요")
        procs = self.fleet.procs

        def go():
            time.sleep(delay)                      # two robots: never set off together (the second 10 s later)
            if procs.running(rid, 'serve_tour'):
                procs.stop(rid, 'serve_tour')
                for _ in range(40):
                    if not procs.running(rid, 'serve_tour'):
                        break
                    time.sleep(0.25)
            self.start(rid, pickup_wait)
            node.note('서빙 운영: 픽업존으로 보냄 (대시보드)')
        threading.Thread(target=go, daemon=True, name=f'home-{rid}').start()
        return True

    def loaded(self, rid, table, by='대시보드'):
        """음료 올림 (simulator stand-in for the arm): a drink for `table` is on this robot's tray."""
        if table not in self.sides:
            raise ValueError(f'테이블 {table!r} 없음 ({", ".join(sorted(self.sides))})')
        node = self.fleet.get(rid)
        st = self.state_of(rid)
        if st.get('state') != 'idle':
            raise RuntimeError(f"{node.robot['name']}: 픽업존에서 기다리는 중이 아닙니다 ({st.get('state') or '서빙 운영 꺼짐'})")
        zone = st.get('zone')
        if zone and not self.free and table not in self.own_tables(zone):   # 규칙(2026-12-18): 자기 통로 테이블 음료만 (자유 주행은 아무 테이블)
            raise RuntimeError(f"{node.robot['name']}: {table}은(는) 건너편 통로 테이블입니다 — "
                               f"{zone.replace('pickup_', '픽업 ')}에는 {', '.join(self.own_tables(zone))} 음료만 올립니다")
        if self.free:                              # 자리 고르기 (2026-12-23): 상대 로봇 자리와 겹치지 않는 자리
            stop = self.pick_stop(rid, table)
            if not stop:
                self.pending[rid] = (table, by)
                node.note(f'{table}: 지금 갈 수 있는 자리 없음 (상대 로봇) — 비면 출발', 'warn')
                return table
            node.tray_loaded(table, by, stop)
            return table
        node.tray_loaded(table, by)
        return table

    def stops_of(self, table):
        """This table's serving stops, the usual one first (serve_T3, then serve_T3_v). A table with a fixed stop
        (cafe_layout use: alt — 2026-12-26: T2 · T5 back in, T3 · T4 side) has that one first and the other only
        when the fixed one clashes with the other robot (사용자: 겹치면 한쪽이 가로 — T2 + T4: T4 가로, T3 + T5: T3 가로)."""
        serves = (self.fleet.map['info'] if self.fleet.map else {}).get('serves', {})
        stops = sorted((s for s, t in serves.items() if t == table), key=lambda s: (s != f'serve_{table}', s))
        fixed = (self.free or {}).get('fixed') or {}
        if table in fixed:
            bad = set((self.free or {}).get('bad') or [])
            return [fixed[table]] + [s for s in stops if s != fixed[table] and s not in bad]
        return stops

    def busy_stops(self, rid):
        """(stops the other robots are at, going to or still leaving, their pickup spots, pickup spots they will
        come back to while this robot is out)"""
        busy, homes, back = set(), set(), set()
        self.driving = set()                       # stops another robot is driving to / from right now
        for r in self.fleet.order:
            if r == rid:
                continue
            st = self.state_of(r)
            if st.get('state') in ('to_table', 'at_table', 'returning', 'failed') and st.get('table'):
                busy.add(st.get('stop') or f"serve_{st['table']}")
                if st.get('state') in ('to_table', 'returning'):
                    self.driving.add(st.get('stop') or f"serve_{st['table']}")
            if st.get('zone'):
                homes.add(st['zone'])
                if st.get('state') != 'idle':
                    back.add(st['zone'])
        return busy, homes, back

    def pick_stop(self, rid, table):
        """First stop of the table (가로 serve_T, then 세로 serve_T_v) the other robot does not get in the way of
        (free.blocks / conflicts, worked out by generate). None = wait.
        - a stop the other robot is at / going to / leaving: no pair either way (both have to get in and out)
        - the other robot's pickup spot: it must not block this stop; and if that robot is out, this stop must not
          block its way back in"""
        F = self.free or {}
        blocks = {tuple(p) for p in F.get('blocks') or []}
        conflicts = {tuple(sorted(p)) for p in F.get('conflicts') or []}
        moving = {tuple(sorted(p)) for p in F.get('moving_conflicts') or []}
        bad = set(F.get('bad') or [])
        busy, homes, back = self.busy_stops(rid)
        ok = []
        for stop in self.stops_of(table):
            if stop in bad or stop in busy:
                continue
            if any(tuple(sorted((stop, o))) in conflicts for o in busy):
                continue
            if any(tuple(sorted((stop, o))) in moving for o in self.driving):
                continue                           # clashes only while the other one drives there / back
            if any((h, stop) in blocks for h in homes) or any((stop, h) in blocks for h in back):
                continue
            ok.append(stop)
        if not ok:
            return None
        if table in ((F.get('fixed') or {})):            # its own stop whenever it is clear, else the 가로 one
            return ok[0]
        # leave the other robot a way in (2026-12-25 사용자): of the clear stops, the one after which the fewest other
        # tables have no stop left. T1 가로 shuts both T2 stops, T1 세로 leaves T2 세로 -> T1 세로, and the other
        # robot can go to T2 at once instead of waiting ~70 s. Ties: the usual order (가로 first).
        serves = (self.fleet.map['info'] if self.fleet.map else {}).get('serves', {})
        others = sorted({t for t in serves.values() if t != table})

        def shut(stop):
            return sum(all(o in bad or tuple(sorted((stop, o))) in conflicts or (stop, o) in blocks
                           for o in self.stops_of(t)) for t in others)
        return min(ok, key=lambda st: (shut(st), ok.index(st)))

    def taken(self, rid, by='대시보드'):
        """음료 가져감 (simulator stand-in for the tray sensor)."""
        node = self.fleet.get(rid)
        if self.state_of(rid).get('state') != 'at_table':
            raise RuntimeError(f"{node.robot['name']}: 테이블에서 기다리는 중이 아닙니다")
        node.tray_taken(by)
        return True

    def retry(self, rid, by='대시보드'):
        """실패 뒤 다시 시도: the robot recovers (backs out to open floor) and tries again at once."""
        node = self.fleet.get(rid)
        if self.state_of(rid).get('state') != 'failed':
            raise RuntimeError(f"{node.robot['name']}: 실패 상태가 아닙니다")
        node.service_retry(by)
        return True

    def own_tables(self, zone):
        """Tables served from this pickup zone's own aisle (no crossing): the only drinks put on its tray.
        Free driving (2026-12-22): any table from either pickup spot."""
        if self.free:
            return sorted(self.sides)
        return sorted(t for t, opts in self.sides.items() if zone in {o[0] for o in opts})

    def reset_stats(self):
        """Forget every saved trip (records file emptied) — e.g. after test runs."""
        with self.lock:
            self.history = []
            self.trips = [t for t in self.trips if t.get('end') is None]
            try:
                open(self.file, 'w').close()
            except OSError:
                pass
        return True

    def clear(self):
        with self.lock:
            self.trips = [t for t in self.trips if t.get('end') is None]

    def state_of(self, rid):
        node = self.fleet.get(rid)
        st = dict(node.service or {})
        on = self.fleet.procs.running(rid, 'serve_tour')
        if not on:                                  # the last state is stale once the process is gone
            return {}
        return st

    def state(self):
        with self.lock:
            robots = {rid: {**self.state_of(rid), 'running': self.fleet.procs.running(rid, 'serve_tour')}
                      for rid in self.fleet.order}
            info = self.fleet.map['info'] if self.fleet.map else {}
            return {'robots': robots, 'tables': sorted(self.sides), 'oneway': bool(info.get('oneway') or info.get('ring')), 'ring': bool(info.get('ring')),
                    'own': {z: self.own_tables(z) for z in self.zones},
                    'free': bool(self.free),
                    'sides': {t: [{'side': s, 'return': r, 'stop': st} for s, r, st in o] for t, o in self.sides.items()},
                    'trips': [dict(t) for t in self.trips[-KEEP:]],
                    'stats': stats(self.history, self.fleet.order)}

    # ------------------------------------------------------------------ loop
    def loop(self):
        while True:
            time.sleep(TICK)
            try:
                with self.lock:
                    self.tick()
            except Exception as error:           # keep going; show it in the robots' logs
                for n in self.fleet.nodes.values():
                    n.note(f'서빙 운영 오류: {error}', 'warn')
                time.sleep(3.0)

    def record(self, rid, st):
        """Trip records from the state changes of serve_tour --service."""
        s, now = st.get('state'), st.get('t') or time.time()
        trip = self.open.get(rid)
        if s == 'to_table' or (s == 'waiting_cross' and not trip):
            if not trip:
                trip = {'robot': rid, 'table': st.get('table'), 'start': now, 'arrive': None, 'leave': None,
                        'end': None, 'taken': None, 'result': 'serving'}
                self.trips.append(trip)
                self.open[rid] = trip
                del self.trips[:-KEEP]
        elif not trip:
            return
        elif s == 'at_table':
            trip['arrive'] = trip['arrive'] or now
        elif s == 'returning':           # carries arrived / left too: a short at_table may fall between two ticks
            trip['arrive'] = trip['arrive'] or st.get('arrived')
            trip['leave'] = trip['leave'] or st.get('left') or now
            if st.get('taken') is not None:
                trip['taken'] = bool(st['taken'])
        elif s in ('idle', 'queued', 'failed'):       # one-way loop: a trip ends in the waiting zone
            trip.update(end=now, result='done' if s == 'idle' else 'failed', note=st.get('note', ''))
            del self.open[rid]
            self.save(trip)

    def tick(self):
        self.refresh()
        robots = {}
        for rid in self.fleet.order:
            st = self.state_of(rid)
            if st and st.get('t') != self.last.get(rid):
                self.last[rid] = st.get('t')
                self.record(rid, st)
            if not st and rid in self.open:          # serve_tour stopped mid-trip
                trip = self.open.pop(rid)
                trip.update(end=time.time(), result='failed', note='서빙 운영 정지')
                self.save(trip)
            robots[rid] = st
        for rid, (table, by) in list(self.pending.items()):
            if robots.get(rid, {}).get('state') != 'idle':
                self.pending.pop(rid)
                continue
            stop = self.pick_stop(rid, table)
            if stop:
                self.pending.pop(rid)
                self.fleet.get(rid).tray_loaded(table, by, stop)
        if self.free:
            self.gate_tick(robots)
            self.person_tick(robots)
            self.plan_tick(robots)
            self.near_tick(robots)
        crossing = [r for r, o in robots.items() if o.get('state') == 'waiting_cross']
        if len(crossing) > 1 and time.time() - self.sent.get('deadlock', 0) > 30:
            self.sent['deadlock'] = time.time()        # loaded behind the dashboard's back (the real arm)
            for r in crossing:
                self.fleet.get(r).note('서빙 운영: 두 로봇이 서로 상대 픽업존이 비기를 기다림 — 한 대의 음료를 '
                                       '그 픽업존 쪽 테이블 것으로 바꿔 주세요', 'warn')
        for rid, zone in moves(robots, self.zones):
            if time.time() - self.sent.get(rid, 0) < MOVE_AGAIN_S:
                continue
            self.sent[rid] = time.time()
            other = next((r for r, o in robots.items() if o.get('state') == 'waiting_zone' and o.get('zone') != zone), '')
            name = self.fleet.get(other).robot['name'] if other else '다른 로봇'
            self.fleet.get(rid).service_move(zone, f'{name}이(가) 돌아올 자리를 비움')

    # ------------------------------------------------------------------ free driving: pickup area, one at a time
    def near_home(self, rid, st):
        """distance (m) from the robot to the front of its own pickup spot, or None"""
        info = self.fleet.map['info'] if self.fleet.map else {}
        front = info.get('poses', {}).get('front_' + (st.get('zone') or ''))
        pose = self.fleet.get(rid).map_pose()
        if not front or not pose:
            return None
        return ((pose[0] - front['x']) ** 2 + (pose[1] - front['y']) ** 2) ** 0.5

    def goal_of(self, rid, st):
        """map (x, y) the robot is driving to now: its table stop, or its pickup spot coming back"""
        poses = (self.fleet.map['info'] if self.fleet.map else {}).get('poses', {})
        p = poses.get(st.get('stop') if st.get('state') == 'to_table' else st.get('zone') or '')
        return (p['x'], p['y']) if p else None

    def path_of(self, rid, ahead=PLAN_AHEAD):
        """the next `ahead` m the robot will drive (its Nav2 plan), or just where it is (reverse leg, standing)"""
        node = self.fleet.get(rid)
        pose = node.map_pose()
        if not pose:
            return []
        rp = getattr(node, 'remaining_plan', None)
        pts = rp(pose, ahead) if rp else []
        route = [tuple(q) for q in (getattr(node, 'route', None) or [])]
        if not pts and len(route) > 1:             # free driving: serve_tour follows its own path (followPath, no
            k = min(range(len(route)), key=lambda i: math.dist(route[i], pose[:2]))   # Nav2 'navigating'): the
            pts, length = [tuple(pose[:2])], 0.0                                       # path it published,
            for q in route[k:]:                                                        # from the nearest point on
                length += math.dist(pts[-1], q)
                pts.append(q)
                if length >= ahead:
                    break
        return pts if len(pts) > 1 else [tuple(pose[:2])]

    def static_mask(self):
        """map cells that are walls / tables / chairs, grown by PERSON_STATIC (AMCL is a few cm off)"""
        m = self.fleet.map
        if not m or m.get('grid') is None:
            return None
        if getattr(self, '_static', None) is None or self._static[0] is not m:
            import cv2
            import numpy as np
            res = m['info']['resolution']
            k = max(1, int(round(PERSON_STATIC / res)))
            occ = (m['grid'] < 128).astype(np.uint8)
            self._static = (m, cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))))
        return self._static[1]

    def is_static(self, pt):
        mask = self.static_mask()
        if mask is None:
            return False
        info = self.fleet.map['info']
        res, (ox, oy) = info['resolution'], info['origin']
        c, r = int((pt[0] - ox) / res), info['height'] - 1 - int((pt[1] - oy) / res)
        return not (0 <= r < mask.shape[0] and 0 <= c < mask.shape[1]) or bool(mask[r, c])

    def blocking(self, rid, path, robots):
        """lidar points (not the map, not the other robot) standing on the robot's path ahead -> their centre, or None"""
        node = self.fleet.get(rid)
        pose = node.map_pose()
        if not pose or len(path) < 2 or not hasattr(node, 'scan_points'):
            return None
        info = self.fleet.map['info'] if self.fleet.map else {}
        fp = info.get('footprint') or FOOTPRINT
        others = [placed(p, fp) for o in robots if o != rid for p in [self.fleet.get(o).map_pose()] if p]
        hits = []
        for pt in node.scan_points(pose):
            if math.dist(pt, pose[:2]) < PERSON_MIN or math.dist(pt, pose[:2]) > PERSON_AHEAD + PERSON_W:
                continue
            if min(math.dist(pt, q) for q in path) > PERSON_W:
                continue
            if any(point_poly_dist(pt, poly) < PERSON_ROBOT for poly in others) or self.is_static(pt):
                continue
            hits.append(pt)
        if len(hits) < PERSON_N:
            return None
        return (sum(p[0] for p in hits) / len(hits), sum(p[1] for p in hits) / len(hits))

    def person_tick(self, robots):
        """Something new stands on a moving robot's path (a person figure, 2026-12-26 사용자): stop (traffic/hold
        'person'); gone within PERSON_WAIT_S -> go on the same way, still there -> let go anyway: serve_tour plans
        again from a cleared global costmap with the current scan, so the new path goes round it. No new stop for
        PERSON_COOL_S after going round."""
        if not hasattr(self, 'person'):
            self.person = {}
        now = time.time()
        for rid, st in robots.items():
            node = self.fleet.get(rid)
            p = self.person.get(rid)
            moving = st.get('state') in ('to_table', 'returning')
            if p and p['phase'] == 'hold':
                gone = not moving or self.blocking(rid, p['path'], robots) is None
                me = node.map_pose()
                crowded = me and any(q and math.dist(q[:2], me[:2]) < PERSON_NEAR_ROBOT     # out driving, not parked
                                     for o, ost in robots.items() if o != rid and ost.get('state') in ('to_table', 'returning', 'failed')
                                     for q in [self.fleet.get(o).map_pose()])
                if not gone and crowded and now - p['since'] < PLAN_MAX_S:
                    continue                       # the other robot is right here: going round would hit it — wait on
                if gone or now - p['since'] >= PERSON_WAIT_S:
                    if node.hold == 'person':
                        node.set_hold('')
                    if gone:
                        del self.person[rid]
                        if moving:
                            node.note('서빙 운영: 길이 비어서 그대로 감')
                    else:
                        self.person[rid] = {'phase': 'cool', 'until': now + PERSON_COOL_S}
                        node.note(f'서빙 운영: {PERSON_WAIT_S:.0f} s 지나도 그대로 — 돌아서 감', 'warn')
                continue
            if p and p['phase'] == 'cool':
                if now < p['until'] and moving:
                    continue
                del self.person[rid]
            if not moving or node.hold:
                continue
            path = self.path_of(rid, PERSON_AHEAD)
            hit = self.blocking(rid, path, robots)
            seen = getattr(self, 'person_seen', None)
            if seen is None:
                seen = self.person_seen = {}
            seen[rid] = seen.get(rid, 0) + 1 if hit else 0
            if hit and seen[rid] >= PERSON_SEEN:
                seen[rid] = 0
                self.person[rid] = {'phase': 'hold', 'since': now, 'path': path, 'at': hit}
                node.set_hold('person')
                node.note(f'서빙 운영: 길 앞에 사람(장애물) ({hit[0]:.2f}, {hit[1]:.2f}) — {PERSON_WAIT_S:.0f} s 기다림', 'warn')

    def plan_tick(self, robots):
        """Two moving robots whose next metre of path crosses (or runs against) the other's: the one that left
        later waits where it is (traffic/hold 'yield') BEFORE they get close, and goes on as soon as the other
        one's path no longer crosses its own (real robots 2026-12-26: T4 lane exit x T5 front, bumped twice; the
        'near' rule stopped them at 7-8 cm, too late). Both keep moving whenever their paths do not cross."""
        if not hasattr(self, 'yielded'):
            self.yielded = {}
        if not hasattr(self, 'yield_cool'):
            self.yield_cool = {}
        moving = [r for r, st in robots.items() if st.get('state') in ('to_table', 'returning')]
        now = time.time()
        for w in list(self.yielded):                 # let go
            y = self.yielded[w]
            p = y['other']
            node, pnode = self.fleet.get(w), self.fleet.get(p)
            ph = pnode.hold
            reason = None
            if w not in moving or p not in moving:
                reason = 'parked'
            elif now - y['since'] > PLAN_MAX_S:
                reason = 'timeout'
            elif ph and ph != 'yield' and not in_way(y['path'], self.path_of(p)[0], ON_PATH):
                reason = 'other held'              # the gate stopped the other one: it is not coming (and not in the way)
            else:
                pp = self.path_of(p)
                if not crossing(y['path'], pp):
                    y['clear_n'] = y.get('clear_n', 0) + 1  # clear twice in a row (1 s): no wait-go-wait-go
                    if y['clear_n'] < 2:                    # (real 2026-12-26 16:51:18-22, plans flicker)
                        continue
                    reason = 'clear'
                else:
                    y['clear_n'] = 0
                if not reason and not y['swapped'] and not y.get('aside') and now - y['since'] > PLAN_SWAP_S and pp and y['p0'] \
                        and math.dist(pp[0], y['p0']) < 0.03 and in_way(pnode_path := pp, y['path'][0]):
                    del self.yielded[w]             # the waiting one stands in the first one's way: swap once
                    if node.hold == 'yield':
                        node.set_hold('')
                    self.hold_yield(p, w, pnode_path, swapped=True)
                    continue
            if reason:
                del self.yielded[w]
                if y.get('aside') and getattr(node, 'nav_target', None) == 'give_way':
                    try:                            # still driving aside: stop that first, serve_tour plans from here
                        node.cancel_goal()
                    except Exception:               # noqa: BLE001 — already there
                        pass
                if node.hold == 'yield':
                    node.set_hold('')
                if reason == 'clear':
                    node.note(f'서빙 운영: {pnode.robot["name"]}의 길이 비켜서 다시 출발')
                    self.yield_cool[w] = now + YIELD_COOL_S
        if len(moving) != 2 or self.yielded:
            return
        a, b = moving
        pa, pb = self.path_of(a), self.path_of(b)
        if not crossing(pa, pb):
            return
        first, later = sorted(moving, key=lambda r: self.leg_start(r, robots[r]))
        paths = {a: pa, b: pb}
        if in_way(paths[first], paths[later][0]) and not in_way(paths[later], paths[first][0]):
            first, later = later, first             # the later one stands in the first one's way: it goes on
        fh = self.fleet.get(first).hold
        if fh and fh != 'yield' and not in_way(paths[later], paths[first][0], ON_PATH):
            return                                   # the first one is stopped anyway (gate) and not in the way
        # stopped right on the later one's path: wait anyway — never drive into a standing robot (real 2026-12-26 17:19)
        self.hold_yield(later, first, paths[later])

    def hold_yield(self, rid, other, path, swapped=False):
        node = self.fleet.get(rid)
        if node.hold:                              # held already (pickup gate / near)
            return
        if not swapped and time.time() < getattr(self, 'yield_cool', {}).get(rid, 0.0):
            return                                 # just let go: give it a moment before stopping it again
        op = self.path_of(other)
        spot = self.aside_spot(rid, other, path)
        self.yielded[rid] = {'other': other, 'path': path, 'since': time.time(), 'swapped': swapped,
                             'p0': op[0] if op else None, 'aside': spot}
        node.set_hold('yield')
        name = self.fleet.get(other).robot['name']
        if spot:
            # move aside into open floor instead of standing in the way (2026-12-26 사용자: 둘이 동시에 움직이게)
            def go():
                time.sleep(0.6)                   # serve_tour cancels its own path first
                try:
                    if self.yielded.get(rid, {}).get('aside') == spot:
                        node.go_to('give_way', spot, '비켜 주기')
                except Exception as error:        # noqa: BLE001 — then it just waits where it is
                    node.note(f'서빙 운영: 비켜 주기 못 함 ({error}) — 그 자리에서 기다림', 'warn')
            threading.Thread(target=go, daemon=True, name=f'aside-{rid}').start()
            node.note(f'서빙 운영: {name}와(과) 갈 길이 겹침 — 넓은 곳 ({spot[0]:.2f}, {spot[1]:.2f})으로 비켜 줌', 'warn')
            return
        why = '길을 비켜 주려고' if swapped else '먼저 지나가게'
        node.note(f'서빙 운영: {name}와(과) 갈 길이 겹침 — {name}이(가) {why} 미리 기다림', 'warn')

    def open_mask(self):
        """map cells with ASIDE_ROOM of open floor around them"""
        m = self.fleet.map
        if not m or m.get('grid') is None:
            return None
        if getattr(self, '_open', None) is None or self._open[0] is not m:
            import cv2
            import numpy as np
            k = max(1, int(round(ASIDE_ROOM / m['info']['resolution'])))
            occ = (m['grid'] < 128).astype(np.uint8)
            self._open = (m, cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))) == 0)
        return self._open[1]

    def aside_spot(self, rid, other, path):
        """a spot in open floor near `rid`, well off the other robot's path, reachable without crossing it, facing
        where `rid` was going — or None (then it waits where it is). Only on an open leg (serve_tour's own path)."""
        node = self.fleet.get(rid)
        pose = node.map_pose()
        mask = self.open_mask()
        if not pose or mask is None or len(getattr(node, 'route', None) or []) < 2 or not hasattr(node, 'go_to'):
            return None
        info = self.fleet.map['info']
        res, (ox, oy), h = info['resolution'], info['origin'], info['height']
        theirs = self.path_of(other, 3.0)
        them = theirs[0]
        now_gap = math.dist(them, pose[:2])
        best = None
        step = 0.05
        n = int(ASIDE_MAX / step)
        for i in range(-n, n + 1):
            for j in range(-n, n + 1):
                q = (pose[0] + i * step, pose[1] + j * step)
                d = math.dist(q, pose[:2])
                if d > ASIDE_MAX or d < 0.08:
                    continue
                c, r = int((q[0] - ox) / res), h - 1 - int((q[1] - oy) / res)
                if not (0 <= r < mask.shape[0] and 0 <= c < mask.shape[1]) or not mask[r, c]:
                    continue
                if min(math.dist(q, t) for t in theirs) < ASIDE_AWAY:
                    continue
                way = [(pose[0] + (q[0] - pose[0]) * k / 8, pose[1] + (q[1] - pose[1]) * k / 8) for k in range(1, 9)]
                if any(math.dist(w, them) < min(now_gap, ASIDE_AWAY) for w in way):
                    continue                       # getting there would go toward the other robot
                if best is None or d < best[0]:
                    best = (d, q)
        if not best:
            return None
        goal = path[-1] if len(path) > 1 else pose[:2]
        q = best[1]
        return (q[0], q[1], math.atan2(goal[1] - q[1], goal[0] - q[0]))

    def near_tick(self, robots):
        """Two robots both moving can meet where neither one's parked stop is in the way (real robots 2026-12-26:
        serving1 at the top of the T4 side lane, serving2 turning in front of T5 to back in -> bumped; the stop
        conflicts only cover one parked robot + one moving). When the bodies come within NEAR_HOLD_M, the one that
        left later stops (traffic/hold 'near') and the one that left first goes on; if they are still that close
        after NEAR_SWAP_S the stopped one is in the way, so they swap once."""
        info = self.fleet.map['info'] if self.fleet.map else {}
        fp = info.get('footprint') or FOOTPRINT
        moving = [r for r, st in robots.items() if st.get('state') in ('to_table', 'returning')]
        bodies = {r: self.fleet.get(r).map_pose() for r in robots}
        gap = None
        if len(moving) == 2 and all(bodies.get(r) for r in moving):
            A, B = (placed(bodies[r], fp) for r in moving)
            gap = min(min(point_poly_dist(p, B) for p in A), min(point_poly_dist(p, A) for p in B))
        def held_else(r):                          # stopped by something else (the pickup gate): it cannot go first
            h = self.fleet.get(r).hold
            return bool(h) and h != 'near'
        for rid in list(self.near_held):           # let go: apart again, parked, stopped serving, too long, or
            since = self.near_held[rid][0]          # the one it waits for is itself held (real 2026-12-26: deadlock)
            others = [r for r in moving if r != rid]
            if (gap is None or gap > NEAR_FREE_M or rid not in moving or time.time() - since > NEAR_MAX_S
                    or any(held_else(r) for r in others)):
                self.release_near(rid)
        if gap is not None and gap < NEAR_HOLD_M and len(self.near_held) == 1:
            (held, (since, swapped)), = self.near_held.items()
            if not swapped and time.time() - since > NEAR_SWAP_S:      # the later one is in the first one's way
                first = next(r for r in moving if r != held)
                self.release_near(held)
                self.hold_near(first, held, gap, swapped=True)
            return
        if gap is None or gap >= NEAR_HOLD_M or self.near_held:
            return
        first, later = sorted(moving, key=lambda r: self.leg_start(r, robots[r]))
        if held_else(first):                       # the gate stopped the first one: the later one goes on
            first, later = later, first
        if held_else(later):
            return
        self.hold_near(later, first, gap)

    def leg_start(self, rid, st):
        """when `rid` left for the leg it is on: the trip start (to_table) or when it left the table (returning)"""
        trip = getattr(self, 'open', {}).get(rid) or {}
        t = trip.get('leave') if st.get('state') == 'returning' else trip.get('start')
        return t or st.get('t') or time.time()

    def release_near(self, rid):
        self.near_held.pop(rid, None)
        node = self.fleet.get(rid)
        if node.hold == 'near':
            node.set_hold('')

    def hold_near(self, rid, other, gap, swapped=False):
        node = self.fleet.get(rid)
        if node.hold:                              # the pickup gate already holds it
            return
        self.near_held[rid] = (time.time(), swapped)
        node.set_hold('near')
        name = self.fleet.get(other).robot['name']
        why = '길을 막고 있어 비켜 주게' if swapped else '먼저 출발했으니 먼저 지나가게'
        node.note(f'서빙 운영: {name}와(과) {gap * 100:.0f} cm — {name}이(가) {why} 잠깐 멈춤', 'warn')

    def dock_blocker(self, rid, robots):
        """the other robot standing where `rid` has to turn in front of its own pickup spot, or None.
        A robot serving T6 stands in pickup_1's turning space (T1: pickup_2's) — 72-pair T3 -> T6, 2026-12-26."""
        info = self.fleet.map['info'] if self.fleet.map else {}
        front = info.get('poses', {}).get('front_' + (robots.get(rid, {}).get('zone') or ''))
        if not front:
            return None
        fp = info.get('footprint') or FOOTPRINT
        for o, st in robots.items():
            if o == rid or st.get('state') not in ('to_table', 'at_table', 'returning', 'failed'):
                continue
            pose = self.fleet.get(o).map_pose()
            if pose and point_poly_dist((front['x'], front['y']), placed(pose, fp)) < DOCK_R:
                return o
        return None

    def gate_tick(self, robots):
        """Both pickup fronts are 0.2 m apart and a robot needs ~0.32 m to turn: two robots coming home together
        lock each other in front of the pickup zones (T6 -> T3 pair, 2026-12-25). The first robot to come within
        GATE_R of its pickup front (coming back, or still leaving) has the area; the other one coming back is held
        (traffic/hold 'gate': serve_tour stops where it is) until the first one is parked or gone. A robot leaving
        its pickup spot while the other one has the area waits too (2026-12-26)."""
        near = {}
        for rid, st in robots.items():
            d = self.near_home(rid, st) if st.get('state') in ('returning', 'to_table', 'failed') else None
            near[rid] = d is not None and d < GATE_R
        # a robot whose turning space another robot stands in cannot use the area: that other one goes first
        # only a robot coming back needs its turning space: one already leaving drives away from it (real 2026-12-26
        # 17:18: serving 1 leaving for T1 counted as 'blocked' when serving 2 set off -> held mid-way -> serving 2 hit it)
        blk = {rid: self.dock_blocker(rid, robots) for rid, st in robots.items() if st.get('state') == 'returning'}
        g = self.gate
        # whoever has the area keeps it at least GATE_KEEP_S (real 2026-12-26 17:04: serving 2 leaving for T4 and serving 1
        # back from T1 blocked each other's turning space -> the area changed hands every 2-6 s, both stop-start)
        kept = time.time() - getattr(self, 'gate_since', 0.0) < GATE_KEEP_S and not getattr(self, 'gate_fallback', False)
        if g and blk.get(g) and not kept:
            self.gate = g = None
        # the area is held for one leg: leaving it, or coming back. A short table trip (T5: never 0.45 m away) must
        # not carry the claim from leaving to coming back (T5 -> T2 pair 2026-12-26: both robots locked 4 cm apart)
        if g and (not near.get(g) or robots.get(g, {}).get('state') != self.gate_state):
            self.gate = g = None
        if not g:
            inside = [r for r in robots if near.get(r) and not blk.get(r)] or [r for r in robots if near.get(r)]
            if inside:                                    # leaving first (it is on its way out), then the nearer one
                # leaving first (it is on its way out) — of two leaving, the one that set off first — then the nearer one
                self.gate = g = min(inside, key=lambda r: (robots[r].get('state') == 'returning',
                                                           self.leg_start(r, robots[r]) if robots[r].get('state') == 'to_table' else 0,
                                                           self.near_home(r, robots[r]) or 9))
                self.gate_state = robots[g].get('state')
                self.gate_since = time.time()
                self.gate_fallback = bool(blk.get(g))     # got it only because nobody free was near: not kept
        for rid, st in robots.items():
            if not near.get(rid):
                self.gate_skip.discard(rid)
            # anyone else in the area waits where it is: coming back (outside), or still parked at its pickup spot
            blocked = bool(blk.get(rid) and st.get('state') == 'returning')    # waits until the other one has left
            want = bool(((g and rid != g) or blocked) and near.get(rid) and st.get('state') in ('returning', 'to_table')
                        and rid not in self.gate_skip)
            since = self.gated.get(rid)
            if want and since is None:
                self.gated[rid] = time.time()
                self.fleet.get(rid).set_hold('gate')
                who = g if g and rid != g else blk.get(rid)
                self.fleet.get(rid).note(f'서빙 운영: {self.fleet.get(who).robot["name"]}이(가) 픽업존 앞을 쓰는 중 — 잠깐 대기')
            elif since is not None and (not want or time.time() - since > GATE_MAX_S):
                del self.gated[rid]
                if want:                                 # held too long: let it go (its own recovery takes over)
                    self.gate_skip.add(rid)
                if self.fleet.get(rid).hold in ('gate', ''):
                    self.fleet.get(rid).set_hold('')
