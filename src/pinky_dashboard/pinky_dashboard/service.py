"""서빙 운영 (drink-triggered service) for the two serving robots.

Each robot runs `serve_tour --service` and decides for itself: the one whose tray gets a drink leaves at once
for that drink's table (no dispatcher), waits there until the drink is taken (at most 60 s), U-turns and backs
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
import math
import threading
import time

TICK = 0.5
MOVE_AGAIN_S = 10.0     # do not repeat a move request sooner than this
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


class Service:
    def __init__(self, fleet):
        self.fleet = fleet
        self.stamp = None
        self.sides, self.zones = {}, []
        self.trips = []                 # records, oldest first
        self.open = {}                  # robot -> the trip in progress
        self.last = {}                  # robot -> last service/state seen (by its 't')
        self.sent = {}                  # robot -> time of the last move request
        self.lock = threading.Lock()
        self.refresh()
        threading.Thread(target=self.loop, daemon=True, name='service').start()

    def refresh(self):
        stamp = getattr(self.fleet, 'map_stamp', None)
        if self.stamp is not None and stamp == self.stamp:
            return
        info = self.fleet.map['info'] if self.fleet.map else {}
        self.sides = sides(info)
        self.zones = sorted(n for n in info.get('poses', {}) if n.startswith('pickup_'))
        self.stamp = stamp or 0

    # ------------------------------------------------------------------ API
    def start(self, rid, pickup_wait=60):
        """serve_tour --service on this robot (it must be parked in a pickup zone, Nav2 up)."""
        return self.fleet.procs.start(rid, 'serve_tour', {'service': True, 'pickup_wait': pickup_wait})

    def stop(self, rid):
        return self.fleet.procs.stop(rid, 'serve_tour')

    def loaded(self, rid, table, by='대시보드'):
        """음료 올림 (simulator stand-in for the arm): a drink for `table` is on this robot's tray."""
        if table not in self.sides:
            raise ValueError(f'테이블 {table!r} 없음 ({", ".join(sorted(self.sides))})')
        node = self.fleet.get(rid)
        st = self.state_of(rid)
        if st.get('state') != 'idle':
            raise RuntimeError(f"{node.robot['name']}: 픽업존에서 기다리는 중이 아닙니다 ({st.get('state') or '서빙 운영 꺼짐'})")
        zone = st.get('zone')
        own = {side for side, _, _ in self.sides[table]}
        if zone and zone not in own:                 # it has to cross to the other aisle: that zone must empty
            other = next((r for r in self.fleet.order if r != rid
                          and self.state_of(r).get('state') == 'waiting_cross'
                          and self.state_of(r).get('cross') == zone), None)
            if other:
                raise RuntimeError(f"{node.robot['name']}: {table}은(는) 건너편 통로 테이블인데, "
                                   f"{self.fleet.get(other).robot['name']}도 이 로봇 자리가 비기를 기다리는 중 — 서로 기다려 멈춥니다. "
                                   f"이 로봇에는 {', '.join(t for t, o in sorted(self.sides.items()) if zone in {x[0] for x in o})} 음료를 올려 주세요")
        node.tray_loaded(table, by)
        return table

    def taken(self, rid, by='대시보드'):
        """음료 가져감 (simulator stand-in for the tray sensor)."""
        node = self.fleet.get(rid)
        if self.state_of(rid).get('state') != 'at_table':
            raise RuntimeError(f"{node.robot['name']}: 테이블에서 기다리는 중이 아닙니다")
        node.tray_taken(by)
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
            return {'robots': robots, 'tables': sorted(self.sides),
                    'sides': {t: [{'side': s, 'return': r, 'stop': st} for s, r, st in o] for t, o in self.sides.items()},
                    'trips': [dict(t) for t in self.trips[-KEEP:]]}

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
        elif s == 'returning':
            trip['leave'] = trip['leave'] or now
            if st.get('taken') is not None:
                trip['taken'] = bool(st['taken'])
        elif s in ('idle', 'failed'):
            trip.update(end=now, result='done' if s == 'idle' else 'failed', note=st.get('note', ''))
            del self.open[rid]

    def tick(self):
        self.refresh()
        robots = {}
        for rid in self.fleet.order:
            st = self.state_of(rid)
            if st and st.get('t') != self.last.get(rid):
                self.last[rid] = st.get('t')
                self.record(rid, st)
            if not st and rid in self.open:          # serve_tour stopped mid-trip
                self.open.pop(rid).update(end=time.time(), result='failed', note='서빙 운영 정지')
            robots[rid] = st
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
