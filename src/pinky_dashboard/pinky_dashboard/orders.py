"""주문 받기 · 자동 배정 (order queue + dispatcher) for the two serving robots.

The robots wait in the two pickup zones under the arm (pickup_1 on the lower aisle line, pickup_2 on the
upper). The arm puts the drink on the tray of the robot that will take it, the robot serves the table and
comes back by the U-turn: it leaves by the *other* aisle and backs into the pickup zone on that side.

Rules (TC-21, the geometry of this cafe):
- A pickup zone serves the tables of its own aisle (serving pose nearest in y). A robot crosses to the other
  aisle only when the pickup zone there is empty (the turn there sweeps that zone).
- After serving it parks in the pickup zone on the side it comes out on (`return`), so that zone must not
  be wanted by anybody else. If the other robot is parked there idle, it takes an order from its own side
  (both leave, they swap) or, with none, moves over to the zone being vacated.
- One table per trip. Orders are served oldest first, except that an order whose robot cannot go yet does
  not hold up one that can.

`plan()` is pure (state in, actions out) so the rules can be tested without ROS.
"""
import itertools
import math
import threading
import time

TICK = 1.0
LOAD_S = 3.0          # s the robot waits in the pickup zone before leaving (the arm loads the tray)
AT_POSE = 0.08        # m: parked in a pickup zone = this close to its pose
KEEP_DONE = 60


def sides(info):
    """{table: (side, return)} pickup zones: side = where its robot starts, return = where it parks after."""
    poses, exits = info.get('poses', {}), info.get('exits', {})
    zones = sorted(n for n in poses if n.startswith('pickup_'))
    if not zones:
        return {}
    near = lambda y: min(zones, key=lambda z: abs(poses[z]['y'] - y))  # noqa: E731
    out = {}
    for t in info.get('tables', []):
        name = t['name'] if isinstance(t, dict) else t
        serve = poses.get(f'serve_{name}')
        if not serve:
            continue
        side = near(serve['y'])
        then = (exits.get(f'serve_{name}') or {}).get('then') or []
        end = poses.get(then[-1]) if then else None
        ret = near(end['y']) if end else side
        out[name] = (side, ret)
    return out


def plan(queue, robots, table_sides):
    """Next assignments.

    queue: queued orders, oldest first: [{'id', 'table'}]
    robots: {id: {'at': pickup zone if parked idle there else None, 'busy': bool, 'returning': zone or None}}
            (busy = on a trip / moving / manual tour; returning = zone it will park in, if known)
    Returns [('serve', robot, order_id, return_zone)] and/or [('move', robot, zone)].
    At most one serving trip per robot, decided in one call.
    """
    acts = []
    taken = {r: dict(v) for r, v in robots.items()}
    if any(v['busy'] and v.get('returning') is None for v in taken.values()):
        return acts                                  # a tour we did not plan (명령 tab): its end is unknown
    used = set()

    def occupant(zone):
        return next((r for r, v in taken.items() if v['at'] == zone and not v['busy']), None)

    def wanted(zone, but=None):
        return any(v.get('returning') == zone for r, v in taken.items() if r != but)

    def send(robot, order, ret):
        acts.append(('serve', robot, order['id'], ret))
        taken[robot].update(busy=True, returning=ret, at=None)
        used.add(order['id'])

    for order in queue:
        if order['id'] in used or order['table'] not in table_sides:
            continue
        side, ret = table_sides[order['table']]
        x = occupant(side)
        if x is None:                                # crossing over: only into an empty zone nobody wants
            y = occupant(ret)
            if y is None or any(v['at'] == side for v in taken.values()) or wanted(side):
                continue
            if wanted(ret, but=y):
                continue
            send(y, order, ret)                      # leaves ret, serves across, parks back in ret
            continue
        if wanted(ret, but=x):
            continue
        y = occupant(ret)
        if y is not None and y != x:
            # the robot parked where x will come back: give it an order from its own side that ends where x
            # is now, else move it there
            swap = next((o for o in queue if o['id'] not in used and o['id'] != order['id']
                         and table_sides.get(o['table']) == (ret, side)), None)
            if wanted(side, but=y):
                continue
            send(x, order, ret)
            if swap:
                send(y, swap, side)
            else:
                acts.append(('move', y, side))
                taken[y].update(busy=True, returning=side, at=None)
            continue
        send(x, order, ret)
    return acts


class Orders:
    def __init__(self, fleet):
        self.fleet = fleet
        self.stamp = None
        self.sides, self.poses = {}, {}
        self.refresh()
        self.auto = True
        self.orders = []                 # every order, oldest first
        self.trips = {}                  # robot -> {'order': id or None, 'returning': zone, 'started': t}
        self.ids = itertools.count(1)
        self.lock = threading.Lock()
        threading.Thread(target=self.loop, daemon=True, name='orders').start()

    def refresh(self):
        """Tables / pickup zones from the current map (again after `generate`: names or zones may change)."""
        stamp = getattr(self.fleet, 'map_stamp', None)
        if self.stamp is not None and stamp == self.stamp:
            return
        info = self.fleet.map['info'] if self.fleet.map else {}
        self.sides, self.poses, self.stamp = sides(info), info.get('poses', {}), stamp or 0

    # ------------------------------------------------------------------ API
    def add(self, table):
        if table not in self.sides:
            raise ValueError(f'테이블 {table!r} 없음 ({", ".join(sorted(self.sides))})')
        with self.lock:
            o = {'id': next(self.ids), 'table': table, 'state': 'queued', 'robot': None,
                 'created': time.time(), 'started': None, 'ended': None, 'note': ''}
            self.orders.append(o)
        return o

    def cancel(self, oid):
        with self.lock:
            o = self.find(oid)
            if o['state'] != 'queued':
                raise RuntimeError('이미 배정된 주문은 취소할 수 없습니다 (명령 탭에서 투어 정지)')
            o.update(state='canceled', ended=time.time())
        return o

    def set_auto(self, on):
        self.auto = bool(on)
        return self.auto

    def clear_done(self):
        with self.lock:
            self.orders = [o for o in self.orders if o['state'] in ('queued', 'serving')]

    def state(self):
        with self.lock:
            return {'auto': self.auto, 'orders': [dict(o) for o in self.orders[-KEEP_DONE:]],
                    'sides': {t: {'side': s, 'return': r} for t, (s, r) in self.sides.items()},
                    'trips': {r: dict(t) for r, t in self.trips.items()}}

    def find(self, oid):
        o = next((o for o in self.orders if o['id'] == int(oid)), None)
        if o is None:
            raise KeyError(f'주문 {oid} 없음')
        return o

    # ------------------------------------------------------------------ loop
    def loop(self):
        while True:
            time.sleep(TICK)
            try:
                with self.lock:
                    self.tick()
            except Exception as error:           # keep going; show it in the robots' logs
                for n in self.fleet.nodes.values():
                    n.note(f'주문 배정 오류: {error}', 'warn')
                time.sleep(3.0)

    def parked_at(self, node):
        p = node.map_pose()
        if p is None:
            return None
        for z, q in self.poses.items():
            if z.startswith('pickup_') and math.hypot(p[0] - q['x'], p[1] - q['y']) < AT_POSE:
                return z
        return None

    def tick(self):
        self.refresh()
        procs = self.fleet.procs
        # finished trips
        for rid, trip in list(self.trips.items()):
            if procs.running(rid, 'serve_tour'):
                continue
            st = (procs.snapshot(rid).get('serve_tour') or {}).get('state')
            o = next((o for o in self.orders if o['id'] == trip['order']), None) if trip['order'] else None
            if o:
                o.update(state='done' if st == 'done' else 'failed', ended=time.time(),
                         note='' if st == 'done' else f'서빙 투어 {st}')
            del self.trips[rid]
        if not self.auto:
            return
        queue = [o for o in self.orders if o['state'] == 'queued']
        robots = {}
        for rid, node in self.fleet.nodes.items():
            touring = procs.running(rid, 'serve_tour')
            moving = node.nav.get('state') in ('navigating', 'canceling')
            trip = self.trips.get(rid)
            if touring or moving:                    # on a trip: ours (known end) or someone else's (unknown)
                robots[rid] = {'at': None, 'busy': True, 'returning': trip['returning'] if trip else None}
                continue
            at = self.parked_at(node)
            ready = node.topic_alive('odom') and not (self.fleet.traffic and self.fleet.traffic.busy(node))
            # not ready (no odom, giving way): not sent anywhere, but its zone stays its own ('' = no zone)
            robots[rid] = {'at': at if ready else None, 'busy': not ready, 'returning': None if ready else (at or '')}
        if not queue and not any(v['at'] for v in robots.values()):
            return
        for act in plan(queue, robots, self.sides):
            if act[0] == 'serve':
                _, rid, oid, ret = act
                o = self.find(oid)
                procs.start(rid, 'serve_tour', {'stops': f"serve_{o['table']} pickup", 'load_first': LOAD_S})
                o.update(state='serving', robot=rid, started=time.time())
                self.trips[rid] = {'order': oid, 'returning': ret, 'started': time.time()}
                self.fleet.get(rid).note(f"주문 #{oid} {o['table']} 배정 → 끝나면 {ret}")
            else:
                _, rid, zone = act
                procs.start(rid, 'serve_tour', {'stops': zone, 'load_first': 0})
                self.trips[rid] = {'order': None, 'returning': zone, 'started': time.time()}
                self.fleet.get(rid).note(f'{zone}(으)로 옮김 — 다른 로봇이 돌아올 자리를 비움')
