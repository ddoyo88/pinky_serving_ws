"""교통 정리: the aisle holds one robot at a time; the other waits at the aisle entrance.

The cafe has one aisle between the two rows of tables (560 mm: room for one robot to turn round,
not for two to pass). The manager gives the aisle to one robot at a time:

  * A robot owns the aisle from when it is granted entry until it has left (its pose is outside the
    aisle and its path no longer goes in).
  * A robot whose next AHEAD metres of path (Nav2 plan + the rest of its serve tour, topic
    traffic/route) go into the aisle while the other robot owns it is held: its goal is cancelled
    and it drives to its own gate (poses.yaml `gates`, gate_N for the robot using waiting_N), beside
    the aisle entrance and clear of the centre line so the robot coming out can pass.
    serve_tour sees the hold (topic traffic/hold) and pauses its tour instead of failing the stop.
  * When the aisle is free, the waiting robot gets it and goes on: serve_tour re-sends its goal;
    a dashboard command is re-sent here.

Everything runs in the dashboard, which sees both robots (they are in different ROS domains, so
they cannot coordinate themselves).
"""
import collections
import math
import threading
import time

TICK = 0.25
AHEAD = 1.0           # m of path checked for "goes into the aisle"
ENTRY = 0.25          # m west of the aisle, on the centre line, that already counts as in it (T1/T4 stop)
CENTRE = 0.15         # half-width of that entry band (the gates are further out)
GATE_TIMEOUT = 60.0
RELEASE = 1.0         # s out of the aisle (and not going back in) before it is given up


class Traffic:
    def __init__(self, fleet):
        self.fleet = fleet
        info = fleet.map['info'] if fleet.map else {}
        self.aisle = (info.get('lanes') or {}).get('aisle')
        self.gates = info.get('gates') or {}
        self.poses = info.get('poses', {})
        self.enabled = bool(self.aisle and self.gates)
        self.owner = None                   # robot node that has the aisle
        self.events = collections.deque(maxlen=40)
        self.lock = threading.Lock()
        threading.Thread(target=self.loop, daemon=True, name='traffic').start()

    # ------------------------------------------------------------------ public
    def set_enabled(self, on):
        if on and not (self.aisle and self.gates):
            raise RuntimeError('poses.yaml 에 lanes.aisle / gates 가 없습니다 (generate 다시 실행)')
        with self.lock:
            self.enabled = bool(on)
            if not on:                       # let everybody go
                for n in self.fleet.nodes.values():
                    if self.waiting(n):
                        self.grant(n, note=False)
                    n.traffic = None
                self.owner = None
        self.event('교통 정리 켬' if on else '교통 정리 끔')
        return self.enabled

    def state(self):
        return {'enabled': self.enabled, 'available': bool(self.aisle and self.gates),
                'owner': self.owner.robot['id'] if self.owner else None,
                'waiting': [n.robot['id'] for n in self.fleet.nodes.values() if self.waiting(n)],
                'events': list(self.events)}

    def busy(self, node):
        return self.waiting(node)

    # ------------------------------------------------------------------ geometry
    def inside(self, x, y):
        """In the aisle, or in the band just west of it on the centre line (a robot serving T1/T4
        stands there with its body in the aisle)."""
        x0, y0, x1, y1 = self.aisle
        return (x0 <= x <= x1 and y0 <= y <= y1) or (x0 - ENTRY <= x <= x0 and abs(y - (y0 + y1) / 2) <= CENTRE)

    def in_aisle(self, pose):
        return pose is not None and self.inside(pose[0], pose[1])

    def path_enters(self, pts):
        return any(self.inside(x, y) for x, y in pts[1:])

    def gate_of(self, node):
        w = node.robot.get('waiting', '')
        name = 'gate_' + w.rsplit('_', 1)[-1] if w.startswith('waiting_') else None
        return name if name in self.gates else next(iter(self.gates), None)

    # ------------------------------------------------------------------ robots
    def touring(self, node):
        fleet = getattr(self, 'fleet', None)
        return bool(fleet and fleet.procs.running(node.robot['id'], 'serve_tour'))

    def plan_of(self, node, pose, ahead=None):
        """Nav2 plan + the rest of the serve tour (serve_tour sends one stop at a time)."""
        return node.remaining_plan(pose, ahead, route=self.touring(node))

    def active(self, node):
        """Driving, or on a tour between two goals."""
        return node.nav['state'] == 'navigating' or (self.touring(node) and bool(getattr(node, 'route', None)))

    def wants(self, node, pose):
        return pose is not None and self.active(node) and self.path_enters(self.plan_of(node, pose, AHEAD))

    @staticmethod
    def waiting(node):
        return bool(node.traffic and node.traffic.get('role') == 'gate')

    def distance_to_entry(self, pose):
        x0, y0, _, y1 = self.aisle
        return math.hypot(pose[0] - x0, pose[1] - (y0 + y1) / 2)

    # ------------------------------------------------------------------ loop
    def event(self, text, nodes=(), level='info'):
        self.events.append({'t': time.strftime('%H:%M:%S'), 'text': text, 'level': level})
        for n in nodes:
            n.note('교통: ' + text, level)

    def loop(self):
        while True:
            time.sleep(TICK)
            try:
                with self.lock:
                    if self.enabled:
                        self.tick()
            except Exception as error:       # keep the manager alive; show what went wrong
                self.event(f'오류: {error}', level='warn')
                time.sleep(2.0)

    def tick(self):
        nodes = list(self.fleet.nodes.values())
        poses = {n.robot['id']: n.map_pose() for n in nodes}
        # 1. the owner gives the aisle back once it is out and not going back in
        o = self.owner
        if o is not None:
            p = poses[o.robot['id']]
            if self.in_aisle(p) or self.wants(o, p):
                o.traffic.pop('_out', None)
            elif time.time() - o.traffic.setdefault('_out', time.time()) >= RELEASE:
                self.event(f'{o.robot["name"]} 통로에서 나옴', (o,))
                o.traffic = None
                self.owner = None
        # 2. a free aisle goes first to the robot waiting at its gate
        if self.owner is None:
            queue = sorted((n for n in nodes if self.waiting(n)), key=lambda n: n.traffic['since'])
            if queue:
                self.grant(queue[0])
        # 3. otherwise to a robot inside it or on its way in (the one nearest the entrance first)
        if self.owner is None:
            inside = [n for n in nodes if self.in_aisle(poses[n.robot['id']])]
            coming = [n for n in nodes if self.wants(n, poses[n.robot['id']])]
            first = inside or sorted(coming, key=lambda n: self.distance_to_entry(poses[n.robot['id']]))
            if first:
                self.owner = first[0]
                self.owner.traffic = {'role': 'owner', 'since': time.time()}
                self.event(f'{self.owner.robot["name"]} 통로 들어감', (self.owner,))
                if len(inside) > 1:
                    self.event('두 로봇이 모두 통로 안에 있음 — 한 대를 밖으로 보내세요', inside, 'warn')
        # 4. anyone else heading in waits at its gate
        for n in nodes:
            if n is self.owner or self.waiting(n):
                continue
            p = poses[n.robot['id']]
            if self.owner is not None and self.wants(n, p) and not self.in_aisle(p):
                self.send_to_gate(n)
        # 5. waiting robots: note arrival at the gate
        for n in nodes:
            t = n.traffic
            if self.waiting(n) and t['phase'] == 'to_gate':
                done = n.nav['state'] in ('succeeded', 'aborted', 'canceled') and time.time() - t['since'] > 1.5
                if done or time.time() - t['since'] > GATE_TIMEOUT:
                    t['phase'] = 'at_gate'
                    ok = n.nav['state'] == 'succeeded'
                    self.event(f'{n.robot["name"]} 입구 대기 자리에서 기다림' if ok else
                               f'{n.robot["name"]}: 입구 대기 자리에 못 감 (Nav2 {n.nav["state"]}) — 그 자리에서 기다림',
                               (n,), 'info' if ok else 'warn')

    # ------------------------------------------------------------------ actions
    def send_to_gate(self, node):
        gate = self.gate_of(node)
        node.traffic = {'role': 'gate', 'gate': gate, 'phase': 'to_gate', 'since': time.time(),
                        'with': self.owner.robot['name'],
                        '_resume': {'target': node.nav_target, 'label': node.nav.get('target_label'),
                                    'goal': node.nav.get('goal')}}
        self.event(f'{self.owner.robot["name"]}이(가) 통로 사용 중 → {node.robot["name"]}은(는) 입구({gate})에서 대기',
                   (node, self.owner))
        node.set_hold(f'gate:{gate}')
        time.sleep(0.3)                  # serve_tour sees the hold before its goal is cancelled
        node.cancel_all_goals()
        time.sleep(0.3)
        p = self.poses[gate]
        try:
            node.go_to(gate, (p['x'], p['y'], p['yaw']), f'입구 대기 {gate.rsplit("_", 1)[-1]}')
        except Exception as error:
            node.traffic['phase'] = 'at_gate'
            self.event(f'{node.robot["name"]}: 입구 대기 자리로 못 보냄 ({error}) — 그 자리에서 기다림', (node,), 'warn')

    def grant(self, node, note=True):
        """Give the aisle to a waiting robot (note=False: just let it go) and let it go on."""
        t = node.traffic or {}
        r = t.get('_resume') or {}
        if note:
            self.owner = node
            self.event(f'통로 비었음 → {node.robot["name"]} 들어감 ({time.time() - t.get("since", time.time()):.0f} s 기다림)',
                       (node,))
        node.traffic = {'role': 'owner', 'since': time.time()} if note else None
        node.set_hold('')
        if self.touring(node) or not r.get('goal'):
            return                           # serve_tour sends its goal again by itself
        try:
            node.go_to(r['target'] or 'goal', r['goal'], r.get('label') or '이전 목표')
        except Exception as error:
            self.event(f'{node.robot["name"]}: 이어 가기 실패 ({error})', (node,), 'warn')
