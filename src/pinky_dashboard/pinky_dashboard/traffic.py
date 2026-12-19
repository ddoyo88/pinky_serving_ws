"""교통 정리: when the two robots are about to meet head-on, one gives way in a corner pocket.

The aisles (about 313 mm) and the east passage hold one robot (turning circle 430 mm), so two robots that
meet there cannot pass. The manager compares the robots' Nav2 plans (the next AHEAD metres): if each plan
runs into the other robot (head-on), or they come within CONFLICT_D of each other ahead of both robots in
opposite or crossing directions, it starts a give-way episode:

Where they would meet decides what happens:

  In a one-robot section (poses.yaml `lanes`: the aisles and the east passage) — their plans run along
  each other there in opposite directions:
  1. The robot further inside — nearer the give-way pocket by the east wall (poses.yaml `yield`) — gives way:
     its goal is cancelled and it drives into that pocket (Nav2, forwards). serve_tour sees the hold
     (topic traffic/hold) and pauses its tour instead of failing the stop.
  2. The other robot, if it is near that pocket's entry, waits in place until the first one is in.
  3. When the other robot is clear of the path the first one was about to take (its next CLEAR_PATH
     metres, and the pocket entry), the first one backs out to the corner (Nav2 BackUp) and resumes:
     serve_tour re-sends its goal; a dashboard command is re-sent here.

  In the open west side (pickup zones, aisle mouths): there is room to pass, so the robot
  further from the meeting point just stops where it is until the other has gone by.

One-way loop (poses.yaml `oneway`, 6-table cafe 2026-12-19): there is one lane and nobody meets head-on, so
none of the above. Each robot's position is projected onto the loop (distance s along it); a robot whose
next robot ahead on the loop is closer than FOLLOW_HOLD is held ('wait') until the gap is FOLLOW_GO again.
The robot ahead is never held for the one behind, so two robots on the loop cannot block each other.

Everything runs in the dashboard, which sees both robots (they are in different
ROS domains, so they cannot coordinate themselves).
"""
import collections
import math
import threading
import time

import numpy as np

TICK = 0.25
NEAR = 2.5            # m: robots further apart are not checked
AHEAD = 2.0           # m of each plan compared
CONFLICT_D = 0.30     # m: plans closer than this... (1370×960 cafe: the two aisle lines are 0.405 apart
                      # with nothing between them east of T2 — 0.40 made two robots side by side a 'crossing')
OPPOSED = 0.5         # ...with direction cosine below this (head-on / crossing at > 60°; above = following).
                      # 0.5: paths from the two pickup zones (both on the west wall) to opposite aisles cross at a shallow angle
PAUSE_R = 1.2         # m: the other robot waits while the first drives in, if this close to the entry
CLEAR_D = 0.40        # m: clear = this far from the yielder's path and the pocket entry
CLEAR_PATH = 1.2      # m of the yielder's path checked (its far end may be near a pickup zone)
AHEAD_MIN = 0.15      # m: a crossing counts only if it is at least this far ahead on both plans
WAIT_GAP = 0.35       # m: a meeting neither robot can give way at yet (no pocket) is left until they are this close
MEET_AHEAD = 1.0      # m: ...and at most this far (further = not yet: each robot may still serve a table first)
CLEAR_AHEAD = 1.0     # m of the passing robot's plan that must be clear too
POCKET_TIMEOUT = 90.0
CLEAR_TIMEOUT = 180.0
AWAY = 0.05           # m: the passer has turned off / moved this much further away from the yielder (and is not
                      # heading back) = the yielder goes too, following at a distance (no waiting for a clear path:
                      # the collision monitor keeps the gap)
AWAY_SAFE = 0.25      # m: ...but only if the two are at least this far apart (real footprint 0.195 × 0.11 m)
THROUGH = 0.20        # m: a route this close to a robot's position runs through it (footprint 0.195 m long)
KIND_LABEL = {'head-on': '정면', 'crossing': '교차', 'standing': '서 있는 로봇'}
NEAR_POCKET = 0.12    # m: the paused robot goes on once the yielder is this close to the pocket pose
COOLDOWN = 6.0
FOLLOW_HOLD = 0.36    # m along the loop, centre to centre (robot 0.195 long): closer = the robot behind waits
FOLLOW_GO = 0.44      # m: ...and goes again from this gap (hysteresis: no stop-go every tick)
PARKED_HOLD = 0.20    # m: ...but behind a robot parked in the pickup zone only this: the waiting zone is 0.235 m behind it
OFF_LOOP = 0.15       # m: a robot further than this from the loop is not on it (not followed / not held)


def _arc(pts):
    """Distance along a polyline to each of its points."""
    if len(pts) < 2:
        return np.zeros(len(pts))
    return np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))))


def _direction(pts, i):
    a, b = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
    v = b - a
    n = np.linalg.norm(v)
    return v / n if n > 1e-6 else None


class Traffic:
    def __init__(self, fleet):
        self.fleet = fleet
        info = fleet.map['info'] if fleet.map else {}
        self.spots = info.get('yield', {})
        self.poses = info.get('poses', {})
        self.lanes = info.get('lanes', {})
        self.exits = info.get('exits', {})
        ow = info.get('oneway') or None
        self.oneway = None
        if ow and ow.get('path'):
            P = np.array(ow['path'], float)
            S = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))))
            self.oneway = {'P': P, 'S': S, 'L': float(ow.get('length') or S[-1])}
        self.enabled = bool(self.spots or self.oneway)
        self.episode = None
        self.cool_until = 0.0
        self.events = collections.deque(maxlen=40)
        self.lock = threading.Lock()
        threading.Thread(target=self.loop, daemon=True, name='traffic').start()

    # ------------------------------------------------------------------ public
    def set_enabled(self, on):
        if on and not self.spots and not self.oneway:
            raise RuntimeError('poses.yaml 에 yield(양보 자리)가 없습니다 (generate 다시 실행)')
        self.enabled = bool(on)
        self.event('교통 정리 켬' if on else '교통 정리 끔 (진행 중인 양보는 끝까지 함)')
        return self.enabled

    def state(self):
        e = self.episode
        return {'enabled': self.enabled, 'available': bool(self.spots or self.oneway),
                'mode': 'oneway' if self.oneway else 'pockets',
                'episode': e and {'yield': e['y'].robot['id'], 'pass': e['x'].robot['id'], 'mode': e['mode'],
                                  'spot': e['spot'], 'since': e['start']},
                'events': list(self.events)}

    def busy(self, node):
        return bool(node.traffic and node.traffic.get('role') in ('yield', 'pause'))

    # ------------------------------------------------------------------ internals
    def event(self, text, nodes=(), level='info'):
        self.events.append({'t': time.strftime('%H:%M:%S'), 'text': text, 'level': level})
        for n in nodes:
            n.note('교통: ' + text, level)

    def loop(self):
        while True:
            time.sleep(TICK)
            try:
                with self.lock:
                    self.tick()
            except Exception as error:       # keep the manager alive; show what went wrong
                self.event(f'오류: {error}', level='warn')
                time.sleep(2.0)

    def tick(self):
        free = getattr(self.fleet, 'free_pickup', None)
        if free:
            for n in self.fleet.nodes.values():
                n.set_pickup_free(free(n))
        nodes = list(self.fleet.nodes.values())
        if self.oneway:
            self.follow_tick(nodes)
            return
        e = self.episode
        if e and e['mode'] == 'wait' and self.enabled:    # the one it waited for is leaving now, same aisle
            pair = self.stack_pair(e['y'], e['x']) or self.stack_pair(e['x'], e['y'])
            if pair:
                for n in (e['y'], e['x']):
                    n.traffic = None      # holds are replaced by begin_stack (no '' in between: it would let go)
                self.episode = None
                self.begin_stack(*pair)
                return
        if self.episode:
            self.advance()
            return
        if not self.enabled or time.time() < self.cool_until:
            return
        for i, a in enumerate(nodes):
            for b in nodes[i + 1:]:
                pair = self.stack_pair(a, b) or self.stack_pair(b, a)
                if pair:
                    self.begin_stack(*pair)
                    return
                hit = self.conflict(a, b)
                if hit and self.begin(a, b, hit):
                    return

    # ------------------------------------------------------------------ one-way loop
    def loop_s(self, node):
        """distance along the one-way loop of the robot's position (None = not on the loop)"""
        p = node.map_pose()
        if not p:
            return None
        P = self.oneway['P']
        d = np.linalg.norm(P[:, :2] - np.array(p[:2]), axis=1)
        if len(p) > 2:            # the two aisles / the two vertical bits are far apart; heading only breaks ties
            dy = np.abs(np.arctan2(np.sin(P[:, 2] - p[2]), np.cos(P[:, 2] - p[2])))
            d = d + np.where(dy > 1.2, 0.3, 0.0)
        k = int(d.argmin())
        return float(self.oneway['S'][k]) if d[k] < OFF_LOOP else None

    def parked(self, node):
        """standing in the pickup zone (its pose)"""
        p, q = node.map_pose(), self.poses.get('pickup_1') if getattr(self, 'poses', None) else None
        return bool(p and q and math.hypot(p[0] - q['x'], p[1] - q['y']) < 0.06)

    def follow_tick(self, nodes):
        L = self.oneway['L']
        s = {n.robot['id']: self.loop_s(n) for n in nodes}
        now = time.time()
        for n in nodes:
            me = s[n.robot['id']]
            held = bool(n.traffic and n.traffic.get('mode') == 'follow')
            ahead = sorted(((so - me) % L, o) for o in nodes if o is not n
                           for so in [s[o.robot['id']]] if so is not None and me is not None
                           and (so - me) % L > 0.01)
            gap, other = ahead[0] if ahead else (math.inf, None)
            limit, go = FOLLOW_HOLD, FOLLOW_GO
            if other is not None and self.parked(other):
                limit, go = PARKED_HOLD, PARKED_HOLD + 0.02
            if held and (not self.enabled or me is None or gap > go):
                with_ = n.traffic.get('with')
                self.resume(n)
                n.traffic = None
                self.event(f'{n.robot["name"]} 다시 출발 ({with_} 와 간격 {gap:.2f} m)' if gap < math.inf
                           else f'{n.robot["name"]} 다시 출발', (n,))
            elif not held and self.enabled and gap < limit:
                n.traffic = {'role': 'pause', 'mode': 'follow', 'with': other.robot['name'], 'since': now,
                             '_resume': self.saved_goal(n)}
                self.event(f'{n.robot["name"]}: 앞의 {other.robot["name"]}와 루프 간격 {gap:.2f} m → 기다림', (n,))
                self.hold(n, 'wait')

    def touring(self, node):
        fleet = getattr(self, 'fleet', None)
        return bool(fleet and fleet.procs.running(node.robot['id'], 'serve_tour'))

    def plan_of(self, node, pose, ahead=None):
        """Nav2 plan + the rest of the serve tour (serve_tour sends one corner at a time)."""
        return node.remaining_plan(pose, ahead, route=self.touring(node))

    def active(self, node):
        """Driving, or on a tour between two goals (e.g. just served a table, next goal coming)."""
        return node.nav['state'] == 'navigating' or (self.touring(node) and bool(getattr(node, 'route', None)))

    def standing(self, node):
        """Stopped for now but will drive on: 서빙 운영 waiting at a table for the drink to be taken (or for a
        pickup zone). It is an obstacle in its aisle, unlike a robot parked in a pickup zone for good."""
        st = (getattr(node, 'service', None) or {}).get('state')
        return bool(self.touring(node) and st and st not in ('idle', 'failed') and not self.active(node))

    def blocked_by(self, a, b):
        """a drives into b, which stands still (at a table): a gives way, b stays."""
        pa, pb = a.map_pose(), b.map_pose()
        if not (pa and pb) or not self.active(a) or not self.standing(b):
            return None
        gap = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
        if gap > NEAR:
            return None
        A = np.array(self.plan_of(a, pa, AHEAD))
        if len(A) < 2:
            return None
        near = np.linalg.norm(A[1:] - np.array(pb[:2]), axis=1)
        k = int(near.argmin())
        if near[k] >= CONFLICT_D or near[k] >= gap - 0.1:
            return None
        return {'kind': 'standing', 'at': (float(A[k + 1][0]), float(A[k + 1][1])), 'lane': self.lane_at(pb)}

    def still(self, node):
        """Has a route but has not set off yet (e.g. the drink was just taken, the exit starts in a moment)."""
        v, w = getattr(node, 'odom_twist', (0.0, 0.0))
        return self.active(node) and node.nav['state'] != 'navigating' and abs(v) < 0.01 and abs(w) < 0.05

    def passes(self, node, pose):
        """Its route runs (almost) through that position: it cannot go before the robot there has left."""
        p = node.map_pose()
        P = np.array(self.plan_of(node, p, AHEAD) or [])
        return len(P) > 1 and float(np.min(np.linalg.norm(P[1:] - np.array(pose[:2]), axis=1))) < THROUGH

    def stack_pair(self, w, e):
        """Both about to leave a table, each in the other's way (at the tables at the east end, a U-turn passes
        the robot standing at the other table by ~2 cm, and in one aisle the deeper one backs through the other):
        neither can simply go first, see begin_stack. Returns (w, e) or None: w backs out first and waits, e takes
        the outer lane into its pocket. In one aisle e is the deeper (further east) one."""
        pw, pe = w.map_pose(), e.map_pose()
        if not (pw and pe) or not (self.still(w) and self.still(e)):
            return None
        lw, le = self.lane_at(pw), self.lane_at(pe)
        if not lw or not le or 'passage' in (lw, le):
            return None
        if lw == le and pe[0] < pw[0]:
            return None               # same aisle: the deeper one has to be e
        if not getattr(e, 'route_pocket', '') or not self.backs_outer(pe):
            return None

        def near(node, p, other):
            P = np.array(self.plan_of(node, p, AHEAD) or [])
            return len(P) > 1 and float(np.min(np.linalg.norm(P[1:] - np.array(other[:2]), axis=1))) < CONFLICT_D
        if not (near(w, pw, pe) and near(e, pe, pw)):
            return None
        return w, e

    def backs_outer(self, pose):
        """At a serving stop whose exit can take the outer lane after a short back-up (T4 / T5, the deep ones)."""
        for stop, ex in (getattr(self, 'exits', None) or {}).items():
            p = self.poses.get(stop)
            if p and (ex.get('back_outer') or 0) > 0 and math.hypot(pose[0] - p['x'], pose[1] - p['y']) < 0.10:
                return True
        return False

    def begin_stack(self, w, e):
        """Same-aisle exit: (1) w backs its usual way out and waits ('backwait'), (2) then e backs the short way
        and takes the outer lane into its pocket, (3) w does its U-turn, (4) e comes out once w is away."""
        now = time.time()
        spot = e.route_pocket
        table = self.spots.get(spot, {}).get('table')
        w.traffic = {'role': 'pause', 'with': e.robot['name'], 'since': now, '_resume': self.saved_goal(w)}
        e.traffic = {'role': 'yield', 'mode': 'pocket', 'phase': 'after_back', 'spot': spot, 'table': table,
                     'with': w.robot['name'], 'since': now, '_path': self.plan_of(e, e.map_pose()),
                     '_resume': self.saved_goal(e), 'self_drive': True, '_w0': w.map_pose()[0], '_moved': False}
        self.episode = {'y': e, 'x': w, 'mode': 'stack', 'spot': spot, 'start': now}
        self.event(f'{w.robot["name"]} · {e.robot["name"]} 같은 통로에서 같이 나감 → {w.robot["name"]} 먼저 뒤로 빠짐, '
                   f'{e.robot["name"]}은(는) 바깥 길로 양보 자리({table})에 들어갔다가 따라 나감', (w, e))
        w.set_hold('backwait')
        e.set_hold('wait')
        return True

    def start_order(self, a, b):
        """Two robots about to set off whose routes overlap (both drinks taken at once in the same aisle):
        the one whose route runs through the other's spot waits, the other goes first. E.g. T1 · T4 in the upper
        aisle: T4 backs out through T1's spot, T1's U-turn passes T4 -> T1 goes, T4 waits."""
        pa, pb = a.map_pose(), b.map_pose()
        if not (pa and pb) or not (self.still(a) and self.still(b)):
            return None                   # one already under way: the usual head-on / crossing rules
        for m, other, po in ((a, b, pb), (b, a, pa)):
            if self.passes(m, po) and not self.passes(other, m.map_pose()):
                return {'kind': 'standing', 'at': (po[0], po[1]), 'lane': self.lane_at(po), 'b_moves': m is b}
        return None

    def conflict(self, a, b):
        hit = self.start_order(a, b)
        if hit:
            return hit
        hit = self.blocked_by(a, b)
        if hit:
            return hit
        hit = self.blocked_by(b, a)
        if hit:
            hit['b_moves'] = True
            return hit
        pa, pb = a.map_pose(), b.map_pose()
        if not (pa and pb) or not self.active(a) or not self.active(b):
            return None
        if math.hypot(pa[0] - pb[0], pa[1] - pb[1]) > NEAR:
            return None
        A, B = np.array(self.plan_of(a, pa, AHEAD)), np.array(self.plan_of(b, pb, AHEAD))
        if len(A) < 2 or len(B) < 2:
            return None
        # head-on: each plan runs into the other robot (gets closer to it than the robot is now)
        gap = math.hypot(pa[0] - pb[0], pa[1] - pb[1])

        def runs_into(P, other):
            near = float(np.min(np.linalg.norm(P[1:] - np.array(other[:2]), axis=1)))
            return near < CONFLICT_D and near < gap - 0.1
        if runs_into(A, pb) and runs_into(B, pa):
            return {'kind': 'head-on', 'at': ((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2),
                    'lane': self.opposed_lane(A, B)}
        # crossing / merging ahead of both (not where they are now: a robot driving away is no conflict)
        d = np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2)
        ra, rb = _arc(A)[:, None], _arc(B)[None, :]
        d[(ra < AHEAD_MIN) | (rb < AHEAD_MIN) | (ra > MEET_AHEAD) | (rb > MEET_AHEAD)] = np.inf
        i, j = np.unravel_index(int(d.argmin()), d.shape)
        if d[i, j] > CONFLICT_D:
            return None
        da, db = _direction(A, i), _direction(B, j)
        if da is None or db is None or float(da @ db) > OPPOSED:     # same way = following, not a conflict
            return None
        return {'kind': 'crossing', 'at': (float(A[i][0]), float(A[i][1])), 'lane': self.opposed_lane(A, B)}

    def opposed_lane(self, A, B):
        """The lane where the two plans run along each other in opposite directions (they would meet
        there, wherever their single closest points are), or None."""
        if not getattr(self, 'lanes', None):
            return None
        d = np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2)
        for i, j in zip(*np.nonzero(d < CONFLICT_D)):
            lane = self.lane_at(A[i])
            if not lane:
                continue
            da, db = _direction(A, i), _direction(B, j)
            if da is not None and db is not None and float(da @ db) < -0.5:
                return lane
        return None

    def lane_at(self, pt):
        for name, (x0, y0, x1, y1) in self.lanes.items():
            if x0 <= pt[0] <= x1 and y0 <= pt[1] <= y1:
                return name
        return None

    def choose(self, pa, pb, at, lane=None, ea=None, eb=None):
        """Who gives way, and where. Returns (a gives way?, pocket name or None, lane name or None).
        ea / eb: the pocket each robot can take now (serve_tour on a U-turn exit: its pocket, '' = none);
        None = not known (any pocket, the nearest)."""
        lane = lane or self.lane_at(at)
        if lane and (ea is not None or eb is not None):
            ca = self.spot_dist(pa, ea) if ea else None if ea is not None else self.nearest_spot(pa)
            cb = self.spot_dist(pb, eb) if eb else None if eb is not None else self.nearest_spot(pb)
            if ca and (not cb or ca[1] <= cb[1]):
                return True, ca[0], lane
            if cb:
                return False, cb[0], lane
            lane = None               # neither can reach a pocket: one waits where it is
        if lane:                      # one-robot section: the robot nearer a corner pocket goes in there
            sa, sb = self.nearest_spot(pa), self.nearest_spot(pb)
            return (True, sa[0], lane) if sa[1] <= sb[1] else (False, sb[0], lane)
        # open side: the robot further from the meeting point stops, the other goes on
        da, db = math.hypot(pa[0] - at[0], pa[1] - at[1]), math.hypot(pb[0] - at[0], pb[1] - at[1])
        return da >= db, None, None

    def spot_dist(self, pose, name):
        s = self.spots.get(name)
        return (name, math.hypot(pose[0] - s['entry'][0], pose[1] - s['entry'][1])) if s else None

    def nearest_spot(self, pose):
        best = None
        for name, s in self.spots.items():
            d = math.hypot(pose[0] - s['entry'][0], pose[1] - s['entry'][1])
            if best is None or d < best[1]:
                best = (name, d)
        return best

    @staticmethod
    def saved_goal(node):
        return {'target': node.nav_target, 'label': node.nav.get('target_label'), 'goal': node.nav.get('goal')}

    def hold(self, node, value):
        node.set_hold(value)
        time.sleep(0.3)               # serve_tour sees the hold before its goal is cancelled
        node.cancel_all_goals()

    def can_pocket(self, node):
        """serve_tour tells which pocket it can still take; None for a robot not on a tour (any pocket)"""
        return getattr(node, 'route_pocket', '') if self.touring(node) else None

    def begin(self, a, b, hit):
        ea, eb = self.can_pocket(a), self.can_pocket(b)
        pa, pb = a.map_pose(), b.map_pose()
        if hit['kind'] == 'standing':      # the moving one gives way: its pocket, or it waits where it is
            a_yields = not hit.get('b_moves')
            mover, e = (a, ea) if a_yields else (b, eb)
            spot = e if e else self.nearest_spot(mover.map_pose())[0] if e is None and hit.get('lane') else None
            if abs(getattr(mover, 'odom_twist', (0.0, 0.0))[0]) < 0.01:
                spot = None           # not off yet (about to back out of a table): it just waits where it is
            lane = hit.get('lane')
        else:
            a_yields, spot, lane = self.choose(pa, pb, hit['at'], hit.get('lane'), ea, eb)
        if (hit['kind'] != 'standing' and not spot and ea == '' and eb == '' and hit.get('lane')
                and math.hypot(pa[0] - pb[0], pa[1] - pb[1]) > WAIT_GAP):
            return False          # both still on the way to a table: decide at the U-turn, where one can give way
        y, x = (a, b) if a_yields else (b, a)
        mode = 'pocket' if spot else 'wait'
        ypose = y.map_pose()
        path = self.plan_of(y, ypose)
        now = time.time()
        table = self.spots[spot]['table'] if spot else None
        y.traffic = {'role': 'yield', 'mode': mode, 'phase': 'to_pocket' if spot else 'waiting',
                     'spot': spot, 'table': table, 'with': x.robot['name'], 'since': now,
                     '_path': path, '_resume': self.saved_goal(y)}
        self.episode = {'y': y, 'x': x, 'mode': mode, 'spot': spot, 'start': now}
        where = {'aisle_lo': '아래 통로', 'aisle_hi': '위 통로', 'passage': '오른쪽 세로 통로'}.get(lane, '열린 곳')
        where += f' ({hit["at"][0]:.2f}, {hit["at"][1]:.2f}, {KIND_LABEL.get(hit["kind"], hit["kind"])})'
        if spot:
            self.event(f'{y.robot["name"]} ↔ {x.robot["name"]} {where}에서 마주침 → {y.robot["name"]}이(가) 양보 자리({table})로 양보',
                       (y, x))
        else:
            self.event(f'{y.robot["name"]} ↔ {x.robot["name"]} {where}에서 길이 겹침 → {y.robot["name"]}이(가) 그 자리에서 기다림',
                       (y, x))
        self.hold(y, f'yield:{spot}' if spot else 'wait')
        if spot:
            entry = self.spots[spot]['entry']
            px = x.map_pose()
            if px and hit['kind'] != 'standing' and math.hypot(px[0] - entry[0], px[1] - entry[1]) < PAUSE_R:
                x.traffic = {'role': 'pause', 'with': y.robot['name'], 'since': now, '_resume': self.saved_goal(x)}
                self.hold(x, 'wait')
            else:
                x.traffic = {'role': 'pass', 'with': y.robot['name'], 'since': now}
            p = self.poses[spot]
            if self.touring(y):       # serve_tour drives the outer lane into the pocket itself
                y.traffic['self_drive'] = True
                return True
            time.sleep(0.3)
            try:
                y.go_to(spot, (p['x'], p['y'], p['yaw']), f'양보 ({table} 옆)')
            except Exception as error:
                self.event(f'{y.robot["name"]}: 양보 자리로 못 보냄 ({error}) — 그 자리에서 기다림', (y,), 'warn')
                y.traffic.update(phase='waiting', mode='wait')
                self.episode['mode'] = 'wait'
                self.release(x)
        else:
            x.traffic = {'role': 'pass', 'with': y.robot['name'], 'since': now}
        return True

    def resume(self, node):
        """Let a held robot go on: serve_tour re-sends its own goal; a dashboard command is re-sent here."""
        t = node.traffic or {}
        node.set_hold('')
        r = t.get('_resume') or {}
        tour = self.fleet.procs.running(node.robot['id'], 'serve_tour')
        if tour or not r.get('goal'):
            return
        try:
            node.go_to(r['target'] or 'goal', r['goal'], r.get('label') or '이전 목표')
        except Exception as error:
            self.event(f'{node.robot["name"]}: 이어 가기 실패 ({error})', (node,), 'warn')

    def release(self, x):
        if x.traffic and x.traffic.get('role') == 'pause':
            self.resume(x)
            x.traffic = {'role': 'pass', 'with': x.traffic['with'], 'since': x.traffic['since']}
            self.event(f'{x.robot["name"]} 다시 출발', (x,))

    def clear(self, y, x):
        t = y.traffic
        if t.get('self_drive'):       # in the pocket: where it drives on from there (serve_tour's route)
            path = np.array(self.plan_of(y, y.map_pose(), CLEAR_PATH) or [])
        else:
            path = np.array(t['_path'] or [])
        if len(path) > 1:
            path = path[_arc(path) <= CLEAR_PATH]
        pts = [tuple(p) for p in path]
        if t.get('spot') and not t.get('self_drive'):
            pts.insert(0, tuple(self.spots[t['spot']]['entry']))
        if not pts:
            return True
        P = np.array(pts)
        px = x.map_pose()
        if px is None:
            return True
        if not self.active(x) and not self.standing(x):
            return True               # parked for good (tour over, e.g. in a pickup zone): waiting gains nothing
        if self.moving_away(y, x):
            return True
        if np.min(np.linalg.norm(P - np.array(px[:2]), axis=1)) < CLEAR_D:
            return False
        if self.active(x):
            ahead = np.array(self.plan_of(x, px, CLEAR_AHEAD))
            if len(ahead) and np.min(np.linalg.norm(P[:, None, :] - ahead[None, :, :], axis=2)) < CLEAR_D:
                return False
        return True

    def moving_away(self, y, x):
        """The passer has gone by: AWAY further from the yielder than at its closest, and its next 0.5 m of plan
        does not come back towards it. Then the yielder moves too, instead of waiting for the whole path to clear."""
        py, px = y.map_pose(), x.map_pose()
        if py is None or px is None:
            return False
        t = y.traffic
        d = math.hypot(px[0] - py[0], px[1] - py[1])
        t['_dmin'] = min(t.get('_dmin', d), d)
        if d < AWAY_SAFE or d < t['_dmin'] + AWAY:
            return False
        if getattr(x, 'odom_twist', (0.0, 0.0))[0] < -0.005:
            return False              # backing out (e.g. from a table before its U-turn): it comes back
        ahead = self.plan_of(x, px, CLEAR_AHEAD) or []
        if any(math.hypot(q[0] - py[0], q[1] - py[1]) < d - 0.02 for q in ahead):
            return False              # its next metre comes back towards the yielder
        if not t.get('_away_said'):
            t['_away_said'] = True
            self.event(f'{x.robot["name"]}이(가) {AWAY * 1000:.0f} mm 넘게 멀어짐 → {y.robot["name"]}도 출발', (y,))
        return True

    def advance(self):
        e = self.episode
        y, x = e['y'], e['x']
        t = y.traffic
        elapsed = time.time() - t['since']
        if t['phase'] == 'after_back':                    # stack: e goes once w has backed out of its way
            pw = x.map_pose()
            v = abs(getattr(x, 'odom_twist', (0.0, 0.0))[0])
            if pw and pw[0] <= t['_w0'] - 0.10:
                t['_moved'] = True
            if (t['_moved'] and v < 0.005) or elapsed > 25.0:
                t['phase'] = 'to_pocket'
                t['since'] = time.time()
                y.set_hold(f"yield:{t['spot']}")
                self.event(f'{x.robot["name"]} 뒤로 빠짐 → {y.robot["name"]} 바깥 길로', (y,))
            return
        if t['phase'] == 'to_pocket':
            state = y.nav['state']
            arrived = state == 'succeeded' and y.nav_target == t['spot']
            failed = state in ('aborted', 'canceled') and elapsed > 2.0
            if t.get('self_drive'):
                p, me = self.poses[t['spot']], y.map_pose()
                arrived = bool(me) and math.hypot(me[0] - p['x'], me[1] - p['y']) < 0.08 and abs(getattr(y, 'odom_twist', (0, 0))[0]) < 0.01
                failed = not self.touring(y)
            me, p = y.map_pose(), self.poses[t['spot']]
            if (x.traffic or {}).get('role') == 'pause' and me and math.hypot(me[0] - p['x'], me[1] - p['y']) < NEAR_POCKET:
                self.release(x)       # nearly in: the paused one goes on while the yielder finishes parking
            if arrived or failed or elapsed > POCKET_TIMEOUT:
                t['phase'] = 'parked'
                t['in_pocket'] = arrived
                if not arrived:
                    self.event(f'{y.robot["name"]}: 양보 자리에 못 들어감 (Nav2 {state}) — 그 자리에서 기다림', (y,), 'warn')
                else:
                    self.event(f'{y.robot["name"]} 양보 자리({t["table"]})에 들어감', (y,))
                self.release(x)
            return
        if t['phase'] in ('parked', 'waiting'):
            if self.clear(y, x) or elapsed > CLEAR_TIMEOUT:
                if elapsed > CLEAR_TIMEOUT:
                    self.event(f'{x.robot["name"]}이(가) {CLEAR_TIMEOUT:.0f} s 넘게 비켜 주지 않음 — 그래도 출발', (y,), 'warn')
                if t.get('in_pocket') and not t.get('self_drive'):
                    back = self.spots[t['spot']]['back']
                    fut = y.back_up(back)
                    if fut is None:
                        self.event(f'{y.robot["name"]}: 후진(BackUp) 못 함 — Nav2로 바로 이어 감', (y,), 'warn')
                        self.finish()
                    else:
                        t.update(phase='backing', _fut=fut, _back_start=time.time())
                        self.event(f'{y.robot["name"]} 양보 자리에서 {back:.2f} m 후진해 나옴', (y,))
                else:
                    self.finish()
            return
        if t['phase'] == 'backing':
            fut = t['_fut']
            if fut.done() or time.time() - t['_back_start'] > 30:
                ok = fut.done() and fut.result().status == 4      # GoalStatus.STATUS_SUCCEEDED
                if not ok:
                    self.event(f'{y.robot["name"]}: 후진이 끝까지 안 됨 — 그 자리에서 이어 감', (y,), 'warn')
                self.finish()

    def finish(self):
        e = self.episode
        y, x = e['y'], e['x']
        self.release(x)
        self.resume(y)
        took = time.time() - e['start']
        self.event(f'{y.robot["name"]} 다시 출발 — 양보 끝 ({took:.0f} s)', (y,))
        y.traffic = None
        x.traffic = None
        self.episode = None
        self.cool_until = time.time() + COOLDOWN
