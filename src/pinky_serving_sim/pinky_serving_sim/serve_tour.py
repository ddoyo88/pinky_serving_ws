#!/usr/bin/env python3
"""Drive a serving tour with Nav2 and report how close each stop is (layout check).

  ros2 run pinky_serving_sim serve_tour                      # from a pickup zone: Tn -> U-turn exit -> pickup, every table
  ros2 run pinky_serving_sim serve_tour --stops serve_T2 pickup   # pickup = the free pickup zone on the side it comes out on
  ros2 run pinky_serving_sim serve_tour --no-exit ...        # skip the loop exit after serving stops

Serving stops are reached by Nav2's shortest path (always entering the aisle heading +x). Afterwards the
robot leaves by a U-turn round the middle row's east end (config/poses.yaml `exits`): back straight up if
the stop is past the lead-in, then FollowPath (controller UTurn) along a half circle into the other aisle
(entering low leaves high and vice versa), then to that aisle's west end. The aisles are too narrow to spin
in with the tray, so there is no spinning in an aisle.

Traffic: while the dashboard holds this robot (topic traffic/hold: 'wait' or 'yield:<pocket>', see
pinky_dashboard/traffic.py) the tour stops where it is, and when the hold is released ('') it carries on
(a goal is sent again, a path from the point nearest the robot). 'yield:<pocket>' during a U-turn exit,
before the half circle: the robot takes the outer lane instead, stops in the pocket by the wall (its
middle), waits for the release and drives on — no reversing. Held time does not count against --timeout.
The rest of the tour (map points) and whether the robot can still take the pocket are published on
traffic/route (JSON {"pts": [...], "pocket": name or ""}, latched) for the dashboard.

Needs cafe_sim.launch.py running (nav:=true). Error is measured against /ground_truth
(the simulator's true pose), so AMCL drift shows up too. Exit code 1 if any stop fails.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

RETRY_S = 30.0         # free driving: stuck away from its pickup spot -> recovery and another try this often (s)
TABLES = ['T1', 'T2', 'T3', 'T4', 'T5', 'T6']
TURN_OUT = 0.20        # m east of a pickup pose: where a robot turns when it leaves / before it backs into a pickup zone.
                       # Further east (the aisle west end, x ~0.50) leaves ~0 mm to the middle chairs when spinning;
                       # here 54 mm, and the circle only sweeps that pickup zone itself (empty then).
DEFAULT = [s for t in TABLES for s in (f'serve_{t}', 'pickup')]   # from a pickup zone: table, back to a free pickup zone


def pose_msg(nav, p):
    m = PoseStamped()
    m.header.frame_id = 'map'
    m.header.stamp = nav.get_clock().now().to_msg()
    m.pose.position.x, m.pose.position.y = float(p['x']), float(p['y'])
    m.pose.orientation.z, m.pose.orientation.w = math.sin(p['yaw'] / 2), math.cos(p['yaw'] / 2)
    return m


def path_msg(nav, pts):
    m = PathMsg()
    m.header.frame_id = 'map'
    m.header.stamp = nav.get_clock().now().to_msg()
    m.poses = [pose_msg(nav, {'x': x, 'y': y, 'yaw': yaw}) for x, y, yaw in pts]
    # stamp 0 = latest transform (this node runs on wall time, the simulator's TF on sim time)
    m.header.stamp = Time().to_msg()
    for q in m.poses:
        q.header.stamp = m.header.stamp
    return m


STALL_S = 30.0         # a Nav2 task with no robot motion this long is given up (lost result, 2026-12-26)


class Clock0:
    """Clock for service legs (no per-stop timeout: a drink may take a while)."""
    def __init__(self):
        self.t0, self.held = time.monotonic(), 0.0

    def over(self):
        return False


def service(a, poses, data, nav, go, exit_leg, pick_pickup, park, leave_pickup, where, before_then, free_wait,
            publish_route):
    """서빙 운영: the robot whose tray gets a drink leaves at once.

    In:  tray/loaded {"table": "T3", ...}  the arm put a drink for that table on the tray (real: arm / tray sensor;
                                           simulator: the dashboard's 음료 올림)
         tray/taken  {...}                 the drink was taken at the table (real: tray sensor; sim: 음료 가져감)
         service/move {"zone": "pickup_1"} move to the other pickup zone (the dashboard: the other robot is
                                           coming back to the zone this one waits in)
    Out: service/state {"state": idle|to_table|at_table|returning|waiting_zone|moving|failed, ...} (latched)
    """
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    inbox = {'tray/loaded': None, 'tray/taken': None, 'service/move': None}
    for topic in inbox:
        nav.create_subscription(String, topic, lambda m, t=topic: inbox.__setitem__(t, m.data), qos)
    state_pub = nav.create_publisher(String, 'service/state', qos)
    serves = data.get('serves') or {f'serve_{t}': t for t in TABLES}
    exits = data.get('exits', {})
    zones = sorted(n for n in poses if n.startswith('pickup_'))

    def say(state, **kw):
        kw.update(state=state, t=time.time())
        state_pub.publish(String(data=json.dumps(kw, ensure_ascii=False)))
        print(f'  [{state}] ' + ' '.join(f'{k}={v}' for k, v in kw.items() if k not in ('state', 't')), flush=True)

    def spin(sec=0.05):
        rclpy.spin_once(nav, timeout_sec=sec)

    for _ in range(20):                                   # latched messages from before we started: already done
        spin()
    seen = dict(inbox)

    def new(topic):
        if inbox[topic] is not None and inbox[topic] != seen[topic]:
            seen[topic] = inbox[topic]
            try:
                return json.loads(inbox[topic] or '{}')
            except ValueError:
                return {}
        return None

    def my_zone():
        me = where()
        if not me:
            return None
        z = min(zones, key=lambda n: math.hypot(me[0] - poses[n]['x'], me[1] - poses[n]['y']))
        return z if math.hypot(me[0] - poses[z]['x'], me[1] - poses[z]['y']) < 0.10 else None

    def own_tables(zone):
        """Tables whose serving stop is on this pickup zone's aisle (the drinks this robot takes from there)."""
        if not zone:
            return []
        return sorted({t for st, t in serves.items() if st in poses
                       and min(zones, key=lambda n: abs(poses[n]['y'] - poses[st]['y'])) == zone})

    def wait_zone_free(e):
        """Before driving to the aisle's west end: the pickup zone on this side must be free (else wait here,
        in the aisle, clear of the strip the other robot uses to move away)."""
        end = poses[e['then'][-1]]
        z = min(zones, key=lambda n: abs(poses[n]['y'] - end['y']))
        said = False
        while free_wait['v'] is not None and z not in free_wait['v']:
            if not said:
                say('waiting_zone', zone=z, table=trip.get('table'))
                said = True
            spin(0.1)
        for _ in range(3):                                # the dashboard counts the claim in the next tick
            spin(0.05)
        say('returning', zone=z, claim=z, table=trip.get('table'))   # claim it: the other robot waits for it

    before_then['f'] = wait_zone_free
    trip = {}
    for _ in range(50):                                   # TF may not be there yet right after start
        if where():
            break
        spin(0.1)
    idle_zone = {'z': my_zone(), 't': time.time(), 'failed': False}
    say('idle', zone=idle_zone['z'], tables=own_tables(idle_zone['z']))
    while rclpy.ok():
        spin(0.1)
        if not idle_zone['failed'] and time.time() - idle_zone['t'] > 1.0:             # keep the zone current while parked (TF comes late)
            idle_zone['t'] = time.time()
            z = my_zone()
            if z != idle_zone['z']:
                idle_zone['z'] = z
                say('idle', zone=z, tables=own_tables(z))
        mv = new('service/move')
        if mv and mv.get('zone') in poses:
            idle_zone['failed'] = False
            say('moving', zone=mv['zone'], claim=mv['zone'])
            clock = Clock0()
            r = leave_pickup(clock, poses[mv['zone']])
            r = park(mv['zone'], clock) if r == 'ok' else r
            idle_zone['z'], idle_zone['failed'] = my_zone(), r != 'ok'
            say('idle' if r == 'ok' else 'failed', zone=idle_zone['z'], tables=own_tables(idle_zone['z']),
                note='' if r == 'ok' else 'move failed')
            continue
        msg = new('tray/loaded')
        if not msg:
            continue
        idle_zone['failed'] = False
        table = str(msg.get('table', ''))
        trip['table'] = table
        stops = [st for st, t in serves.items() if t == table and st in poses]
        if not stops:
            say('idle', zone=my_zone(), tables=own_tables(my_zone()), note=f'unknown table {table!r}')
            continue
        here = my_zone()
        if here and table not in own_tables(here):          # rule: own aisle only (the arm should not do this)
            say('idle', zone=here, tables=own_tables(here), note=f'{table} is not on this aisle — not going')
            continue
        me = where()
        stop = min(stops, key=lambda st: abs(poses[st]['y'] - me[1]) if me else 0)   # T2: the aisle it is on
        side = min(zones, key=lambda n: abs(poses[n]['y'] - poses[stop]['y']))
        here = my_zone()
        if here and side != here and free_wait['v'] is not None and side not in free_wait['v']:
            say('waiting_cross', table=table, stop=stop, zone=here, cross=side)   # turning out sweeps that zone
            while rclpy.ok() and free_wait['v'] is not None and side not in free_wait['v']:
                spin(0.1)
        say('to_table', table=table, stop=stop)
        clock = Clock0()
        publish_route([(poses[stop]['x'], poses[stop]['y'])])
        r = go(stop, clock)
        if r != 'ok':
            idle_zone['failed'] = True
            say('failed', table=table, note='could not reach the table')
            continue
        publish_route([])                                 # standing: the dashboard treats it as an obstacle now
        arrived = time.time()
        deadline = arrived + a.pickup_wait if a.pickup_wait > 0 else math.inf
        say('at_table', table=table, until=deadline if deadline < math.inf else None)
        new('tray/taken')                                 # only a pickup after arriving counts
        taken = False
        while time.time() < deadline:
            spin(0.1)
            if new('tray/taken') is not None:
                taken = True
                break
        say('returning', table=table, taken=taken, arrived=arrived, left=time.time())
        r, _ = exit_leg(exits[stop], 0, clock) if stop in exits else ('ok', 0.0)
        if r != 'ok':
            idle_zone['failed'] = True
            say('failed', table=table, note='U-turn exit failed')
            continue
        z = pick_pickup()
        publish_route([(poses[z]['x'], poses[z]['y'])])
        r = park(z, clock)
        publish_route([])
        idle_zone['z'], idle_zone['failed'] = my_zone(), r != 'ok'
        say('idle' if r == 'ok' else 'failed', zone=idle_zone['z'] or z, table=table, taken=taken,
            tables=own_tables(idle_zone['z'] or z),
            note='' if r == 'ok' else 'parking failed')


def service_ring(a, data, nav, follow, run, where, ring_cmd, publish_route):
    """서빙 운영 on the two-way loop (poses.yaml `ring`, cafe_layout.yaml loop.mode ring).

    pickup_1 (facing east, backed in under the arm) --drink--> the dashboard picks the way (traffic/ring "go": cw = up
    first, ccw = down first) --> round the loop to the table's stop --taken / 60 s--> on round the loop to the waiting
    spot on that side (cw: wait_lo, ccw: wait_hi; the last bit backwards into the corner) --"enter"--> forward arc to
    face east, back into pickup_1. At the end of the first aisle the dashboard may say "bay": turn into the bay inside
    the U-turn and wait until it clears, then out into the second aisle (the other robot passes meanwhile).
    states: idle / ready (loaded, waiting for the way) / to_table / at_table / bay / returning / queued / moving / failed;
    every state carries dir (cw / ccw) while on a trip. Without a dashboard (nothing on traffic/ring for 5 s) it takes
    the shorter way and enters the pickup spot at once."""
    R = data['ring']
    trips = R['trips']
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    inbox = {'tray/loaded': None, 'tray/taken': None}
    for topic in inbox:
        nav.create_subscription(String, topic, lambda m, t=topic: inbox.__setitem__(t, m.data), qos)
    state_pub = nav.create_publisher(String, 'service/state', qos)
    tables = sorted(st[6:] for st in trips['cw']['stops'])

    def say(state, **kw):
        kw.update(state=state, t=time.time())
        state_pub.publish(String(data=json.dumps(kw, ensure_ascii=False)))
        print(f'  [{state}] ' + ' '.join(f'{k}={v}' for k, v in kw.items() if k not in ('state', 't')), flush=True)

    def spin(sec=0.05):
        rclpy.spin_once(nav, timeout_sec=sec)

    for _ in range(20):
        spin()
    seen = dict(inbox)

    def new(topic):
        if inbox[topic] is not None and inbox[topic] != seen[topic]:
            seen[topic] = inbox[topic]
            try:
                return json.loads(inbox[topic] or '{}')
            except ValueError:
                return {}
        return None

    def cmd(key, default=None):
        return (ring_cmd['v'] or {}).get(key, default)

    def near(p, d=0.08):
        me = where()
        return bool(me) and math.hypot(me[0] - p[0], me[1] - p[1]) < d

    def settle(sec=1.5):                                 # just stopped: let the local costmap catch up first
        end = time.monotonic() + sec
        while time.monotonic() < end:
            spin(0.05)

    def drive(pts, label, stop_at=None, cut=None):
        """FollowPath along pts (forwards); on an immediate refusal clear the local costmap and try again"""
        settle()
        pts = [tuple(p) for p in pts]
        publish_route([(p[0], p[1]) for p in pts[::5]] + [pts[-1][:2]])
        r = 'failed'
        for attempt in range(6):
            t0 = time.monotonic()
            me = where()
            if me:                                        # from the point nearest the robot
                k = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - me[0], pts[i][1] - me[1]))
                rest = pts[k:]
            else:
                rest = pts
            if len(rest) < 2:
                r = 'ok'
                break
            r = follow(rest, Clock0(), label, stop_at=stop_at, cut=cut)
            if r in ('ok', 'cut') or time.monotonic() - t0 > 5.0 or attempt == 5:
                break
            print(f'  {label}: refused at once — clearing the local costmap, retry {attempt + 1}', flush=True)
            nav.clearLocalCostmap()
            settle(1.0)
        publish_route([])
        return r

    def backwards(pts, label):
        """straight back along pts (the robot keeps facing pts' yaw): FollowPath with the Reverse controller"""
        settle(1.0)
        r = run(lambda: nav.followPath(path_msg(nav, [tuple(p) for p in pts]), controller_id='Reverse', goal_checker_id='general_goal_checker'), Clock0(),
                interruptible=False)
        print(f'  {label}: {r}', flush=True)
        return r

    def index_on(path, k_from=0):
        """trip path index nearest the robot, from k_from on (heading-aware)"""
        me = where()
        if not me:
            return None
        k = min(range(k_from, len(path)), key=lambda i: math.hypot(path[i][0] - me[0], path[i][1] - me[1])
                + (0.5 if abs(math.atan2(math.sin(path[i][2] - me[2]), math.cos(path[i][2] - me[2]))) > 1.2 else 0.0))
        return k if math.hypot(path[k][0] - me[0], path[k][1] - me[1]) < 0.12 else None

    def along(d, k0, k1, label, base):
        """along trip d from index k0 to k1; at the bay branch the dashboard may cut it short ('bay').
        Returns ('ok' | 'failed', index reached)."""
        t = trips[d]
        path, b = t['path'], t['bay']
        if k1 <= k0 + 2:
            return 'ok', k1
        br = path[b['branch']]

        def at_branch(me):                                # robot at (or just past) the branch while told 'bay'
            if not me or not cmd('bay') or not (k0 < b['branch'] < k1):
                return False
            ahead = (me[0] - br[0]) * math.cos(br[2]) + (me[1] - br[1]) * math.sin(br[2])
            return math.hypot(me[0] - br[0], me[1] - br[1]) < 0.06 and ahead >= -0.01
        pts = path[k0:k1 + 1] + path[k1 + 1:k1 + 6]
        r = drive(pts, label, stop_at=tuple(path[k1]), cut=at_branch)
        if r == 'cut':                                    # into the bay, wait, out into the second aisle
            say('bay', dir=d, **base)
            if drive(b['in'], 'into the bay', stop_at=tuple(b['park'])) != 'ok':
                return 'failed', k0
            said = False
            while rclpy.ok() and cmd('bay'):
                if not said:
                    print('  in the bay: waiting for the other robot to pass', flush=True)
                    said = True
                spin(0.1)
            say(base.get('_after', 'to_table'), dir=d, **{k: v for k, v in base.items() if k != '_after'})
            if drive(b['out'], 'out of the bay', stop_at=tuple(b['out'][-1])) != 'ok':
                return 'failed', k0
            j = b['join']
            if k1 > j:
                return along(d, j, k1, label, base)
            return 'ok', j
        return ('ok' if r == 'ok' else 'failed'), k1

    def shorter(table):
        return min(('cw', 'ccw'), key=lambda d: trips[d]['s'][trips[d]['stops'][f'serve_{table}']])

    for _ in range(300):                                  # TF (AMCL map -> odom) may come a while after start
        if where():
            break
        spin(0.1)
    failed = False
    pick, whi, wlo = R['pickup'], R['wait_hi'], R['wait_lo']
    while rclpy.ok():
        if failed:                                        # until the robot stands in the pickup / a waiting spot again
            spin(1.0)
            if near(pick) or near(whi) or near(wlo):
                failed = False
            continue
        if not where():
            spin(0.2)
            continue
        if near(pick):
            say('idle', zone='pickup_1', tables=tables)
            msg = None
            while rclpy.ok() and not msg:
                spin(0.1)
                msg = new('tray/loaded')
            table = str(msg.get('table', ''))
            if f'serve_{table}' not in trips['cw']['stops']:
                say('idle', zone='pickup_1', tables=tables, note=f'unknown table {table!r}')
                continue
            say('ready', table=table)
            t0, d = time.monotonic(), None
            while rclpy.ok() and d is None:                # the dashboard picks the way (and when to go)
                spin(0.1)
                g = cmd('go')
                if g in ('cw', 'ccw'):
                    d = g
                elif ring_cmd['v'] is None and time.monotonic() - t0 > 5.0:
                    d = shorter(table)                    # no dashboard
            t = trips[d]
            ks = t['stops'][f'serve_{table}']
            base = {'table': table}
            say('to_table', dir=d, table=table)
            r, k = along(d, 0, ks, 'to ' + table, {**base, '_after': 'to_table'})
            if r != 'ok':
                failed = True
                say('failed', dir=d, table=table, note='could not reach the table')
                continue
            arrived = time.time()
            deadline = arrived + a.pickup_wait if a.pickup_wait > 0 else math.inf
            say('at_table', dir=d, table=table, until=deadline if deadline < math.inf else None)
            new('tray/taken')
            taken = False
            while time.time() < deadline:
                spin(0.1)
                if new('tray/taken') is not None:
                    taken = True
                    break
            side = 'wait_lo' if d == 'cw' else 'wait_hi'
            say('returning', dir=d, table=table, taken=taken, arrived=arrived, left=time.time(), claim=side)
            r, k = along(d, k, len(t['path']) - 1, 'home', {**base, '_after': 'returning'})
            if r != 'ok' or backwards(t['back'], 'back into the waiting spot') != 'ok':
                failed = True
                say('failed', dir=d, table=table, note='could not reach the waiting spot')
                continue
            say('queued', zone=side, table=table, taken=taken)
        elif near(whi) or near(wlo):
            side = 'wait_hi' if near(whi) else 'wait_lo'
            say('queued', zone=side)
            t0, said = time.monotonic(), False
            while rclpy.ok() and not cmd('enter'):
                if ring_cmd['v'] is None and time.monotonic() - t0 > 5.0:
                    break                                 # no dashboard: go in
                if not said:
                    print(f'  {side}: waiting until the pickup spot is free', flush=True)
                    said = True
                spin(0.1)
            say('moving', zone='pickup_1', claim='pickup_1', side=side)
            e = R['enter']['hi' if side == 'wait_hi' else 'lo']
            if drive(e['fwd'], 'turn to face east', stop_at=tuple(e['fwd'][-1])) != 'ok' or \
                    backwards(e['rev'], 'back into the pickup spot') != 'ok':
                failed = True
                say('failed', note='could not get into the pickup spot')
        else:
            failed = True
            say('failed', note='not at the pickup spot or a waiting spot — put the robot there')


def service_free(a, data, nav, run, where, publish_route, hold):
    """서빙 운영, free driving (poses.yaml `free`, cafe_layout.yaml loop.mode free, 2026-12-22).

    Each robot owns one pickup spot: the pickup pose nearest where it starts (서빙 1 pickup_1, 서빙 2 pickup_2). Every
    move between spots has three legs:
      out   straight forwards from the spot to its front pose (the robot faces away from the table / the arm there)
      open  Nav2 (navfn path + 'Free' controller) across the open middle to the target's front pose, turning on the
            spot at the end; the other robot is an obstacle on the costmap, so the path goes round it
      in    straight backwards from the front pose into the target (cup holder against the table / under the arm)
    Any table can be served from either spot. A refused or stopped open leg is planned again from where the robot is
    (the global costmap's lidar layer is cleared first: only the current scan). A hold (dashboard) pauses any leg.
    states: idle / to_table / at_table / returning / failed."""
    poses, F = data['poses'], data['free']
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    inbox = {'tray/loaded': None, 'tray/taken': None, 'service/retry': None}   # retry: dashboard "다시 시도"
    for topic in inbox:
        nav.create_subscription(String, topic, lambda m, t=topic: inbox.__setitem__(t, m.data), qos)
    state_pub = nav.create_publisher(String, 'service/state', qos)
    serves = data.get('serves') or {}
    tables = sorted(set(serves.values()))

    last_say = {}

    def say_note(note):
        """same state again with a note (the dashboard shows it on the robot card)"""
        if last_say:
            say(last_say['state'], **{**{k: v for k, v in last_say.items() if k not in ('state', 't', 'note')}, 'note': note})

    def say(state, **kw):
        kw.update(state=state, t=time.time())
        last_say.clear()
        last_say.update(kw)
        state_pub.publish(String(data=json.dumps(kw, ensure_ascii=False)))
        print(f'  [{state}] ' + ' '.join(f'{k}={v}' for k, v in kw.items() if k not in ('state', 't')), flush=True)

    def spin(sec=0.05):
        rclpy.spin_once(nav, timeout_sec=sec)

    def settle(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            spin(0.05)

    for _ in range(20):
        spin()
    seen = dict(inbox)

    def new(topic):
        if inbox[topic] is not None and inbox[topic] != seen[topic]:
            seen[topic] = inbox[topic]
            try:
                return json.loads(inbox[topic] or '{}')
            except ValueError:
                return {}
        return None

    def dist(p):
        me = where()
        return math.hypot(me[0] - p['x'], me[1] - p['y']) if me else math.inf

    def wait_hold():
        while hold['v']:
            spin(0.1)

    def yaw_err(me, yaw):
        return abs(math.atan2(math.sin(me[2] - yaw), math.cos(me[2] - yaw)))

    def align(yaw, label, accept=0.08):
        """turn on the spot to yaw (Free controller: rotate to the goal heading) within 3 degrees; after 5 tries
        within `accept` (rad) is good enough"""
        for attempt in range(5):
            me = where()
            if not me:
                return 'failed'
            if yaw_err(me, yaw) < 0.05:
                return 'ok'
            pts = [(me[0], me[1], yaw), (me[0] + 0.001 * math.cos(yaw), me[1] + 0.001 * math.sin(yaw), yaw)]
            r = run(lambda: nav.followPath(path_msg(nav, pts), controller_id='Free',
                                          goal_checker_id='align_goal_checker'), Clock0())
            if r == 'held':
                wait_hold()
            elif r != 'ok':
                print(f'  {label}: align {r} (try {attempt + 1})', flush=True)
                settle(1.0)
            else:
                settle(0.3)                           # let AMCL catch up before checking again
        me = where()
        if me and yaw_err(me, yaw) < accept:
            if yaw_err(me, yaw) >= 0.05:
                print(f'  {label}: align {math.degrees(yaw_err(me, yaw)):.1f} deg off — good enough', flush=True)
            return 'ok'
        print(f'  {label}: align failed, {math.degrees(yaw_err(me, yaw)) if me else float("nan"):.1f} deg off at '
              f'{tuple(round(v, 3) for v in (me or ()))}', flush=True)
        return 'failed'

    def line_in(me, to, d):
        """path from the robot to `to` that ends straight along to's heading. A sideways offset (the open leg stops
        up to 3 cm off its goal) is taken out in the first 70 % (smoothstep), not spread over the whole leg: a
        diagonal line left the robot ~19 deg crooked at a 세로 stop with no room to turn it back (layout l,
        2026-12-26: serving1 T2_v 70 s, T5_v 45 s)."""
        n = max(2, int(d / 0.01))
        ux, uy = math.cos(to['yaw']), math.sin(to['yaw'])
        dx, dy = me[0] - to['x'], me[1] - to['y']
        along, lat = dx * ux + dy * uy, -dx * uy + dy * ux
        if abs(lat) < 0.008:
            return [(me[0] + (to['x'] - me[0]) * i / n, me[1] + (to['y'] - me[1]) * i / n, to['yaw']) for i in range(n + 1)]
        xy = []
        for i in range(n + 1):
            t = i / n
            k = min(1.0, t / 0.7)
            a_, l_ = along * (1 - t), lat * (1 - k * k * (3 - 2 * k))
            xy.append((to['x'] + a_ * ux - l_ * uy, to['y'] + a_ * uy + l_ * ux))
        pts = []
        for i, (x, y) in enumerate(xy):
            j = min(i + 1, n)
            h = math.atan2(xy[j][1] - xy[j - 1][1], xy[j][0] - xy[j - 1][0])
            if math.cos(h - to['yaw']) < 0:               # backing in: the robot faces the other way
                h += math.pi
            pts.append((x, y, h))
        pts[-1] = (to['x'], to['y'], to['yaw'])
        return pts

    def straight(to, label):
        """straight line from where the robot is to `to`, keeping to's heading: forwards or backwards (the Reverse
        controller drives either way, slowly, correcting the heading). Lined up to to's heading before and after
        (Reverse cannot turn on the spot; a few degrees off swings the tray corner into the robot next to it)."""
        for attempt in range(5):
            wait_hold()
            if align(to['yaw'], label) != 'ok':
                return 'failed'
            me = where()
            d = math.hypot(to['x'] - me[0], to['y'] - me[1])
            if d < 0.02:
                return 'ok'
            ux, uy = math.cos(to['yaw']), math.sin(to['yaw'])
            lat = -(me[0] - to['x']) * uy + (me[1] - to['y']) * ux
            if abs(lat) > 0.015 and d < 0.15 and attempt == 0:
                # well off sideways and close: first 6 cm further out along the heading (open floor, room), so
                # the sideways part is taken out over ~11 cm instead of ~7 (20 deg instead of 30)
                out = 0.06 * (1 if (me[0] - to['x']) * ux + (me[1] - to['y']) * uy > 0 else -1)
                po = [(me[0] + out * ux * i / 6, me[1] + out * uy * i / 6, to['yaw']) for i in range(7)]
                run(lambda: nav.followPath(path_msg(nav, po), controller_id='Reverse',
                                           goal_checker_id='line_goal_checker'), Clock0())
                me = where() or me
                d = math.hypot(to['x'] - me[0], to['y'] - me[1])
            pts = line_in(me, to, d)
            r = run(lambda: nav.followPath(path_msg(nav, pts), controller_id='Reverse',
                                          goal_checker_id='line_goal_checker'), Clock0())
            if r == 'ok' and dist(to) < 0.03:
                return align(to['yaw'], label)
            print(f'  {label}: {r} at {tuple(round(v, 3) for v in (where() or ()))} (try {attempt + 1})', flush=True)
            if r != 'held':
                settle(1.0)
        return 'failed'

    def same_spot(prev, label, unstick):
        """failed again where it failed last time (moved < 1 cm): trying the same thing from there gets nowhere
        (tight spot, 3-4 cm to a table: T2 -> T3 pair 2026-12-25, 5 and 8 identical tries, ~3 min). Unstick first."""
        me = where()
        if me and prev and math.hypot(me[0] - prev[0], me[1] - prev[1]) < 0.01:
            print(f'  {label}: stuck at the same spot — unsticking first', flush=True)
            unstick()
            return None
        return me

    BACK_OUT_M = 0.15

    def back_out(label, d):
        """straight back d along the robot's own heading, no turning (Reverse controller; it stops short of
        anything on the local costmap). Returns how far it actually went."""
        me = where()
        if not me:
            return 0.0
        n = max(2, int(d / 0.01))
        pts = [(me[0] - d * math.cos(me[2]) * i / n, me[1] - d * math.sin(me[2]) * i / n, me[2]) for i in range(n + 1)]
        nav.clearLocalCostmap()
        r = run(lambda: nav.followPath(path_msg(nav, pts), controller_id='Reverse',
                                      goal_checker_id='line_goal_checker'), Clock0())
        moved = where()
        gone = math.hypot(moved[0] - me[0], moved[1] - me[1]) if moved else 0.0
        print(f'  {label}: cannot turn here — backed straight out {gone * 1000:.0f} mm ({r})', flush=True)
        if r == 'held':
            wait_hold()
        settle(0.5)
        return gone

    def across(goal, label, tries=15):
        """open leg: navfn path from where the robot is to goal, Free controller (turns to goal's heading at the end)"""
        stuck, r, backed = None, None, 0
        for attempt in range(tries):
            wait_hold()
            nav.clearGlobalCostmap()                      # only the current scan (stale lidar marks block the middle)
            # after a hold (a person on the path, 2026-12-26) wait for the 1 Hz global costmap to mark what is
            # still standing there, so the new path goes round it
            settle(1.3 if r == 'held' else 0.4)
            me = where()
            if me and math.hypot(me[0] - goal['x'], me[1] - goal['y']) < 0.03 and \
                    abs(math.atan2(math.sin(me[2] - goal['yaw']), math.cos(me[2] - goal['yaw']))) < 0.25:
                return 'ok'
            path = None
            try:
                path = nav.getPath(PoseStamped(), pose_msg(nav, goal), planner_id='GridBased', use_start=False)
            except Exception as error:                    # noqa: BLE001
                print(f'  {label}: planner error {error}', flush=True)
            if not path or not path.poses:
                print(f'  {label}: no path (try {attempt + 1}) — waiting for the way to clear', flush=True)
                settle(2.0)
                continue
            publish_route([(q.pose.position.x, q.pose.position.y) for q in path.poses[::5]] + [(goal['x'], goal['y'])])
            r = run(lambda: nav.followPath(path, controller_id='Free', goal_checker_id='line_goal_checker'), Clock0())
            publish_route([])
            if r == 'ok':
                me = where()
                print(f'  {label}: controller done at {tuple(round(v, 3) for v in me) if me else None} (try {attempt + 1})', flush=True)
            elif r != 'held':
                # no room to turn on the spot: back straight out along the heading first (no turning, 15 cm, the
                # controller stops short of anything) and plan again from there (2026-12-26 사용자: "회전이 안되면
                # 후진으로라도 쭉 나와도 되지"); twice per leg at most, so it cannot back and forth for ever
                if backed < 2:
                    backed += 1
                    if back_out(label, BACK_OUT_M) > 0.05:
                        r = None
                        continue
                # forwards-only refused (mostly: no room to turn on the spot toward the path): follow the same path
                # with the Reverse controller, backwards where the path starts behind the robot (2026-12-24 사용자)
                print(f'  {label}: {r} (try {attempt + 1}) — same path, backwards/forwards without turning first', flush=True)
                nav.clearLocalCostmap()
                publish_route([(q.pose.position.x, q.pose.position.y) for q in path.poses[::5]] + [(goal['x'], goal['y'])])
                r2 = run(lambda: nav.followPath(path, controller_id='Reverse', goal_checker_id='line_goal_checker'), Clock0())
                publish_route([])
                me = where()
                print(f'  {label}: reverse-capable {r2} at {tuple(round(v, 3) for v in me) if me else None}', flush=True)
                if r2 != 'ok':
                    settle(1.5)
                    stuck = same_spot(stuck, label, lambda: shove(label, 0.06))   # ahead (or back) 6 cm: room to turn
        return 'failed'

    lanes = F.get('lanes') or {}

    def lane_go(pts, label, final_yaw=None):
        """follow a fixed lane (side-dock tables, 2026-12-23): no turning in the narrow aisle. The Reverse controller
        drives forwards or backwards along it (whichever way the lane runs behind / ahead of the robot). Each retry
        starts from the lane point nearest the robot."""
        end = pts[-1]
        stuck = None

        def back_up_lane():                               # 8 cm back along the lane, then in again from there
            me = where()
            k = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - me[0], pts[i][1] - me[1]))
            j, d = k, 0.0
            while j > 0 and d < 0.08:
                d += math.hypot(pts[j][0] - pts[j - 1][0], pts[j][1] - pts[j - 1][1])
                j -= 1
            if k - j >= 1:
                run(lambda: nav.followPath(path_msg(nav, [tuple(q) for q in reversed(pts[j:k + 1])]),
                                           controller_id='Reverse', goal_checker_id='line_goal_checker'), Clock0())
            else:
                shove(label, 0.06)

        for attempt in range(5):
            wait_hold()
            me = where()
            if not me:
                return 'failed'
            if math.hypot(me[0] - end[0], me[1] - end[1]) < 0.02:
                break
            k = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - me[0], pts[i][1] - me[1]))
            rest = [tuple(q) for q in pts[k:]]
            if len(rest) < 2:
                rest = [(me[0], me[1], end[2]), tuple(end)]
            r = run(lambda: nav.followPath(path_msg(nav, rest), controller_id='Reverse',
                                          goal_checker_id='line_goal_checker'), Clock0())
            me = where()
            if r == 'ok' and me and math.hypot(me[0] - end[0], me[1] - end[1]) < 0.03:
                break
            print(f'  {label}: {r} at {tuple(round(v, 3) for v in (me or ()))} (try {attempt + 1})', flush=True)
            if r != 'held':
                settle(1.0)
                stuck = same_spot(stuck, label, back_up_lane)
        else:
            return 'failed'
        # parked at the end of a lane, beside the table (side gap 40 mm): turning on the spot swings the tray corner
        # toward the table and the controller refuses the last few degrees. 6 degrees off moves the tray corner
        # ~15 mm: still clear, and the cup is served (T1 -> T2 pair, 2026-12-25: 4.8 deg off cost 90 s of recovery)
        return align(final_yaw, label, accept=0.1) if final_yaw is not None else 'ok'

    def move_once(frm, to, label):
        """from spot frm (pose name, or None = wherever the robot is) to spot to: out, across, in.
        Side-dock tables (lanes): out = back along the lane to turn_<frm>, across to turn_<to>, in = along the lane."""
        if frm and dist(poses[frm]) < 0.06:
            if frm in lanes:
                if lane_go(list(reversed(lanes[frm])), label + ' (out, lane)') != 'ok':
                    return 'failed'
            elif straight(poses['front_' + frm], label + ' (out)') != 'ok':
                return 'failed'
        if across(poses[('turn_' if to in lanes else 'front_') + to], label, tries=8) != 'ok':
            return 'failed'
        if to in lanes:                               # square up at the turn spot first: the lane starts along the stop heading
            if align(poses[to]['yaw'], label + ' (square up)') != 'ok':
                return 'failed'
            return lane_go(lanes[to], label + ' (in, lane)', poses[to]['yaw'])
        return straight(poses[to], label + ' (in, backwards)')

    from std_srvs.srv import Empty
    nomotion = nav.create_client(Empty, 'request_nomotion_update')

    def relocalize():
        """AMCL: a few updates without motion (after contact the wheels slip and the estimate drifts)"""
        for _ in range(5):
            if nomotion.service_is_ready():
                nomotion.call_async(Empty.Request())
            settle(0.3)

    def escape(label):
        """Back out to open floor along the way the robot came in: the nearest lane (turn spot -> stop) or straight
        leg (front_<x> -> x) it is on, backwards to its open end. Out in the open already: nothing to do."""
        me = where()
        if not me:
            return 'failed'
        best = None                                   # (distance to the way, kind, name, index)
        for name, pts in lanes.items():
            k = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - me[0], pts[i][1] - me[1]))
            d = math.hypot(pts[k][0] - me[0], pts[k][1] - me[1])
            if k > 0 and (best is None or d < best[0]):
                best = (d, 'lane', name, k)
        for name in [n for n in poses if 'front_' + n in poses and n not in lanes]:
            f_, t_ = poses['front_' + name], poses[name]
            dx, dy = t_['x'] - f_['x'], t_['y'] - f_['y']
            L2 = dx * dx + dy * dy or 1e-9
            u = ((me[0] - f_['x']) * dx + (me[1] - f_['y']) * dy) / L2
            if 0.05 < u <= 1.2:                       # between its front and the stop (a bit past: pushed in)
                d = abs((me[0] - f_['x']) * dy - (me[1] - f_['y']) * dx) / math.sqrt(L2)
                if best is None or d < best[0]:
                    best = (d, 'leg', name, u)
        if best is None or best[0] > 0.08:
            return shove(label)
        _, kind, name, k = best
        print(f'  {label}: recovery — backing out of {name} ({kind})', flush=True)
        if kind == 'lane':
            r = lane_go(list(reversed(lanes[name][:k + 1])), label + ' (recovery, lane out)')
        else:
            r = slide(poses['front_' + name], label + ' (recovery, out)')
        return r if r == 'ok' else shove(label)        # that way is blocked too: straight ahead / back a little

    def slide(to, label):
        """straight to `to` keeping the heading the robot has now: backwards if `to` is behind it, forwards if ahead.
        No turning on the spot first (in a tight spot there is no room to turn; that is why it is stuck)."""
        me = where()
        if not me:
            return 'failed'
        d = math.hypot(to['x'] - me[0], to['y'] - me[1])
        if d < 0.02:
            return 'ok'
        n = max(2, int(d / 0.01))
        pts = [(me[0] + (to['x'] - me[0]) * i / n, me[1] + (to['y'] - me[1]) * i / n, me[2]) for i in range(n + 1)]
        back = math.cos(math.atan2(to['y'] - me[1], to['x'] - me[0]) - me[2]) < 0
        r = run(lambda: nav.followPath(path_msg(nav, pts), controller_id='Reverse',
                                      goal_checker_id='line_goal_checker'), Clock0())
        moved = where()
        left = math.hypot(to['x'] - moved[0], to['y'] - moved[1]) if moved else d
        print(f'  {label}: {"backwards" if back else "forwards"} {(d - left) * 1000:.0f} of {d * 1000:.0f} mm ({r})', flush=True)
        return 'ok' if left < 0.03 else 'failed'

    def shove(label, d=0.10):
        """out in the open but stuck (another robot right beside it, no room to turn): straight ahead d, or if that
        is blocked straight back d, without turning (the collision monitor stops it short of anything)"""
        for sgn in (1, -1):
            me = where()
            if not me:
                return 'failed'
            n = 10
            pts = [(me[0] + sgn * d * math.cos(me[2]) * i / n, me[1] + sgn * d * math.sin(me[2]) * i / n, me[2])
                   for i in range(n + 1)]
            r = run(lambda: nav.followPath(path_msg(nav, pts), controller_id='Reverse',
                                          goal_checker_id='line_goal_checker'), Clock0())
            moved = where()
            gone = math.hypot(moved[0] - me[0], moved[1] - me[1]) if moved else 0.0
            print(f'  {label}: recovery — {"ahead" if sgn > 0 else "back"} {gone * 1000:.0f} mm ({r})', flush=True)
            if gone > d / 2:
                return 'ok'
        return 'failed'

    def recover(label):
        """after a failed leg: stop, forget stale obstacles, settle the pose estimate, back out to open floor"""
        say_note(f'recovering ({label})')
        nav.clearLocalCostmap()
        nav.clearGlobalCostmap()
        relocalize()
        r = escape(label)
        relocalize()
        return r

    def move(frm, to, label, tries=3):
        """move_once with recovery in between: back out to open floor, then from wherever the robot is"""
        for attempt in range(tries):
            wait_hold()
            if move_once(frm if attempt == 0 else None, to, label) == 'ok':
                return 'ok'
            if attempt + 1 < tries:
                print(f'  {label}: failed — recovery {attempt + 1}/{tries - 1}', flush=True)
                recover(label)
        return 'failed'

    for _ in range(300):                                  # TF (AMCL map -> odom) may come a while after start
        if where():
            break
        spin(0.1)
    me = where()
    pick = [n for n in F['pickups'] if n in poses]
    # its own spot (pickup_1 = 서빙 1 파랑, pickup_2 = 서빙 2 노랑): from the dashboard (robots.yaml start_pose). Nearest at start
    # only without one — it once took pickup_1 for good because a plain tour had parked 서빙 2 there (2026-12-26)
    home = a.home if a.home in pick else (min(pick, key=lambda n: math.hypot(me[0] - poses[n]['x'], me[1] - poses[n]['y'])) if me else pick[0])
    print(f'  own pickup spot: {home}', flush=True)
    while rclpy.ok():
        if dist(poses[home]) > 0.05:
            say('returning', zone=home, note='going to its own pickup spot')
            if move(None, home, 'home') != 'ok':
                # stuck: try again by itself every RETRY_S, or at once on the dashboard's "다시 시도"
                say('failed', zone=home, note=f'could not get into the pickup spot — retrying in {RETRY_S:.0f} s')
                end = time.time() + RETRY_S
                new('service/retry')
                while rclpy.ok() and time.time() < end and dist(poses[home]) > 0.05:
                    spin(0.2)
                    if new('service/retry') is not None:
                        break
                recover('home')
            continue
        say('idle', zone=home, tables=tables)
        msg = None
        while rclpy.ok() and not msg:
            spin(0.1)
            msg = new('tray/loaded')
        table = str(msg.get('table', ''))
        stop = str(msg.get('stop') or f'serve_{table}')    # the dashboard may pick another stop at the table (serve_T3_v)
        if stop not in poses or serves.get(stop, table) != table:
            say('idle', zone=home, tables=tables, note=f'unknown table/stop {table!r} {stop!r}')
            continue
        say('to_table', table=table, stop=stop, zone=home)
        if move(home, stop, 'to ' + table) != 'ok':       # gave up on the table: back home with the drink still on
            say('failed', table=table, stop=stop, note='could not reach the table — coming back with the drink')
            recover('to ' + table)
            continue
        arrived = time.time()
        deadline = arrived + a.pickup_wait if a.pickup_wait > 0 else math.inf
        say('at_table', table=table, stop=stop, until=deadline if deadline < math.inf else None)
        new('tray/taken')
        taken = False
        while time.time() < deadline:
            spin(0.1)
            if new('tray/taken') is not None:
                taken = True
                break
        say('returning', table=table, stop=stop, taken=taken, arrived=arrived, left=time.time(), zone=home, claim=home)
        if move(stop, home, 'home') != 'ok':
            say('failed', table=table, note='could not get back into the pickup spot')
            recover('home')                               # the loop above keeps trying


def service_oneway(a, data, nav, follow, where, free_wait, publish_route):
    """서빙 운영 on the one-way loop (poses.yaml `oneway`, cafe_layout.yaml loop.mode oneway).

    pickup_1 (facing south, under the arm) --drink--> along the loop to the table's stop --taken / 60 s--> on
    along the loop to wait_1 (the waiting zone above the pickup zone) --pickup_1 free--> down into pickup_1.
    Same topics as service(); states: idle (in pickup_1, ready for a drink) / to_table / at_table / returning /
    queued (in wait_1) / moving (wait_1 -> pickup_1) / failed. The robot ahead on the loop is never passed:
    the dashboard holds this one (traffic/hold) while the gap along the loop is short, and follow() waits.
    """
    ow = data['oneway']
    path, stops = [tuple(p) for p in ow['path']], ow['stops']
    serves = data.get('serves') or {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    inbox = {'tray/loaded': None, 'tray/taken': None}
    for topic in inbox:
        nav.create_subscription(String, topic, lambda m, t=topic: inbox.__setitem__(t, m.data), qos)
    state_pub = nav.create_publisher(String, 'service/state', qos)
    tables = sorted({t for st, t in serves.items() if st in stops})

    def say(state, **kw):
        kw.update(state=state, t=time.time())
        state_pub.publish(String(data=json.dumps(kw, ensure_ascii=False)))
        print(f'  [{state}] ' + ' '.join(f'{k}={v}' for k, v in kw.items() if k not in ('state', 't')), flush=True)

    def spin(sec=0.05):
        rclpy.spin_once(nav, timeout_sec=sec)

    for _ in range(20):                                   # latched messages from before we started: already done
        spin()
    seen = dict(inbox)

    def new(topic):
        if inbox[topic] is not None and inbox[topic] != seen[topic]:
            seen[topic] = inbox[topic]
            try:
                return json.loads(inbox[topic] or '{}')
            except ValueError:
                return {}
        return None

    def on_loop():
        """index of the path point nearest the robot (None = off the loop)"""
        me = where()
        if not me:
            return None
        k = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - me[0], path[i][1] - me[1])
                + (0.5 if abs(math.atan2(math.sin(path[i][2] - me[2]), math.cos(path[i][2] - me[2]))) > 1.2 else 0.0))
        return k if math.hypot(path[k][0] - me[0], path[k][1] - me[1]) < 0.12 else None

    def at(name):
        me = where()
        return bool(me) and math.hypot(me[0] - path[stops[name]][0], me[1] - path[stops[name]][1]) < 0.08

    def drive(to, label):
        """along the loop from where the robot is to stop `to` (forwards only)"""
        settle = time.monotonic() + 1.5                   # just stopped: let the local costmap catch up first
        while time.monotonic() < settle:                  # (a new path at once is refused: "collision ahead")
            spin(0.05)
        k0, k1 = on_loop(), stops[to]
        if k0 is None:
            return 'failed'
        if (k0 - k1) % len(path) <= 10:                   # there already (or just past it): not once more round
            return 'ok'
        def span(a):
            return (path[a:k1 + 1] if k1 >= a else path[a:] + path[:k1 + 1]) + \
                [path[(k1 + j) % len(path)] for j in range(1, 6)]   # ~10 cm on: stopped by stop_at, not the goal
        pts = span(k0)
        if len(pts) < 7:
            return 'ok'
        goal = path[k1]
        publish_route([(p[0], p[1]) for p in pts[::5]] + [pts[-1][:2]])
        for attempt in range(6):
            t0 = time.monotonic()
            r = follow(pts, Clock0(), label, stop_at=goal)
            if r == 'ok' or time.monotonic() - t0 > 5.0 or attempt == 5:
                break
            # refused at once ("collision ahead"): usually a stale mark where the other robot stood (e.g. in the
            # pickup zone right in front, too close for the lidar to clear). Clear the local costmap, try again;
            # the collision monitor still stops it for anything real.
            print(f'  {label}: refused at once — clearing the local costmap, retry {attempt + 1} '
                  f'(at {where()}, path {pts[0]} -> {pts[-1]}, {len(pts)} points)', flush=True)
            nav.clearLocalCostmap()
            for _ in range(20):
                spin(0.05)
            k0 = on_loop()
            if k0 is not None:
                pts = span(k0)
            if len(pts) < 7:
                r = 'ok'
                break
        publish_route([])
        return r

    for _ in range(300):                                  # TF (AMCL map -> odom) may come a while after start
        if where():
            break
        spin(0.1)
    failed = False
    while rclpy.ok():
        if failed:                                        # until the robot stands in the pickup / waiting zone again
            spin(1.0)
            if at('pickup_1') or at('wait_1'):
                failed = False
            continue
        if not where():
            spin(0.2)
            continue
        if at('pickup_1'):
            say('idle', zone='pickup_1', tables=tables)
            msg = None
            while rclpy.ok() and not msg:
                spin(0.1)
                msg = new('tray/loaded')
            table = str(msg.get('table', ''))
            stop = f'serve_{table}'
            if stop not in stops:
                say('idle', zone='pickup_1', tables=tables, note=f'unknown table {table!r}')
                continue
            say('to_table', table=table, stop=stop)
            if drive(stop, 'to ' + table) != 'ok':
                failed = True
                say('failed', table=table, note='could not reach the table')
                continue
            arrived = time.time()
            deadline = arrived + a.pickup_wait if a.pickup_wait > 0 else math.inf
            say('at_table', table=table, until=deadline if deadline < math.inf else None)
            new('tray/taken')                             # only a pickup after arriving counts
            taken = False
            while time.time() < deadline:
                spin(0.1)
                if new('tray/taken') is not None:
                    taken = True
                    break
            say('returning', table=table, taken=taken, arrived=arrived, left=time.time(), claim='wait_1')
            if drive('wait_1', 'to the waiting zone') != 'ok':
                failed = True
                say('failed', table=table, note='could not reach the waiting zone')
                continue
            say('queued', zone='wait_1', table=table, taken=taken)
        elif at('wait_1') or on_loop() is not None:
            if not at('wait_1'):                          # started somewhere on the loop: round to the waiting zone
                say('returning', claim='wait_1')
                if drive('wait_1', 'to the waiting zone') != 'ok':
                    failed = True
                    say('failed', note='could not reach the waiting zone')
                    continue
            say('queued', zone='wait_1')
            said = False
            while rclpy.ok() and free_wait['v'] is not None and 'pickup_1' not in free_wait['v']:
                if not said:
                    print('  pickup_1 taken: waiting in wait_1', flush=True)
                    said = True
                spin(0.1)
            for _ in range(3):
                spin(0.05)
            say('moving', zone='pickup_1', claim='pickup_1')
            if drive('pickup_1', 'into the pickup zone') != 'ok':
                failed = True
                say('failed', note='could not reach the pickup zone')
        else:
            failed = True
            say('failed', note='not on the loop — put the robot in the pickup or waiting zone')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stops', nargs='+', default=None, help='default: every table, back to a pickup zone after each')
    ap.add_argument('--load', type=float, default=3.0, help='seconds parked in a pickup zone while the arm loads the tray')
    ap.add_argument('--load-first', type=float, default=0.0, help='seconds before the first stop (the arm loads the tray)')
    ap.add_argument('--service', action='store_true',
                    help='keep serving: wait in a pickup zone for a drink (tray/loaded {"table": ...}), go at once, wait at '
                         'the table until it is taken (tray/taken) or --pickup-wait s, U-turn back, again')
    ap.add_argument('--pickup-wait', type=float, default=0.0,
                    help='service: max seconds at the table (0 = until the drink is taken, 2026-12-26)')
    ap.add_argument('--home', default='', help='free service: this robot\'s own pickup spot (robots.yaml start_pose); '
                    'empty = the nearest one at start')
    ap.add_argument('--wait-load', default='', help="order id: leave the moment tray/loaded says this order's drink is "
                                                     "on the tray (the arm, or the dashboard's 음료 올림)")
    ap.add_argument('--timeout', type=float, default=90.0, help='seconds per stop')
    ap.add_argument('--no-exit', action='store_true', help='do not take the loop exit after serving')
    a = ap.parse_args()
    if a.service:
        a.stops = []                                      # no fixed tour: each drink says where to go
    if a.stops is None:
        a.stops = list(DEFAULT)
    data = yaml.safe_load((Path(get_package_share_directory('pinky_serving_sim')) / 'config' / 'poses.yaml')
                          .read_text())
    poses = data['poses']
    exits = {} if a.no_exit else data.get('exits', {})

    rclpy.init()
    nav = BasicNavigator()
    truth = {}
    nav.create_subscription(PoseStamped, '/ground_truth', lambda m: truth.update(m=m), 10)
    hold = {'v': ''}
    nav.create_subscription(String, 'traffic/hold', lambda m: hold.update(v=m.data), QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    free_wait = {'v': None}           # pickup zones the dashboard says are free (None = not known: any)
    nav.create_subscription(String, 'traffic/pickup_free', lambda m: free_wait.update(v=json.loads(m.data or '[]')),
                            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    ring_cmd = {'v': None}            # two-way loop: {"go": "cw"|"ccw"|"", "bay": bool, "enter": bool} from the dashboard
    nav.create_subscription(String, 'traffic/ring', lambda m: ring_cmd.update(v=json.loads(m.data or '{}')),
                            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    route_pub = nav.create_publisher(String, 'traffic/route', QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def wait_release():
        """Block while the dashboard holds this robot; returns the seconds held."""
        if not hold['v']:
            return 0.0
        t = time.monotonic()
        print(f'  traffic hold ({hold["v"]}) — giving way', flush=True)
        while hold['v']:
            rclpy.spin_once(nav, timeout_sec=0.1)
        print(f'  traffic released after {time.monotonic() - t:.1f}s — resuming', flush=True)
        return time.monotonic() - t
    nav.waitUntilNav2Active(localizer='amcl')

    tf = Buffer()
    TransformListener(tf, nav)

    def where():
        """map -> base_footprint (x, y, yaw) or None"""
        try:
            t = tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def publish_route(pts, pocket=''):
        route_pub.publish(String(data=json.dumps({'pts': [[round(p[0], 3), round(p[1], 3)] for p in pts],
                                                  'pocket': pocket})))

    def later_points(k):
        """map points of the tour after leg k (goals and exit paths)"""
        out = []
        for _, kind, what in legs[k + 1:]:
            if kind == 'goal' and what == 'pickup':
                continue                      # chosen on arrival (whichever is free), not known yet
            if kind == 'goal':
                out.append((poses[what]['x'], poses[what]['y']))
            else:
                out += [(p[0], p[1]) for p in what['inner'][::5]] + [(poses[n]['x'], poses[n]['y']) for n in what['then']]
        return out

    class Clock:
        def __init__(self):
            self.t0, self.held = time.monotonic(), 0.0

        def over(self):
            return time.monotonic() - self.t0 - self.held > a.timeout

    def run(start, clock, interruptible=True, tick=None):
        """Run one Nav2 task to the end. Returns 'ok', 'failed' or 'held' (hold came: task cancelled).
        Stalled = the robot has not moved (1 cm / 3 deg) for STALL_S while the task is still open: cancel it and
        report 'failed' (the caller retries). 2026-12-26 서빙 1: Nav2 logged 'Reached the goal' but the result never
        came back here -> the service leg (no per-stop timeout) waited 400 s in front of its pickup spot."""
        start()
        last, moved = where(), time.monotonic()
        while not nav.isTaskComplete():
            rclpy.spin_once(nav, timeout_sec=0.05)
            if tick:
                tick()
            if interruptible and hold['v']:
                nav.cancelTask()
                while not nav.isTaskComplete():
                    rclpy.spin_once(nav, timeout_sec=0.05)
                return 'held'
            if clock.over():
                nav.cancelTask()
            me = where()
            if me and (not last or math.hypot(me[0] - last[0], me[1] - last[1]) > 0.01
                       or abs(math.atan2(math.sin(me[2] - last[2]), math.cos(me[2] - last[2]))) > 0.05):
                last, moved = me, time.monotonic()
            elif time.monotonic() - moved > STALL_S:
                print(f'  Nav2 task open but the robot has not moved for {STALL_S:.0f} s — cancelling', flush=True)
                nav.cancelTask()
                end = time.monotonic() + 5.0
                while not nav.isTaskComplete() and time.monotonic() < end:
                    rclpy.spin_once(nav, timeout_sec=0.05)
                return 'failed'
        return 'ok' if nav.getResult() == TaskResult.SUCCEEDED else 'failed'

    def go(name, clock):
        r = leave_pickup(clock, poses[name])
        if r != 'ok':
            return r
        return go_pose(poses[name], clock)

    def leave_pickup(clock, goal):
        """Parked in a pickup zone (tray 20 mm from the wall): drive straight out first, TURN_OUT along the
        aisle line (room to turn there). Turning in the zone swings the tray corner into the wall."""
        me, end = where(), time.monotonic() + 3.0
        while me is None and time.monotonic() < end:          # TF not received yet (tour just started)
            rclpy.spin_once(nav, timeout_sec=0.05)
            me = where()
        home = {n: p for n, p in poses.items() if n.startswith('pickup_')}
        if not me or not any(math.hypot(me[0] - p['x'], me[1] - p['y']) < 0.08 for p in home.values()):
            return 'ok'
        # a table on the other aisle: crossing over turns at that aisle's west end, which sweeps the pickup
        # zone on that side (~20 mm) -> only when it is empty
        mine = min(home, key=lambda n: math.hypot(me[0] - home[n]['x'], me[1] - home[n]['y']))
        side = min(home, key=lambda n: abs(home[n]['y'] - goal['y']))
        if side != mine:
            t0, said = time.monotonic(), False
            while free_wait['v'] is not None and side not in free_wait['v']:
                if not said:
                    print(f'  table on the {side} side: waiting until {side} is empty', flush=True)
                    said = True
                rclpy.spin_once(nav, timeout_sec=0.1)
            clock.held += time.monotonic() - t0 if said else 0.0
        p0 = home[mine]
        out = p0['x'] + TURN_OUT
        n = max(2, int((out - me[0]) / 0.02))
        pts = [(me[0] + (out - me[0]) * i / n, me[1], 0.0) for i in range(n + 1)]
        r = follow(pts, clock, 'leave pickup')
        if r != 'ok' or side == mine:
            return r
        return cross(out, me[1], home[side]['y'], clock)

    def turn_to(yaw, clock):
        """Spin on the spot to `yaw` (Nav2 Spin, collision-checked)."""
        while True:                                       # a traffic hold: wait, then spin the rest
            clock.held += wait_release()
            me = where()
            if not me:
                return 'failed'
            d = math.atan2(math.sin(yaw - me[2]), math.cos(yaw - me[2]))
            if abs(d) < 0.05:
                return 'ok'
            r = run(lambda: nav.spin(spin_dist=d, time_allowance=30), clock)
            if r != 'held':
                return r

    def cross(x, y0, y1, clock):
        """From one aisle line to the other along x (the turn point east of the pickup zones), as straight
        moves: spin to face along the strip, drive straight, spin to face east. Nav2's own path here curves
        into the pickup zones (the strip is narrower than the turning circle)."""
        print(f'  crossing at x {x:.2f}: y {y0:.2f} -> {y1:.2f}', flush=True)
        head = math.pi / 2 if y1 > y0 else -math.pi / 2
        for step in (lambda: turn_to(head, clock),
                     lambda: follow([(x, y0 + (y1 - y0) * i / 25, head) for i in range(26)], clock, 'crossing'),
                     lambda: turn_to(0.0, clock)):
            r = step()
            if r != 'ok':
                return r
        return 'ok'

    def go_pose(p, clock):
        while True:
            clock.held += wait_release()
            r = run(lambda: nav.goToPose(pose_msg(nav, p)), clock)
            if r != 'held':
                return r

    def follow(pts, clock, label, stop_at=None, cut=None):
        """FollowPath (UTurn controller); after a hold, again from the path point nearest the robot.
        stop_at (x, y, yaw): stop as soon as the robot has passed that pose along its heading (the path runs a
        little further) — the 5 cm goal tolerance alone is missed with a few cm sideways error, and then the
        controller circles back to the goal behind it."""
        rest = pts
        passed = {'v': False}

        def check():
            me = where()
            if stop_at and me and not passed['v'] and math.hypot(me[0] - stop_at[0], me[1] - stop_at[1]) < 0.15 and \
                    (me[0] - stop_at[0]) * math.cos(stop_at[2]) + (me[1] - stop_at[1]) * math.sin(stop_at[2]) >= -0.005:
                passed['v'] = True
                nav.cancelTask()
            if cut and not passed['v'] and cut(me):       # e.g. the dashboard says: into the bay here
                passed['v'] = 'cut'
                nav.cancelTask()
        while True:
            clock.held += wait_release()
            me = where()
            if me:
                k = min(range(len(rest)), key=lambda i: math.hypot(rest[i][0] - me[0], rest[i][1] - me[1]))
                rest = rest[k:]
            check()
            if len(rest) < 2 or passed['v']:
                return 'cut' if passed['v'] == 'cut' else 'ok'
            r = run(lambda: nav.followPath(path_msg(nav, rest), controller_id='UTurn', goal_checker_id='general_goal_checker'), clock, tick=check)
            if passed['v']:
                return 'cut' if passed['v'] == 'cut' else 'ok'
            if r != 'held':
                return r
            print(f'  {label}: held on the path — waiting', flush=True)

    def back(dist, line_y, clock):
        """Back straight up `dist` m along the serving line (y = line_y), facing +x: FollowPath with the
        Reverse controller, so a heading error at the stop is corrected instead of drifting into a table."""
        me = where()
        if dist <= 0.005 or me is None:
            return 'ok'
        x0, x1 = me[0], me[0] - dist - 0.04             # a little past the lead start: the goal tolerance stops it short
        n = max(2, int(dist / 0.02))
        pts = [(x0 + (x1 - x0) * i / n, me[1] + (line_y - me[1]) * min(1.0, 3.0 * i / n), 0.0) for i in range(n + 1)]
        return run(lambda: nav.followPath(path_msg(nav, pts), controller_id='Reverse', goal_checker_id='general_goal_checker'), clock, interruptible=False)

    def exit_leg(e, k, clock):
        """U-turn exit after a serving stop. Returns (result, gave-way seconds)."""
        then_pts = [(poses[n]['x'], poses[n]['y']) for n in e['then']] + later_points(k)
        pocket = e['pocket']
        x_arc = e['arc_x']['inner']                      # half circle starts here (x of its centre)
        me = where()
        lead = [(me[0], me[1])] if me else []
        publish_route(lead + [(p[0], p[1]) for p in e['inner']] + then_pts, pocket)
        decide = time.monotonic() + 1.0                   # the dashboard sees the route (traffic ticks 0.25 s)...
        while time.monotonic() < decide:
            rclpy.spin_once(nav, timeout_sec=0.05)
        t0 = time.monotonic()
        while hold['v'] == 'wait':                        # ...and may say wait: the back-up is not interruptible
            rclpy.spin_once(nav, timeout_sec=0.1)         # (a 'yield:' may follow: then the outer lane)
        clock.held += time.monotonic() - t0
        backed = False
        if hold['v'] == 'backwait':                       # two robots in this aisle: back out of the way, then wait
            print('  backing out of the way, then waiting', flush=True)
            r = back(e['back'], e['line_y'], clock)
            if r != 'ok':
                return r, 0.0
            t0 = time.monotonic()
            while hold['v'] == 'backwait':
                rclpy.spin_once(nav, timeout_sec=0.1)
            clock.held += time.monotonic() - t0
            backed = True
        yielding = hold['v'].startswith('yield')
        if not backed:
            r = back(e['back_outer'] if yielding else e['back'], e['line_y'], clock)
            if r != 'ok':
                return r, 0.0
        yielding = yielding or hold['v'].startswith('yield')
        settle = time.monotonic() + 1.0                   # let the local costmap catch up after backing up
        while time.monotonic() < settle:
            rclpy.spin_once(nav, timeout_sec=0.05)
        gave = 0.0
        if not yielding:
            pts = e['inner']
            flag = {'on': True}

            def past_lead():                              # on the half circle: the pocket is no longer an option
                me = where()
                if flag['on'] and me and me[0] >= x_arc - 0.02:
                    flag['on'] = False
                    publish_route([(p[0], p[1]) for p in pts] + then_pts)
            retries = 2
            while True:
                t_start = time.monotonic()
                r = run(lambda: nav.followPath(path_msg(nav, pts), controller_id='UTurn', goal_checker_id='general_goal_checker'), clock, tick=past_lead)
                if r == 'failed' and retries and time.monotonic() - t_start < 3.0:
                    retries -= 1                          # refused at once (costmap still settling): once more
                    print('  U-turn path refused at once — retrying', flush=True)
                    for _ in range(20):
                        rclpy.spin_once(nav, timeout_sec=0.05)
                    me = where()
                    if me:
                        k2 = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - me[0], pts[i][1] - me[1]))
                        pts = pts[k2:]
                    continue
                if r != 'held':
                    break
                me = where()
                if hold['v'].startswith('yield') and me and me[0] < x_arc - 0.02:
                    yielding = True                       # still on the lead-in: take the outer lane
                    break
                t = time.monotonic()
                clock.held += wait_release()
                gave += time.monotonic() - t
                if me:
                    k2 = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - me[0], pts[i][1] - me[1]))
                    pts = pts[k2:]
                if len(pts) < 2:
                    r = 'ok'
                    break
            if not yielding:
                publish_route(then_pts)
                if r != 'ok':
                    return r, gave
        if yielding:
            arc = [p for p in e['outer_a'] if p[0] >= e['arc_x']['outer'] - 1e-3]
            me = where() or e['outer_a'][0]
            lead = [(me[0] + (arc[0][0] - me[0]) * i / 15, me[1] + (arc[0][1] - me[1]) * i / 15,
                     math.atan2(arc[0][1] - me[1], arc[0][0] - me[0])) for i in range(16)]
            print(f'  giving way in {pocket} (outer lane)', flush=True)
            publish_route([(p[0], p[1]) for p in lead + arc])
            way = lead + arc
            for attempt in range(3):
                t_start = time.monotonic()
                r = run(lambda: nav.followPath(path_msg(nav, way), controller_id='UTurn', goal_checker_id='general_goal_checker'), clock, interruptible=False)
                if r == 'ok' or time.monotonic() - t_start > 3.0:
                    break
                print('  outer lane refused at once (costmap settling) — retrying', flush=True)
                for _ in range(20):
                    rclpy.spin_once(nav, timeout_sec=0.05)
                me = where()
                if me:
                    k2 = min(range(len(way)), key=lambda i: math.hypot(way[i][0] - me[0], way[i][1] - me[1]))
                    way = way[k2:]
            if r != 'ok':
                return r, gave
            publish_route([(p[0], p[1]) for p in e['outer_b']] + then_pts)
            t = time.monotonic()
            clock.held += wait_release()
            gave += time.monotonic() - t
            r = follow(e['outer_b'], clock, 'outer lane')
            publish_route(then_pts)
            if r != 'ok':
                return r, gave
        if before_then['f']:
            before_then['f'](e)                          # service: wait here until the pickup zone ahead is free
        for n in e['then']:
            r = go(n, clock)
            if r != 'ok':
                return r, gave
        return 'ok', gave

    west = {n: poses[n] for n in ('loop_west_lo', 'loop_west_hi') if n in poses}
    before_then = {'f': None}

    def pick_pickup():
        """Pickup zones are not fixed per robot: the one on the side the robot comes out on (nearest in y).
        Not the other one: getting there turns at this side's aisle end, which sweeps this side's zone
        (~20 mm, a robot parked there is hit). If this side's zone is taken, wait until it is free."""
        zones = [n for n in poses if n.startswith('pickup_')]
        me = where()
        mine = min(zones, key=lambda n: abs(poses[n]['y'] - me[1]) if me else 0)
        t0, said = time.monotonic(), False
        while free_wait['v'] is not None and mine not in free_wait['v']:
            if not said:
                print(f'  {mine} is taken: waiting until it is free', flush=True)
                said = True
            rclpy.spin_once(nav, timeout_sec=0.1)
        if said:
            print(f'  {mine} free after {time.monotonic() - t0:.1f}s', flush=True)
        return mine

    def park(zone, clock):
        """Into a pickup zone facing east (ready to leave, tray under the arm): turn round at the west end of that zone's aisle,
        then back in along an S-curve. There is no room to turn inside the zone (tray, wall)."""
        z = poses[zone]
        if not west:
            return go(zone, clock)
        r = go_pose({'x': z['x'] + TURN_OUT, 'y': z['y'], 'yaw': 0.0}, clock)   # turn round just east of the zone
        if r != 'ok':
            return r
        me = where() or (z['x'] + TURN_OUT, z['y'], 0.0)
        n = max(4, int(math.hypot(me[0] - z['x'], me[1] - z['y']) / 0.02))
        pts = []
        for i in range(n + 1):
            t = i / n
            sm = t * t * (3 - 2 * t)
            pts.append((me[0] + (z['x'] - me[0]) * t, me[1] + (z['y'] - me[1]) * sm, 0.0))
        while True:
            clock.held += wait_release()
            r = run(lambda: nav.followPath(path_msg(nav, pts), controller_id='Reverse', goal_checker_id='general_goal_checker'), clock)
            if r != 'held':
                break
        me = where()
        if r != 'ok' and me and math.hypot(me[0] - z['x'], me[1] - z['y']) < 0.10 and abs(me[2]) < 0.45:
            r = 'ok'                                      # inside the zone (248 x 200), facing about east: parked
        return r

    rows, ok_all = [], True
    legs = []
    for name in a.stops:
        legs.append((name, 'goal', name))
        if name in exits:
            legs.append((f'exit_{name[6:]}', 'exit', exits[name]))
    if a.service and data.get('free'):
        service_free(a, data, nav, run, where, publish_route, hold)
        return
    if a.service and data.get('ring'):
        service_ring(a, data, nav, follow, run, where, ring_cmd, publish_route)
        return
    if a.service and data.get('oneway'):
        service_oneway(a, data, nav, follow, where, free_wait, publish_route)
        return
    if a.service:
        service(a, poses, data, nav, go, exit_leg, pick_pickup, park, leave_pickup, where, before_then, free_wait,
                publish_route)
        return
    if a.wait_load:
        loaded = {'v': None}
        nav.create_subscription(String, 'tray/loaded', lambda m: loaded.update(v=m.data), QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        print(f'  waiting for the drink (order {a.wait_load})', flush=True)
        t0 = time.monotonic()
        while True:
            rclpy.spin_once(nav, timeout_sec=0.05)
            try:
                if loaded['v'] and str(json.loads(loaded['v']).get('order')) == str(a.wait_load):
                    break
            except ValueError:
                pass
        print(f'  loaded after {time.monotonic() - t0:.1f}s — leaving now', flush=True)
    if a.load_first > 0:
        print(f'  loading ({a.load_first:.0f}s, arm)', flush=True)    # the arm puts the drink on the tray
        time.sleep(a.load_first)
    for k, (label, kind, what) in enumerate(legs):
        clock = Clock()
        if kind == 'goal' and what.startswith('pickup'):
            if what == 'pickup':
                what = pick_pickup()
            else:                                         # a named zone, e.g. moving pickup_2 -> pickup_1
                r = leave_pickup(clock, poses[what])
                if r != 'ok':
                    rows.append((what, 'FAILED', time.monotonic() - clock.t0, float('nan'), float('nan'), clock.held))
                    ok_all = False
                    print(f'{what:10s} FAILED (leaving the pickup zone)', flush=True)
                    continue
            p = poses[what]
            label = what
            print(f'  parking in {what} (free: {free_wait["v"]})', flush=True)
            publish_route([(p['x'], p['y'])] + later_points(k))
            r = park(what, clock)
            gave = clock.held
            if r == 'ok' and k + 1 < len(legs) and a.load > 0:
                print(f'  loading at {what} ({a.load:.0f}s, arm)', flush=True)   # the arm puts the drink on the tray
                time.sleep(a.load)
        elif kind == 'goal':
            p = poses[what]
            publish_route([(p['x'], p['y'])] + later_points(k))
            r = go(what, clock)
            gave = clock.held
        else:
            p = poses[what['then'][-1]]
            r, gave = exit_leg(what, k, clock)
            gave = max(gave, clock.held)
        for _ in range(5):
            rclpy.spin_once(nav, timeout_sec=0.05)
        m = truth.get('m')
        if m is None:
            err, yaw_err = float('nan'), float('nan')
        else:
            q = m.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            err = math.hypot(m.pose.position.x - p['x'], m.pose.position.y - p['y'])
            yaw_err = abs(math.degrees(math.atan2(math.sin(yaw - p['yaw']), math.cos(yaw - p['yaw']))))
        ok = r == 'ok'
        ok_all &= ok
        rows.append((label, 'OK' if ok else 'FAILED', time.monotonic() - clock.t0, err * 1000, yaw_err, gave))
        print(f'{label:10s} {rows[-1][1]:10s} {rows[-1][2]:5.1f}s  pos err {err * 1000:5.0f} mm  yaw err {yaw_err:4.1f}°'
              + (f'  (gave way {gave:.1f}s)' if gave else ''), flush=True)

    publish_route([])
    for _ in range(3):
        rclpy.spin_once(nav, timeout_sec=0.05)
    print('\n| stop | result | time (s) | position error (mm) | heading error (°) | gave way (s) |\n|---|---|---|---|---|---|')
    for r in rows:
        print(f'| {r[0]} | {r[1]} | {r[2]:.1f} | {r[3]:.0f} | {r[4]:.1f} | {r[5]:.1f} |')
    nav.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok_all else 1)


if __name__ == '__main__':
    main()
