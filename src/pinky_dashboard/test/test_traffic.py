"""교통 정리 (no ROS): one robot in the aisle at a time, the other waits at its gate by the entrance."""
import collections
import math
import pathlib
import threading

import yaml

from pinky_dashboard import traffic as traffic_mod
from pinky_dashboard.traffic import Traffic

SIM = pathlib.Path(__file__).resolve().parents[2] / 'pinky_serving_sim'
DATA = yaml.safe_load((SIM / 'config' / 'poses.yaml').read_text())
P = {k: (v['x'], v['y'], v['yaw']) for k, v in DATA['poses'].items()}


class FakeNode:
    def __init__(self, rid, waiting, pose, goal=None):
        self.robot = {'id': rid, 'name': rid, 'waiting': waiting}
        self.pose = pose
        self.traffic = None
        self.route = []
        self.hold = ''
        self.sent = []
        self.nav_target = None
        self.drive(goal)

    def drive(self, goal, state='navigating'):
        self.goal = goal
        self.nav = {'state': state if goal else 'idle', 'goal': goal, 'target_label': None}

    def map_pose(self):
        return self.pose

    def remaining_plan(self, pose, ahead=None, route=False):
        if not self.goal or self.nav['state'] != 'navigating':
            return [(pose[0], pose[1])]
        # Nav2-like: to the aisle mouth, then along the centre line (the only way into the aisle)
        pts, way = [(pose[0], pose[1])], [(pose[0], pose[1])]
        if self.goal[0] > 0.72 and pose[0] < 0.72:
            way.append(P['aisle_mouth'][:2])
        way.append(self.goal[:2])
        length = 0.0
        for a, b in zip(way, way[1:]):
            n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
            for k in range(1, n + 1):
                q = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                length += math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1])
                pts.append(q)
                if ahead is not None and length >= ahead:
                    return pts
        return pts

    def note(self, text, level='info'):
        pass

    def set_hold(self, h):
        self.hold = h

    def cancel_all_goals(self):
        self.nav['state'] = 'canceled'

    def go_to(self, target, goal, label):
        self.sent.append(target)
        self.drive(goal)


class FakeFleet:
    def __init__(self, nodes):
        self.nodes = {n.robot['id']: n for n in nodes}
        self.procs = type('P', (), {'running': staticmethod(lambda rid, item: False)})()


def manager(nodes):
    t = object.__new__(Traffic)          # no map loading, no thread
    t.fleet = FakeFleet(nodes)
    t.aisle = DATA['lanes']['aisle']
    t.gates = DATA['gates']
    t.poses = DATA['poses']
    t.enabled = True
    t.owner = None
    t.events = collections.deque(maxlen=40)
    t.lock = threading.Lock()
    return t


def setup_module():
    traffic_mod.time.sleep = lambda s: None   # send_to_gate pauses between hold / cancel / goal


def test_layout_has_one_aisle_and_two_gates():
    assert set(DATA['gates']) == {'gate_1', 'gate_2'}
    x0, y0, x1, y1 = DATA['lanes']['aisle']
    assert 0.5 < y1 - y0 < 0.6                  # 560 mm: one robot turns, two cannot pass
    for g in DATA['gates'].values():           # gates sit west of the aisle, clear of a robot on the centre line
        gx0, gy0, gx1, gy1 = g['rect']
        assert gx1 < x0
        assert gy1 < (y0 + y1) / 2 - 0.0775 or gy0 > (y0 + y1) / 2 + 0.0775


def test_geometry():
    t = manager([])
    assert t.in_aisle(P['serve_T2']) and t.in_aisle(P['serve_T1'])     # T1/T4 stop is just inside the mouth
    assert not t.in_aisle(P['gate_1']) and not t.in_aisle(P['waiting_1']) and not t.in_aisle(P['pickup'])
    assert t.path_enters([(0.3, 0.6), (1.0, 0.6)])
    assert not t.path_enters([(0.3, 0.25), (0.3, 0.95)])
    # a trip to T1/T4 stops just west of the aisle rectangle: it still counts as going in
    assert P['serve_T1'][0] < DATA['lanes']['aisle'][0]
    assert t.path_enters([(0.3, 0.6), P['serve_T1'][:2]])


def test_trip_to_t1_waits_too():
    a = FakeNode('s1', 'waiting_1', P['waiting_1'], P['serve_T1'])
    b = FakeNode('s2', 'waiting_2', P['serve_T6'], P['waiting_2'])     # coming out of the aisle
    t = manager([a, b])
    t.tick()
    assert t.owner is b and a.traffic['role'] == 'gate' and a.sent == ['gate_1']


def test_gate_follows_waiting_zone():
    a, b = FakeNode('s1', 'waiting_1', P['waiting_1']), FakeNode('s2', 'waiting_2', P['waiting_2'])
    t = manager([a, b])
    assert (t.gate_of(a), t.gate_of(b)) == ('gate_1', 'gate_2')


def test_second_robot_waits_at_its_gate_then_enters():
    a = FakeNode('s1', 'waiting_1', P['pickup'], P['serve_T3'])
    b = FakeNode('s2', 'waiting_2', P['waiting_2'], P['serve_T2'])
    a.pose = (0.62, 0.6, 0.0)                  # 서빙 1 at the mouth, 서빙 2 still in its zone
    t = manager([a, b])
    t.tick()
    assert t.owner is a and a.traffic['role'] == 'owner'
    assert b.traffic['role'] == 'gate' and b.traffic['gate'] == 'gate_2'
    assert b.hold == 'gate:gate_2' and b.sent == ['gate_2']
    # 서빙 2 reaches its gate; 서빙 1 serves T3 and is still inside
    b.pose, b.nav['state'] = P['gate_2'], 'succeeded'
    a.pose = P['serve_T3']
    b.traffic['since'] -= 2
    t.tick()
    assert b.traffic['phase'] == 'at_gate' and t.owner is a
    # 서빙 1 leaves for its waiting zone: once out, 서빙 2 gets the aisle and is released
    a.pose = (0.3, 0.3, math.pi)
    a.drive(P['waiting_1'])
    t.tick()
    assert t.owner is a                         # out for less than RELEASE: still the owner
    a.traffic['_out'] -= 2
    t.tick()
    assert t.owner is b and b.traffic['role'] == 'owner' and b.hold == ''


def test_owner_kept_while_turning_inside():
    a = FakeNode('s1', 'waiting_1', P['serve_T2'], None)    # standing at its stop (serving)
    b = FakeNode('s2', 'waiting_2', P['waiting_2'], P['serve_T6'])
    t = manager([a, b])
    t.tick()
    assert t.owner is a                         # inside counts even when not driving
    assert b.traffic['role'] == 'gate'


def test_nearest_to_entrance_goes_first():
    a = FakeNode('s1', 'waiting_1', P['waiting_1'], P['serve_T3'])
    b = FakeNode('s2', 'waiting_2', (0.55, 0.75, 0.0), P['serve_T2'])
    t = manager([a, b])
    t.tick()
    assert t.owner is b and a.traffic['role'] == 'gate'


def test_robots_outside_do_not_wait():
    a = FakeNode('s1', 'waiting_1', P['serve_T2'], P['waiting_1'])   # coming out
    b = FakeNode('s2', 'waiting_2', P['waiting_2'], P['pickup'])     # going to pickup, not into the aisle
    t = manager([a, b])
    t.tick()
    assert b.traffic is None and b.sent == []


def test_disable_releases_waiting_robot():
    a = FakeNode('s1', 'waiting_1', (0.62, 0.6, 0.0), P['serve_T3'])
    b = FakeNode('s2', 'waiting_2', P['waiting_2'], P['serve_T2'])
    t = manager([a, b])
    t.tick()
    assert b.hold
    t.set_enabled(False)
    assert b.hold == '' and b.traffic is None and t.owner is None


def test_dashboard_map_carries_traffic_data():
    # the live manager reads the aisle and gates from cafe_map, not from poses.yaml directly
    from pinky_dashboard import cafe_map
    info = cafe_map.load(SIM)['info']
    assert set(info['gates']) == {'gate_1', 'gate_2'}
    assert 'aisle' in info['lanes']
