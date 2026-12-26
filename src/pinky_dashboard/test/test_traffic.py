"""Conflict rules of the traffic manager (no ROS): head-on, crossing, following, driving apart."""
import math

import numpy as np

from pinky_dashboard.traffic import Traffic


# give-way pockets: positions from the last two-aisle loop layout (5 tables, 1370×960, kept as a fixture since the
# cafe went one-way on 2026-12-19); distances between the two robots stay physical (real robot size)
def _poses_file():
    import pathlib
    import yaml
    return yaml.safe_load((pathlib.Path(__file__).resolve().parent / 'fixtures' / 'poses_loop_5tables.yaml').read_text())


_P = _poses_file()['poses']
CX = _P['loop_corner_hi']['x']                       # loop corner x (east passage)
HI, LO = _P['loop_west_hi']['y'], _P['loop_west_lo']['y']          # top / bottom aisle centre lines
WEST = _P['loop_west_hi']['x']                       # west end of the loop exit
W1 = (_P['pickup_1']['x'], _P['pickup_1']['y'])
W2 = (_P['pickup_2']['x'], _P['pickup_2']['y'])
T2 = (_P['serve_T4']['x'], _P['serve_T4']['y'])   # the east table of the top row (T4)


class FakeNode:
    def __init__(self, pose, goal, state='navigating'):
        self.pose = pose
        self.nav = {'state': state}
        n = max(2, int(math.hypot(goal[0] - pose[0], goal[1] - pose[1]) / 0.025))
        self.plan = [(pose[0] + (goal[0] - pose[0]) * k / n, pose[1] + (goal[1] - pose[1]) * k / n) for k in range(n + 1)]

    def map_pose(self):
        return self.pose

    def remaining_plan(self, pose, ahead=None, route=False):
        out, length = [(pose[0], pose[1])], 0.0
        for a, b in zip(self.plan, self.plan[1:]):
            length += math.hypot(b[0] - a[0], b[1] - a[1])
            out.append(b)
            if ahead is not None and length >= ahead:
                break
        return out


def manager():
    return object.__new__(Traffic)      # no fleet, no thread: only the geometry


def test_head_on_in_aisle():
    a = FakeNode((CX - 0.1, HI, math.pi), (WEST, HI))      # westbound
    b = FakeNode((0.6, HI, 0.0), (T2[0], HI))              # eastbound, to serve T2
    assert manager().conflict(a, b)['kind'] == 'head-on'


def test_crossing_ahead_of_both():
    a = FakeNode(W1 + (0.0,), (0.75, HI))                  # pickup_1 -> top aisle mouth
    b = FakeNode(W2 + (0.0,), (0.75, LO))                  # pickup_2 -> bottom aisle mouth
    # pickup zones on the aisle lines, 460 mm apart: the two paths cross close to both robots (either kind
    # of meeting, as long as it is caught)
    assert manager().conflict(a, b)['kind'] in ('crossing', 'head-on')


def test_following_is_not_a_conflict():
    a = FakeNode((0.6, HI, 0.0), (1.4, HI))
    b = FakeNode((0.9, HI, 0.0), (1.5, HI))
    assert manager().conflict(a, b) is None


def test_driving_apart_is_not_a_conflict():
    # scenario 2 false alarm: one leaves the corner westwards, the other goes down the passage below it
    a = FakeNode((CX, HI, math.pi), (WEST, HI))
    b = FakeNode((CX, HI - 0.3, -math.pi / 2), (CX, LO))
    assert manager().conflict(a, b) is None


def test_idle_robot_is_ignored():
    a = FakeNode((CX - 0.1, HI, math.pi), (WEST, HI))
    b = FakeNode((0.6, HI, 0.0), (T2[0], HI), state='succeeded')
    assert manager().conflict(a, b) is None


def test_arc():
    from pinky_dashboard.traffic import _arc
    assert np.allclose(_arc(np.array([[0, 0], [3, 4], [3, 5]])), [0, 5, 6])


def chooser():
    import pathlib
    import yaml
    data = _poses_file()
    t = object.__new__(Traffic)
    t.spots, t.lanes, t.poses = data['yield'], data['lanes'], data['poses']
    return t


def test_meeting_in_top_aisle_inner_robot_takes_the_pocket():
    t = chooser()
    E = t.spots['yield_mid_hi']['entry'][0]                  # outer-lane entry on the top aisle line
    inner, outer = (E + 0.10, HI, math.pi), (E - 0.30, HI, 0.0)  # the inner one is nearer the entry
    a_yields, spot, lane = t.choose(outer, inner, (E - 0.10, HI))
    assert (a_yields, spot, lane) == (False, 'yield_mid_hi', 'aisle_hi')   # from the top aisle: the top entry


def test_meeting_in_east_passage_robot_nearer_the_pocket_yields():
    t = chooser()
    going_up, going_down = (CX, LO + 0.13, math.pi / 2), (CX, HI - 0.03, -math.pi / 2)
    # one pocket by the wall, entered from either aisle: the robot nearer an entry gives way there
    assert t.choose(going_up, going_down, (CX, (LO + HI) / 2)) == (False, 'yield_mid_hi', 'passage')


def test_meeting_on_open_west_side_further_robot_waits():
    t = chooser()
    # scenario 2: one comes west along the top aisle, the other crosses its mouth to pickup_2
    in_aisle, crossing = (1.2, HI, math.pi), (0.4, HI - 0.15, math.pi / 2)
    a_yields, spot, lane = t.choose(in_aisle, crossing, (0.35, HI + 0.02))
    assert (a_yields, spot, lane) == (True, None, None)


def test_this_run_robot1_at_corner_robot2_entering_top_aisle_from_west():
    # 서빙 1 at the top-right corner heading west, 서빙 2 coming from pickup_2 into the top aisle:
    # their closest points are at the aisle mouth (open), but they meet inside the aisle -> 서빙 1 (nearer the pocket) to yield_mid_hi
    t = chooser()
    a = FakeNode((CX - 0.06, HI - 0.02, math.pi), (WEST, HI))
    b = FakeNode((W2[0] + 0.12, W2[1] - 0.03, 0.0), (T2[0] + 0.04, HI))
    hit = t.conflict(a, b)
    assert hit and hit['lane'] == 'aisle_hi'
    a_yields, spot, lane = t.choose(a.map_pose(), b.map_pose(), hit['at'], hit['lane'])
    assert (a_yields, spot) == (True, 'yield_mid_hi')


def test_crossing_at_aisle_mouth_is_open_side():
    t = chooser()
    a = FakeNode((1.2, HI, math.pi), (WEST, HI))                 # west along the top aisle
    b = FakeNode((WEST, LO, math.pi), W2)                        # loop exit -> pickup_2
    hit = t.conflict(a, b)
    assert hit is None or hit['lane'] is None


def test_robot_turning_at_corner_with_next_stop_west_meets_robot_in_aisle():
    # 서빙 1 already turning at the top-right corner, the tour continues west along the top aisle; 서빙 2 comes
    # east along the top aisle -> head-on in the aisle. 서빙 2 (still before its U-turn, nearer the outer-lane
    # entry) gives way in the pocket by the wall; 서빙 1 cannot (it is on its half circle already)
    t = chooser()
    a = FakeNode((CX + 0.08, HI + 0.12, -2.1), (CX, HI))          # plan: last few cm to the corner
    a.route_rest = FakeNode((CX, HI, math.pi), (WEST, HI)).plan
    a.plan = a.plan + a.route_rest
    b = FakeNode((CX - 0.4, HI, 0.0), (T2[0], HI))                 # heading east to serve T2
    hit = t.conflict(a, b)
    assert hit and hit['lane'] == 'aisle_hi'
    assert t.choose(a.map_pose(), b.map_pose(), hit['at'], hit['lane'])[:2] == (False, 'yield_mid_hi')


def test_only_a_robot_that_can_still_take_the_pocket_gives_way_there():
    # serve_tour says which pocket each robot can still take (traffic/route "pocket"): on a U-turn exit,
    # before its half circle. The one that can goes there even if it is further from the entry.
    t = chooser()
    E = t.spots['yield_mid_hi']['entry'][0]
    near, far = (E + 0.05, HI, 0.0), (E - 0.30, LO, 0.0)        # near / far from the pocket entries
    assert t.choose(near, far, (CX, 0.6), 'passage', '', 'yield_mid')[:2] == (False, 'yield_mid')
    assert t.choose(near, far, (CX, 0.6), 'passage', 'yield_mid_hi', 'yield_mid')[:2] == (True, 'yield_mid_hi')
    # neither can: the one further from the meeting point waits where it is
    assert t.choose(near, far, (CX, 0.6), 'passage', '', '') == (False, None, None)


def test_dashboard_map_carries_traffic_data():
    # the live manager reads its traffic data from cafe_map, not from poses.yaml directly.
    # Current cafe (2026-12-24): free driving, two stops per table, conflicts worked out by generate
    import pathlib
    from pinky_dashboard import cafe_map
    info = cafe_map.load(pathlib.Path(__file__).resolve().parents[2] / 'pinky_serving_sim')['info']
    free = info['free']
    assert free and free['pickups'] == ['pickup_1', 'pickup_2']
    assert {f'serve_T{k}' for k in range(1, 7)} | {f'serve_T{k}_v' for k in range(1, 7)} <= set(info['serves'])
    assert free['conflicts'] and free['blocks'] and set(free['bad']) <= set(info['serves'])
    assert all(a in info['serves'] or a.startswith('pickup') for p in free['conflicts'] for a in p)


# ---------------------------------------------------------------- one-way loop (6-table cafe, 2026-12-19)
def _oneway():
    import pathlib
    import yaml
    # the one-way loop cafe (git 251befc, 2026-12-22): the live layout is free driving now, so a saved copy
    data = yaml.safe_load((pathlib.Path(__file__).resolve().parent / 'fixtures' / 'poses_oneway.yaml').read_text())
    return data['oneway'], data['poses']


class LoopNode:
    def __init__(self, rid, pose):
        self.robot = {'id': rid, 'name': rid}
        self.pose, self.traffic, self.hold_v = pose, None, ''
        self.nav, self.nav_target = {'state': 'idle'}, None

    def map_pose(self):
        return self.pose

    def set_hold(self, v):
        self.hold_v = v

    def note(self, *a):
        pass


def loop_manager():
    import collections
    ow, poses = _oneway()
    t = object.__new__(Traffic)
    P = np.array(ow['path'], float)
    S = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))))
    t.oneway, t.enabled, t.events = {'P': P, 'S': S, 'L': ow['length']}, True, collections.deque(maxlen=40)
    t.hold = lambda n, v: n.set_hold(v)
    t.poses = poses
    t.fleet = type('F', (), {'procs': type('P', (), {'running': staticmethod(lambda *a: True)})()})()
    return t, ow, poses


def _at(poses, name):
    p = poses[name]
    return (p['x'], p['y'], p['yaw'])


def test_oneway_robot_can_come_into_the_waiting_zone_behind_a_parked_one():
    t, ow, poses = loop_manager()
    a = LoopNode('a', _at(poses, 'pickup_1'))
    b = LoopNode('b', tuple(ow['path'][ow['stops']['wait_1'] - 5]))   # 0.1 m before the waiting zone
    t.follow_tick([a, b])
    assert b.hold_v == '' and a.hold_v == ''               # the waiting zone is meant to be 0.235 m behind


def test_oneway_held_then_released_when_the_gap_opens():
    t, ow, poses = loop_manager()
    k = ow['stops']['serve_T3']
    a = LoopNode('a', tuple(ow['path'][k]))
    b = LoopNode('b', tuple(ow['path'][k - 12]))
    t.follow_tick([a, b])
    assert b.hold_v == 'wait'
    a.pose = tuple(ow['path'][ow['stops']['serve_T6']])     # a moves on
    t.follow_tick([a, b])
    assert b.hold_v == '' and b.traffic is None


def test_oneway_behind_a_robot_serving_waits():
    t, ow, poses = loop_manager()
    k = ow['stops']['serve_T6']
    a = LoopNode('a', tuple(ow['path'][k]))                  # standing at T6
    b = LoopNode('b', tuple(ow['path'][k - 12]))             # ~0.24 m behind on the lower aisle
    t.follow_tick([a, b])
    assert b.hold_v == 'wait' and a.hold_v == ''


def test_oneway_other_aisle_is_not_close():
    t, ow, poses = loop_manager()
    a = LoopNode('a', tuple(ow['path'][ow['stops']['serve_T6']]))   # lower aisle
    b = LoopNode('b', tuple(ow['path'][ow['stops']['serve_T4']]))   # upper aisle, 0.4 m away in a straight line
    t.follow_tick([a, b])
    assert a.hold_v == '' and b.hold_v == ''
