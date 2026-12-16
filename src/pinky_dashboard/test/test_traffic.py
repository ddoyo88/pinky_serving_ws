"""Conflict rules of the traffic manager (no ROS): head-on, crossing, following, driving apart."""
import math

import numpy as np

from pinky_dashboard.traffic import Traffic


# positions below were written for the old 2400×1800 floor; the cafe is the same layout scaled to
# 1800×1200 (x × 0.75, y × 2/3), so every test position is scaled the same way
SX, SY = 0.75, 2 / 3


class FakeNode:
    def __init__(self, pose, goal, state='navigating'):
        pose = (pose[0] * SX, pose[1] * SY) + tuple(pose[2:])
        goal = (goal[0] * SX, goal[1] * SY)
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


AISLE = 1.245


def test_head_on_in_aisle():
    a = FakeNode((2.0, AISLE, math.pi), (0.6, AISLE))      # westbound
    b = FakeNode((1.0, AISLE, 0.0), (1.8, AISLE))          # eastbound, to serve T2
    assert manager().conflict(a, b)['kind'] == 'head-on'


def test_crossing_ahead_of_both():
    a = FakeNode((0.3, 0.45, 0.0), (1.2, 1.25))            # waiting_1 -> top aisle
    b = FakeNode((0.3, 1.35, 0.0), (1.2, 0.55))            # waiting_2 -> bottom aisle
    assert manager().conflict(a, b)['kind'] == 'crossing'


def test_following_is_not_a_conflict():
    a = FakeNode((0.8, AISLE, 0.0), (1.9, AISLE))
    b = FakeNode((1.3, AISLE, 0.0), (2.0, AISLE))
    assert manager().conflict(a, b) is None


def test_driving_apart_is_not_a_conflict():
    # scenario 2 false alarm: one leaves the corner westwards, the other goes down the passage below it
    a = FakeNode((2.081, AISLE, math.pi), (0.6, AISLE))
    b = FakeNode((2.081, AISLE - 0.3, -math.pi / 2), (2.081, 0.555))
    assert manager().conflict(a, b) is None


def test_idle_robot_is_ignored():
    a = FakeNode((2.0, AISLE, math.pi), (0.6, AISLE))
    b = FakeNode((1.0, AISLE, 0.0), (1.8, AISLE), state='succeeded')
    assert manager().conflict(a, b) is None


def test_arc():
    from pinky_dashboard.traffic import _arc
    assert np.allclose(_arc(np.array([[0, 0], [3, 4], [3, 5]])), [0, 5, 6])


def chooser():
    import pathlib
    import yaml
    data = yaml.safe_load((pathlib.Path(__file__).resolve().parents[2] / 'pinky_serving_sim' / 'config' / 'poses.yaml').read_text())
    t = object.__new__(Traffic)
    t.spots, t.lanes, t.poses = data['yield'], data['lanes'], data['poses']
    return t


def test_meeting_in_top_aisle_inner_robot_takes_t2_pocket():
    t = chooser()
    inner, outer = (2.0, AISLE, math.pi), (1.0, AISLE, 0.0)
    a_yields, spot, lane = t.choose(outer, inner, (1.5, AISLE))
    assert (a_yields, spot, lane) == (False, 'yield_T2', 'aisle_hi')


def test_meeting_in_east_passage_uses_nearer_pocket():
    t = chooser()
    going_up, going_down = (2.081, 0.75, math.pi / 2), (2.081, 1.15, -math.pi / 2)
    assert t.choose(going_up, going_down, (2.081, 0.95)) == (False, 'yield_T2', 'passage')


def test_meeting_on_open_west_side_further_robot_waits():
    t = chooser()
    # scenario 2: one comes west along the top aisle, the other crosses its mouth to waiting_2
    in_aisle, crossing = (1.6, AISLE, math.pi), (0.55, 1.0, math.pi / 2)
    a_yields, spot, lane = t.choose(in_aisle, crossing, (0.5, 1.2))
    assert (a_yields, spot, lane) == (True, None, None)


def test_this_run_robot1_at_corner_robot2_entering_top_aisle_from_west():
    # 서빙 1 at the top-right corner heading west, 서빙 2 coming from waiting_2 into the top aisle:
    # their closest points are at the aisle mouth (open), but they meet inside the aisle -> 서빙 1 to yield_T2
    t = chooser()
    a = FakeNode((2.02, 1.21, math.pi), (0.6, AISLE))
    b = FakeNode((0.45, 1.3, 0.0), (1.79, AISLE))
    hit = t.conflict(a, b)
    assert hit and hit['lane'] == 'aisle_hi'
    a_yields, spot, lane = t.choose(a.map_pose(), b.map_pose(), hit['at'], hit['lane'])
    assert (a_yields, spot) == (True, 'yield_T2')


def test_crossing_at_aisle_mouth_is_open_side():
    t = chooser()
    a = FakeNode((1.6, AISLE, math.pi), (0.594, AISLE))          # west along the top aisle
    b = FakeNode((0.594, 0.555, math.pi), (0.264, 1.35))          # loop exit -> waiting_2
    hit = t.conflict(a, b)
    assert hit is None or hit['lane'] is None


def test_robot_turning_at_corner_with_next_stop_west_meets_robot_in_aisle():
    # this run: 서빙 1 turning at the top-right corner, its Nav2 plan nearly done, the tour continues west
    # along the top aisle; 서빙 2 just served T2 and heads east -> passage meeting, 서빙 1 takes yield_T2
    t = chooser()
    a = FakeNode((2.16, 1.2, -2.1), (2.081, AISLE))               # plan: last few cm to the corner
    a.route_rest = FakeNode((2.081, AISLE, math.pi), (0.594, AISLE)).plan
    a.plan = a.plan + a.route_rest
    b = FakeNode((1.79, 1.343, 0.0), (2.081, 1.343))
    hit = t.conflict(a, b)
    assert hit and hit['lane'] == 'aisle_hi'
    assert t.choose(a.map_pose(), b.map_pose(), hit['at'], hit['lane'])[:2] == (True, 'yield_T2')


def test_dashboard_map_carries_traffic_data():
    # the live manager reads pockets and lanes from cafe_map, not from poses.yaml directly
    import pathlib
    from pinky_dashboard import cafe_map
    info = cafe_map.load(pathlib.Path(__file__).resolve().parents[2] / 'pinky_serving_sim')['info']
    assert set(info['yield']) == {'yield_T2', 'yield_T4'}
    assert set(info['lanes']) == {'aisle_lo', 'aisle_hi', 'passage'}
