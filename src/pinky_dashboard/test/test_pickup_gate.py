"""Pickup area, one robot at a time (free driving, ADR-04): who is held, per leg (2026-12-26)."""
import math

from pinky_dashboard.service import Service

POSES = {'front_pickup_1': {'x': 0.388, 'y': 0.38}, 'front_pickup_2': {'x': 0.388, 'y': 0.58}}


class Node:
    def __init__(self, name):
        self.robot, self.pose, self.hold, self.plan, self.route = {'name': name}, None, '', [], []

    def remaining_plan(self, pose, ahead=None):
        return self.plan

    def map_pose(self):
        return self.pose

    def set_hold(self, v):
        self.hold = v

    def note(self, *a):
        pass


def service():
    nodes = {'serving1': Node('서빙 1'), 'serving2': Node('서빙 2')}

    class Fleet:
        map = {'info': {'poses': POSES}}
        get = staticmethod(nodes.get)
    s = Service.__new__(Service)
    s.fleet, s.gate, s.gated, s.gate_skip, s.gate_state = Fleet(), None, {}, set(), None
    return s, nodes


def test_short_trip_does_not_keep_the_area():
    """serving2 leaves for T5 (never 0.45 m away) and comes straight back; serving1 left for T2 meanwhile"""
    s, n = service()
    n['serving2'].pose = (0.39, 0.58, 0)
    s.gate_tick({'serving1': {'state': 'idle', 'zone': 'pickup_1'}, 'serving2': {'state': 'to_table', 'zone': 'pickup_2'}})
    assert s.gate == 'serving2'
    n['serving1'].pose, n['serving2'].pose = (0.58, 0.615, 0), (0.69, 0.42, 0)   # serving1 at the T2 turn spot
    s.gate_tick({'serving1': {'state': 'to_table', 'zone': 'pickup_1'}, 'serving2': {'state': 'returning', 'zone': 'pickup_2'}})
    assert s.gate == 'serving1'                      # leaving first
    assert n['serving2'].hold == 'gate' and n['serving1'].hold == ''
    n['serving1'].pose = (0.85, 0.7, 0)              # in the T2 lane, out of the area
    s.gate_tick({'serving1': {'state': 'to_table', 'zone': 'pickup_1'}, 'serving2': {'state': 'returning', 'zone': 'pickup_2'}})
    assert s.gate == 'serving2' and n['serving2'].hold == ''


def test_leaving_robot_waits_while_the_other_comes_in():
    s, n = service()
    n['serving2'].pose = (0.40, 0.58, 0)
    s.gate_tick({'serving1': {'state': 'idle', 'zone': 'pickup_1'}, 'serving2': {'state': 'returning', 'zone': 'pickup_2'}})
    n['serving1'].pose = (0.19, 0.38, 0)             # parked at pickup_1, drink loaded
    s.gate_tick({'serving1': {'state': 'to_table', 'zone': 'pickup_1'}, 'serving2': {'state': 'returning', 'zone': 'pickup_2'}})
    assert s.gate == 'serving2' and n['serving1'].hold == 'gate'
    s.gate_tick({'serving1': {'state': 'to_table', 'zone': 'pickup_1'}, 'serving2': {'state': 'idle', 'zone': 'pickup_2'}})
    assert s.gate == 'serving1' and n['serving1'].hold == ''


def test_robot_at_t6_goes_home_before_the_one_it_blocks():
    """72-pair T3 -> T6 (2026-12-26): serving2 at serve_T6_v stands where serving1 turns in front of pickup_1.
    serving1 coming home waits outside; serving2 is never held there and goes home first."""
    s, n = service()
    n['serving2'].pose = (0.539, 0.342, 1.571)                 # serve_T6_v
    n['serving1'].pose = (0.70, 0.62, -2.5)                    # coming down from T3, 0.38 m from front_pickup_1
    s.gate_tick({'serving1': {'state': 'returning', 'zone': 'pickup_1'}, 'serving2': {'state': 'at_table', 'zone': 'pickup_2'}})
    assert n['serving1'].hold == 'gate' and n['serving2'].hold == ''
    s.gate_tick({'serving1': {'state': 'returning', 'zone': 'pickup_1'}, 'serving2': {'state': 'returning', 'zone': 'pickup_2'}})
    assert n['serving1'].hold == 'gate' and n['serving2'].hold == '' and s.gate == 'serving2'
    n['serving2'].pose = (0.188, 0.58, 0.0)                    # parked in pickup_2
    s.gate_tick({'serving1': {'state': 'returning', 'zone': 'pickup_1'}, 'serving2': {'state': 'idle', 'zone': 'pickup_2'}})
    assert n['serving1'].hold == ''


def test_not_blocked_when_the_other_is_far():
    s, n = service()
    n['serving2'].pose = (1.12, 0.80, 1.571)                   # serve_T3_v
    n['serving1'].pose = (0.60, 0.45, 3.0)
    s.gate_tick({'serving1': {'state': 'returning', 'zone': 'pickup_1'}, 'serving2': {'state': 'at_table', 'zone': 'pickup_2'}})
    assert n['serving1'].hold == ''


def near_service():
    s, n = service()
    s.fleet.map = {'info': {'poses': {**POSES, 'serve_T4_v': {'x': 1.115, 'y': 0.19}, 'serve_T5_v': {'x': 0.92, 'y': 0.342},
                                      'pickup_1': {'x': 0.188, 'y': 0.38}, 'pickup_2': {'x': 0.188, 'y': 0.58}}}}
    s.near_held = {}
    return s, n


def bumped():
    """real robots 2026-12-26: serving1 left for T4 first, serving2 for T5 10 s later; serving1 at the top of the
    T4 side lane, serving2 turning in front of T5 -> bumped"""
    s, n = near_service()
    n['serving1'].pose, n['serving2'].pose = (1.009, 0.599, -0.15), (0.886, 0.446, -1.861)
    s.open = {'serving1': {'start': 1000.0}, 'serving2': {'start': 1010.0}}
    robots = {'serving1': {'state': 'to_table', 'stop': 'serve_T4_v', 'zone': 'pickup_1'},
              'serving2': {'state': 'to_table', 'stop': 'serve_T5_v', 'zone': 'pickup_2'}}
    return s, n, robots


def test_two_moving_robots_too_close_the_one_that_left_later_stops():
    s, n, robots = bumped()
    s.near_tick(robots)
    assert n['serving2'].hold == 'near' and n['serving1'].hold == ''
    n['serving1'].pose = (1.115, 0.19, -1.571)                            # serving1 went down the T4 lane
    robots['serving1']['state'] = 'at_table'
    s.near_tick(robots)
    assert n['serving2'].hold == ''


def test_the_one_that_left_first_has_priority_whoever_is_closer():
    s, n, robots = bumped()
    s.open = {'serving1': {'start': 1010.0}, 'serving2': {'start': 1000.0}}
    s.near_tick(robots)
    assert n['serving1'].hold == 'near' and n['serving2'].hold == ''


def test_still_stuck_after_a_while_they_swap_once():
    s, n, robots = bumped()
    s.near_tick(robots)
    s.near_held['serving2'] = (s.near_held['serving2'][0] - 20.0, False)  # 20 s later, still touching
    s.near_tick(robots)
    assert n['serving1'].hold == 'near' and n['serving2'].hold == ''
    s.near_held['serving1'] = (s.near_held['serving1'][0] - 20.0, True)   # no swapping back and forth
    s.near_tick(robots)
    assert n['serving1'].hold == 'near'


def test_far_apart_nobody_stops():
    s, n = near_service()
    n['serving1'].pose, n['serving2'].pose = (1.0, 0.6, 0.0), (0.5, 0.3, 0.0)
    s.near_tick({'serving1': {'state': 'to_table', 'stop': 'serve_T4_v'}, 'serving2': {'state': 'returning', 'zone': 'pickup_2'}})
    assert n['serving1'].hold == '' and n['serving2'].hold == ''


def test_the_first_one_held_by_the_pickup_gate_lets_the_later_one_go():
    """real robots 2026-12-26: serving1 (left T4 first) waited for the pickup gate, serving2 waited for serving1"""
    s, n, robots = bumped()
    s.near_tick(robots)
    assert n['serving2'].hold == 'near'
    n['serving1'].hold = 'gate'
    s.near_tick(robots)
    assert n['serving2'].hold == '' and n['serving1'].hold == 'gate'
    s.near_tick(robots)
    assert n['serving2'].hold == ''


def line(a, b, step=0.05):
    n = max(1, int(math.dist(a, b) / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def crossing_t4_t5():
    """serving1 left first along the north aisle for the T4 side lane, serving2 30 s later along the middle for the
    T5 front: the T4 lane and the T5 front are 0.16 m apart (real robots bumped there twice, 2026-12-26)"""
    s, n = near_service()
    n['serving1'].pose, n['serving2'].pose = (0.70, 0.61, 0.0), (0.60, 0.44, 0.0)
    n['serving1'].plan = line((0.70, 0.61), (1.02, 0.61)) + line((1.02, 0.61), (1.115, 0.34))[1:]
    n['serving2'].plan = line((0.60, 0.44), (0.92, 0.44))
    s.open = {'serving1': {'start': 1000.0}, 'serving2': {'start': 1030.0}}
    robots = {'serving1': {'state': 'to_table', 'stop': 'serve_T4_v', 'zone': 'pickup_1'},
              'serving2': {'state': 'to_table', 'stop': 'serve_T5_v', 'zone': 'pickup_2'}}
    return s, n, robots


def test_paths_cross_the_later_one_waits_before_they_meet():
    s, n, robots = crossing_t4_t5()
    gap = math.dist(n['serving1'].pose[:2], n['serving2'].pose[:2])
    s.plan_tick(robots)
    assert gap > 0.19 and n['serving2'].hold == 'yield' and n['serving1'].hold == ''
    n['serving2'].plan = []                                               # stopped: no Nav2 plan
    s.plan_tick(robots)
    assert n['serving2'].hold == 'yield'                                  # serving1 still to come
    n['serving1'].pose = (1.115, 0.30, -1.571)                            # down the T4 lane
    n['serving1'].plan = line((1.115, 0.30), (1.115, 0.19))
    s.plan_tick(robots)
    assert n['serving2'].hold == 'yield'                                  # clear once: not yet (plans flicker)
    s.plan_tick(robots)
    assert n['serving2'].hold == ''


def test_side_by_side_same_way_both_keep_going():
    s, n, robots = crossing_t4_t5()
    n['serving1'].plan = line((0.70, 0.61), (1.30, 0.61))                 # both going east, 0.17 m apart
    n['serving2'].plan = line((0.60, 0.44), (1.20, 0.44))
    s.plan_tick(robots)
    assert n['serving1'].hold == '' and n['serving2'].hold == ''


def test_moving_apart_is_not_a_crossing():
    s, n, robots = crossing_t4_t5()
    n['serving1'].pose, n['serving2'].pose = (0.80, 0.61, 0.0), (0.80, 0.45, 3.14)
    n['serving1'].plan = line((0.80, 0.61), (1.30, 0.61))
    n['serving2'].plan = line((0.80, 0.45), (0.30, 0.45))
    s.plan_tick(robots)
    assert n['serving1'].hold == '' and n['serving2'].hold == ''


def test_first_one_stopped_by_the_gate_lets_the_waiting_one_go():
    s, n, robots = crossing_t4_t5()
    s.plan_tick(robots)
    assert n['serving2'].hold == 'yield'
    n['serving1'].hold = 'gate'
    s.plan_tick(robots)
    assert n['serving2'].hold == ''


def test_free_driving_path_from_traffic_route():
    """real robots: serve_tour drives with followPath, so there is no Nav2 'navigating' plan, only traffic/route"""
    s, n, robots = crossing_t4_t5()
    for r in ('serving1', 'serving2'):
        n[r].route, n[r].plan = [(0.2, 0.4)] + n[r].plan[::2], []         # path starts back at the pickup spot
    s.plan_tick(robots)
    assert n['serving2'].hold == 'yield' and n['serving1'].hold == ''


def person_service(monkeypatch):
    import numpy as np
    from pinky_dashboard import service as svc
    s, n = near_service()
    grid = np.full((100, 140), 255, np.uint8)                              # 1.4 x 1.0 m, 1 cm cells, all free
    s.fleet.map['grid'] = grid
    s.fleet.map['info'].update(resolution=0.01, origin=[0.0, 0.0], width=140, height=100)
    clock = {'t': 1000.0}
    monkeypatch.setattr(svc.time, 'time', lambda: clock['t'])
    for r in n.values():
        r.pts = []
        r.scan_points = (lambda node: lambda pose: node.pts)(r)
    n['serving1'].pose, n['serving2'].pose = (0.50, 0.44, 0.0), (0.19, 0.58, 0.0)
    n['serving1'].plan = line((0.50, 0.44), (0.92, 0.44))
    robots = {'serving1': {'state': 'to_table', 'stop': 'serve_T5_v'}, 'serving2': {'state': 'idle'}}
    figure = [(0.75 + dx, 0.44 + dy) for dx in (-0.02, -0.01, 0.0, 0.01, 0.02) for dy in (-0.01, 0.01)]
    return s, n, robots, clock, figure, grid


def test_person_on_the_path_stop_then_go_on_when_gone(monkeypatch):
    s, n, robots, clock, figure, _ = person_service(monkeypatch)
    n['serving1'].pts = figure
    s.person_tick(robots)
    assert n['serving1'].hold == ''                                        # seen once: not yet
    s.person_tick(robots)
    assert n['serving1'].hold == 'person'
    n['serving1'].plan, n['serving1'].pts = [], []                         # stopped (no plan), the figure taken away
    clock['t'] += 2.0
    s.person_tick(robots)
    assert n['serving1'].hold == '' and 'serving1' not in s.person


def test_person_still_there_after_5s_go_round_no_new_stop(monkeypatch):
    s, n, robots, clock, figure, _ = person_service(monkeypatch)
    n['serving1'].pts = figure
    s.person_tick(robots)
    s.person_tick(robots)
    n['serving1'].plan = []
    clock['t'] += 3.0
    s.person_tick(robots)
    assert n['serving1'].hold == 'person'                                  # 3 s: still waiting
    clock['t'] += 2.1
    s.person_tick(robots)
    assert n['serving1'].hold == '' and s.person['serving1']['phase'] == 'cool'
    n['serving1'].plan = line((0.50, 0.44), (0.92, 0.44))                  # the new path still passes close by
    clock['t'] += 1.0
    s.person_tick(robots)
    assert n['serving1'].hold == ''


def test_tables_and_the_other_robot_are_not_a_person(monkeypatch):
    s, n, robots, clock, figure, grid = person_service(monkeypatch)
    grid[100 - 1 - 44 - 3:100 - 1 - 44 + 4, 72:79] = 0                    # a table edge at (0.75, 0.44) on the map
    n['serving1'].pts = figure
    s.person_tick(robots)
    s.person_tick(robots)
    assert n['serving1'].hold == ''
    grid[:, :] = 255
    s._static = None
    n['serving2'].pose = (0.85, 0.44, 3.14)                               # the other robot there (pose 5 cm off)
    s.person_tick(robots)
    s.person_tick(robots)
    assert n['serving1'].hold == ''


def test_beside_the_path_is_not_in_the_way(monkeypatch):
    s, n, robots, clock, figure, _ = person_service(monkeypatch)
    n['serving1'].pts = [(x, y + 0.15) for x, y in figure]               # 15 cm to the side
    s.person_tick(robots)
    assert n['serving1'].hold == ''


def test_area_does_not_flip_between_leaving_and_returning():
    """real 2026-12-26 17:04: serving2 leaving for T4, serving1 back from T1 — each in the other's turning space"""
    s, n = service()
    n['serving2'].pose, n['serving1'].pose = (0.39, 0.58, 0.0), (0.75, 0.62, 3.1)
    robots = {'serving1': {'state': 'returning', 'zone': 'pickup_1'}, 'serving2': {'state': 'to_table', 'zone': 'pickup_2'}}
    s.gate_tick(robots)
    assert s.gate == 'serving2' and n['serving1'].hold == 'gate'
    n['serving1'].pose = (0.42, 0.42, 3.1)                     # serving1 crept into serving2's turning space
    s.gate_tick(robots)
    assert s.gate == 'serving2'                               # kept: no hand-over within GATE_KEEP_S


def test_robot_already_leaving_is_not_stopped_when_the_other_sets_off():
    """real 2026-12-26 17:18: serving1 left for T1 (0.4 m out), serving2 set off for T4 14 s later -> serving1 was held
    mid-way as 'blocked' and serving2 drove into it"""
    s, n = service()
    s.open = {'serving1': {'start': 1000.0}, 'serving2': {'start': 1014.0}}
    n['serving1'].pose, n['serving2'].pose = (0.45, 0.47, 0.8), (0.19, 0.58, 0.0)
    robots = {'serving1': {'state': 'to_table', 'zone': 'pickup_1'}, 'serving2': {'state': 'idle', 'zone': 'pickup_2'}}
    s.gate_tick(robots)
    assert s.gate == 'serving1'
    n['serving2'].pose = (0.24, 0.58, 0.0)                     # serving2 starts to move out
    robots['serving2']['state'] = 'to_table'
    s.gate_tick(robots)
    assert s.gate == 'serving1' and n['serving1'].hold == '' and n['serving2'].hold == 'gate'


def test_never_drive_into_a_robot_held_on_the_path():
    s, n, robots = crossing_t4_t5()
    n['serving1'].hold, n['serving1'].plan = 'gate', []                    # serving1 held, standing at (0.70, 0.61)
    n['serving2'].pose = (0.45, 0.55, 0.3)
    n['serving2'].plan = line((0.45, 0.55), (0.95, 0.65))                  # straight through serving1
    s.plan_tick(robots)
    assert n['serving2'].hold == 'yield'


def test_later_one_moves_aside_into_open_floor(monkeypatch):
    """2026-12-26 사용자: instead of standing in the way, the later robot drives into open floor and lets the other pass"""
    import math as m
    s, n, robots, clock, figure, grid = person_service(monkeypatch)
    s.open = {'serving1': {'start': 1000.0}, 'serving2': {'start': 1030.0}}
    sent = []
    n['serving2'].go_to = lambda name, pose, label: sent.append(pose)
    n['serving1'].pose, n['serving2'].pose = (0.40, 0.50, 0.0), (0.90, 0.50, 3.14)
    n['serving1'].plan = line((0.40, 0.50), (1.10, 0.50))                  # head-on along y = 0.50
    n['serving2'].route = line((0.90, 0.50), (0.30, 0.50))
    n['serving2'].plan = []
    robots = {'serving1': {'state': 'to_table'}, 'serving2': {'state': 'returning'}}
    s.yielded = {}
    s.plan_tick(robots)
    y = s.yielded['serving2']
    assert n['serving2'].hold == 'yield' and y['aside']
    spot = y['aside']
    assert min(m.dist(spot[:2], q) for q in s.path_of('serving1', 3.0)) >= 0.25
    assert m.dist(spot[:2], (0.90, 0.50)) <= 0.60


def test_no_going_round_while_the_other_robot_is_close(monkeypatch):
    """real 2026-12-26 17:53: after 5 s serving1 went round the 'person' and drove into serving2 next to it"""
    s, n, robots, clock, figure, _ = person_service(monkeypatch)
    n['serving1'].pts = figure
    s.person_tick(robots)
    s.person_tick(robots)
    assert n['serving1'].hold == 'person'
    n['serving1'].plan = []
    n['serving2'].pose = (0.55, 0.20, 1.57)                               # 0.25 m away, not on the path
    robots['serving2'] = {'state': 'to_table', 'stop': 'serve_T6_v'}
    clock['t'] += 6.0
    s.person_tick(robots)
    assert n['serving1'].hold == 'person'                                  # still waiting
    n['serving2'].pose = (0.19, 0.58, 0.0)                                # it went home
    robots['serving2'] = {'state': 'idle'}
    s.person_tick(robots)
    assert n['serving1'].hold == '' and s.person['serving1']['phase'] == 'cool'
