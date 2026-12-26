"""Pickup area, one robot at a time (free driving, ADR-04): who is held, per leg (2026-12-26)."""
from pinky_dashboard.service import Service

POSES = {'front_pickup_1': {'x': 0.388, 'y': 0.38}, 'front_pickup_2': {'x': 0.388, 'y': 0.58}}


class Node:
    def __init__(self, name):
        self.robot, self.pose, self.hold = {'name': name}, None, ''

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
