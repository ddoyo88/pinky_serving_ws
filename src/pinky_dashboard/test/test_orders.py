"""주문 자동 배정 rules (pinky_dashboard.orders.plan / sides), on the real poses.yaml."""
from pathlib import Path

import yaml

from pinky_dashboard.orders import plan, sides

_POSES = Path(__file__).resolve().parents[2] / 'pinky_serving_sim' / 'config' / 'poses.yaml'
_P = yaml.safe_load(_POSES.read_text())
_L = yaml.safe_load((_POSES.parent / 'cafe_layout.yaml').read_text())
SIDES = sides({'poses': _P['poses'], 'exits': _P.get('exits', {}), 'tables': list(_L['tables'])})
LO, HI = 'pickup_1', 'pickup_2'          # lower / upper aisle line


def idle(at):
    return {'at': at, 'busy': False, 'returning': None}


def test_sides_follow_the_aisles():
    # lower aisle (T3, T5 face up; T2 is served from below) -> U-turn -> leave by the upper aisle
    for t in ('T2', 'T3', 'T5'):
        assert SIDES[t] == (LO, HI)
    for t in ('T1', 'T4'):
        assert SIDES[t] == (HI, LO)


def test_robot_on_the_tables_side_goes_and_the_other_moves_out_of_its_way():
    acts = plan([{'id': 1, 'table': 'T3'}], {'a': idle(LO), 'b': idle(HI)}, SIDES)
    assert ('serve', 'a', 1, HI) in acts
    assert ('move', 'b', LO) in acts          # b sits where a comes back: moves to the zone a leaves


def test_two_orders_one_per_side_swap():
    acts = plan([{'id': 1, 'table': 'T3'}, {'id': 2, 'table': 'T1'}], {'a': idle(LO), 'b': idle(HI)}, SIDES)
    assert sorted(acts) == sorted([('serve', 'a', 1, HI), ('serve', 'b', 2, LO)])


def test_two_orders_same_side_one_at_a_time():
    acts = plan([{'id': 1, 'table': 'T3'}, {'id': 2, 'table': 'T5'}], {'a': idle(LO), 'b': idle(HI)}, SIDES)
    assert ('serve', 'a', 1, HI) in acts and ('move', 'b', LO) in acts
    assert not any(x[0] == 'serve' and x[2] == 2 for x in acts)


def test_cross_over_only_into_an_empty_zone():
    # only robot in the upper zone, order for the lower aisle, lower zone empty: it crosses and comes back
    assert plan([{'id': 1, 'table': 'T3'}], {'b': idle(HI)}, SIDES) == [('serve', 'b', 1, HI)]


def test_no_order_sent_where_another_robot_will_park():
    robots = {'a': idle(LO), 'b': {'at': None, 'busy': True, 'returning': HI}}   # b serving, coming back to HI
    assert plan([{'id': 1, 'table': 'T3'}], robots, SIDES) == []                 # a would also come back to HI
    assert plan([{'id': 2, 'table': 'T1'}], {'a': idle(HI), 'b': {'at': None, 'busy': True, 'returning': HI}},
                SIDES) == [('serve', 'a', 2, LO)]


def test_a_tour_started_by_hand_stops_auto_assignment():
    robots = {'a': idle(LO), 'b': {'at': None, 'busy': True, 'returning': None}}
    assert plan([{'id': 1, 'table': 'T3'}], robots, SIDES) == []


def test_a_robot_that_is_not_ready_keeps_its_zone():
    robots = {'a': idle(LO), 'b': {'at': None, 'busy': True, 'returning': HI}}    # b offline in HI
    assert plan([{'id': 1, 'table': 'T3'}], robots, SIDES) == []
    robots['b']['returning'] = ''                                                  # offline, not in a zone
    assert plan([{'id': 1, 'table': 'T3'}], robots, SIDES) == [('serve', 'a', 1, HI)]
