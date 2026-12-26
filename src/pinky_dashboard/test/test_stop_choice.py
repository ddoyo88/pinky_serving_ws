"""Which serving stop the dashboard sends a robot to (free driving, 2026-12-24): 가로 serve_T first, 세로
serve_T_v when the other robot is in the way, None (wait) when neither is clear. Uses the live poses.yaml."""
import pathlib

import yaml

from pinky_dashboard.service import Service

POSES = yaml.safe_load((pathlib.Path(__file__).resolve().parents[2] / 'pinky_serving_sim' / 'config' / 'poses.yaml').read_text())


def service(other):
    class Fleet:
        order = ['serving1', 'serving2']
        map = {'info': {'serves': POSES['serves']}}
    s = Service.__new__(Service)
    s.fleet, s.free = Fleet(), POSES['free']
    states = {'serving1': {'state': 'idle', 'zone': 'pickup_1'}, 'serving2': other}
    s.state_of = lambda r: states.get(r, {})
    return s


def at(stop, zone='pickup_2'):
    return {'state': 'at_table', 'table': POSES['serves'][stop], 'stop': stop, 'zone': zone}


def test_both_home_leaves_room_for_the_other():
    """layout l (2026-12-26): T2 · T5 가로 not used (lane 41° steep); T1 · T6 세로 leave the neighbour's 세로 free"""
    s = service({'state': 'idle', 'zone': 'pickup_2'})
    assert [s.pick_stop('serving1', f'T{k}') for k in range(1, 7)] == \
        ['serve_T1_v', 'serve_T2_v', 'serve_T3_v', 'serve_T4_v', 'serve_T5_v', 'serve_T6_v']


def test_neighbours_both_go():
    """T1 → T2 / T6 → T5 pairs: the second robot does not wait for the first to come back"""
    assert service(at('serve_T1_v')).pick_stop('serving1', 'T2') == 'serve_T2_v'
    assert service(at('serve_T6_v')).pick_stop('serving1', 'T5') == 'serve_T5_v'


def test_neighbour_busy_takes_the_vertical_stop():
    assert service(at('serve_T2')).pick_stop('serving1', 'T3') == 'serve_T3_v'
    assert service(at('serve_T5')).pick_stop('serving1', 'T4') == 'serve_T4_v'


def test_no_clear_stop_waits():
    assert service(at('serve_T3')).pick_stop('serving1', 'T2') is None
    assert service(at('serve_T4')).pick_stop('serving1', 'T5') is None


def test_t1_blocks_the_other_pickup():
    """layout l: both T1 stops block pickup_2 — serving1 waits for T1 while serving2 is out"""
    assert service(at('serve_T4')).pick_stop('serving1', 'T1') is None


def test_far_tables_do_not_interfere():
    assert service(at('serve_T6')).pick_stop('serving1', 'T2') == 'serve_T2_v'
    assert service(at('serve_T1_v')).pick_stop('serving1', 'T4') == 'serve_T4_v'


def test_fixed_stops():
    """사용자 2026-12-26: T2 · T5 back in (세로), T3 · T4 alongside (옆면) whenever clear; on a clash with the other robot
    the 가로 stop (T2 · T5 가로 are too steep: none) — T2 + T4: T4 가로, T3 + T5: T3 가로, T3 + T4: only both 가로,
    T2 + T5: wait"""
    s = service({'state': 'idle', 'zone': 'pickup_2'})
    assert [s.stops_of(t) for t in ('T2', 'T3', 'T4', 'T5')] == \
        [['serve_T2_v'], ['serve_T3_v', 'serve_T3'], ['serve_T4_v', 'serve_T4'], ['serve_T5_v']]
    assert [s.pick_stop('serving1', t) for t in ('T2', 'T3', 'T4', 'T5')] == ['serve_T2_v', 'serve_T3_v', 'serve_T4_v', 'serve_T5_v']
    assert service(at('serve_T2_v')).pick_stop('serving1', 'T4') == 'serve_T4'
    assert service(at('serve_T5_v')).pick_stop('serving1', 'T3') == 'serve_T3'
    assert service(at('serve_T3')).pick_stop('serving1', 'T4') == 'serve_T4'
    assert service(at('serve_T4_v')).pick_stop('serving1', 'T3') is None
    assert service(at('serve_T2_v')).pick_stop('serving1', 'T5') is None


def test_t4_t5_clash_only_while_driving():
    """real 2026-12-26: T4 세로 x T5 세로 bumped while both drove; one standing at its stop is fine (T5 has no 가로 stop,
    so blocking it the whole time serving1 waited at T4 for the cup kept serving2 home)"""
    assert service(at('serve_T4_v')).pick_stop('serving1', 'T5') == 'serve_T5_v'
    going = dict(at('serve_T4_v'), state='to_table')
    assert service(going).pick_stop('serving1', 'T5') is None
    back = dict(at('serve_T4_v'), state='returning')
    assert service(back).pick_stop('serving1', 'T5') is None
