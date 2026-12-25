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
    """가로 first, except T1 · T5: 가로 shuts both stops of T2 · T6, 세로 leaves T2 · T6 세로 (2026-12-25)"""
    s = service({'state': 'idle', 'zone': 'pickup_2'})
    assert [s.pick_stop('serving1', f'T{k}') for k in range(1, 7)] == \
        ['serve_T1_v', 'serve_T2', 'serve_T3', 'serve_T4', 'serve_T5_v', 'serve_T6']


def test_t1_then_t2_both_go():
    """T1 → T2 pair: the second robot no longer waits for the first to come back"""
    assert service(at('serve_T1_v')).pick_stop('serving1', 'T2') == 'serve_T2_v'
    assert service(at('serve_T5_v')).pick_stop('serving1', 'T6') == 'serve_T6_v'


def test_neighbour_busy_takes_the_vertical_stop():
    assert service(at('serve_T2')).pick_stop('serving1', 'T3') == 'serve_T3_v'
    assert service(at('serve_T6')).pick_stop('serving1', 'T4') == 'serve_T4_v'


def test_no_clear_stop_waits():
    assert service(at('serve_T3')).pick_stop('serving1', 'T2') is None
    assert service(at('serve_T1')).pick_stop('serving1', 'T1') is None


def test_far_tables_do_not_interfere():
    assert service(at('serve_T4')).pick_stop('serving1', 'T3') == 'serve_T3'
    assert service(at('serve_T5')).pick_stop('serving1', 'T2') == 'serve_T2'
