"""서빙 운영: which tables need which pickup zone, and who moves out of the way (no ROS)."""
from pinky_dashboard.service import moves, sides

Z = ['pickup_1', 'pickup_2']


def info():
    p = lambda x, y: {'x': x, 'y': y, 'yaw': 0.0}  # noqa: E731
    return {'poses': {'pickup_1': p(0.22, 0.37), 'pickup_2': p(0.22, 0.83),
                      'serve_T1': p(0.84, 0.83), 'serve_T2': p(0.84, 0.37), 'serve_T2_up': p(0.84, 0.83),
                      'serve_T3': p(0.84, 0.37)},
            'serves': {'serve_T1': 'T1', 'serve_T2': 'T2', 'serve_T2_up': 'T2', 'serve_T3': 'T3'},
            'exits': {'serve_T1': {'then': ['pickup_1']}, 'serve_T3': {'then': ['pickup_2']}}}


def test_sides_two_sided_t2():
    s = sides(info())
    assert sorted(x[0] for x in s['T2']) == ['pickup_1', 'pickup_2']
    assert s['T1'] == [('pickup_2', 'pickup_1', 'serve_T1')]
    assert s['T3'] == [('pickup_1', 'pickup_2', 'serve_T3')]


def test_parked_robot_moves_for_returning_one():
    r = {'a': {'state': 'waiting_zone', 'zone': 'pickup_1'}, 'b': {'state': 'idle', 'zone': 'pickup_1'}}
    assert moves(r, Z) == [('b', 'pickup_2')]


def test_no_move_when_other_zone_held():
    r = {'a': {'state': 'waiting_zone', 'zone': 'pickup_1'}, 'b': {'state': 'idle', 'zone': 'pickup_1'},
         'c': {'state': 'idle', 'zone': 'pickup_2'}}
    assert moves(r, Z) == []


def test_busy_robot_is_not_moved():
    r = {'a': {'state': 'waiting_zone', 'zone': 'pickup_1'}, 'b': {'state': 'at_table', 'zone': None}}
    assert moves(r, Z) == []
    assert moves({'a': {'state': 'idle', 'zone': 'pickup_1'}, 'b': {'state': 'idle', 'zone': 'pickup_2'}}, Z) == []
