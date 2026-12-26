"""cafe_bridge: GO_PICKUP · DELIVER 를 서빙 운영 상태로 바꾸기 (가짜 대시보드)."""

import pytest

from cafe_common.errors import TaskFailed
from pinky_dashboard.cafe_bridge import Bridge, table_of


class FakeApi:
    """robots() 를 부를 때마다 script 의 다음 상태를 돌려준다 (마지막 것은 계속)."""

    def __init__(self, script):
        self.script, self.calls, self.i = script, [], 0

    def robots(self):
        s = self.script[min(self.i, len(self.script) - 1)]
        self.i += 1
        return s

    def service(self, **body):
        self.calls.append(body)
        if body.get('action') == 'loaded' and body.get('robot') == 'bad':
            raise RuntimeError('픽업존에서 기다리는 중이 아닙니다')


def idle(**kw):
    return {'running': True, 'state': 'idle', 'zone': kw.pop('zone', 'pickup_1'), **kw}


def make(script, **kw):
    t = [0.0]

    def sleep(dt):
        t[0] += dt
    return Bridge(FakeApi(script), log=lambda *_: None, clock=lambda: t[0], sleep=sleep, **kw)


NO = lambda: False  # noqa: E731
PICK = {'task_id': 'O1-PICKUP', 'order_id': 'O1', 'task': 'GO_PICKUP', 'location': 'LOC-HANDOFF-01'}
DELIVER = {'task_id': 'O1-DELIVER', 'order_id': 'O1', 'task': 'DELIVER', 'table': 'TABLE-03'}


def test_table_code():
    assert table_of('TABLE-01') == 'T1' and table_of('TABLE-06') == 'T6'


def test_pickup_then_deliver_taken():
    b = make([{'serving1': idle(), 'serving2': idle(zone='pickup_2')}] * 2 + [
        {'serving1': {'running': True, 'state': 'to_table', 'table': 'T3'}},
        {'serving1': {'running': True, 'state': 'at_table', 'table': 'T3'}},
        {'serving1': {'running': True, 'state': 'returning', 'table': 'T3', 'taken': True}}])
    assert b.go_pickup(PICK, NO)['detail'] == 'serving1 pickup_1'
    assert b.deliver(DELIVER, NO)['detail'] == 'serving1 T3'
    assert b.api.calls == [{'action': 'loaded', 'robot': 'serving1', 'table': 'T3'}]
    assert b.orders == {}


def test_two_orders_use_both_robots():
    b = make([{'serving1': idle(), 'serving2': idle(zone='pickup_2')}])
    b.go_pickup(PICK, NO)
    second = dict(PICK, task_id='O2-PICKUP', order_id='O2')
    assert b.go_pickup(second, NO)['detail'].startswith('serving2')


def test_pickup_starts_service_and_waits():
    off = {'serving1': {'running': False}, 'serving2': {'running': False}}
    going = {'serving1': {'running': True, 'state': 'moving'}, 'serving2': {'running': True, 'state': 'moving'}}
    b = make([off, going, going, {'serving1': going['serving1'], 'serving2': idle(zone='pickup_2')}])
    assert b.go_pickup(PICK, NO)['detail'].startswith('serving2')
    assert b.api.calls == [{'action': 'start'}]


def test_pickup_timeout():
    b = make([{'serving1': {'running': True, 'state': 'to_table'}}], pickup_timeout=5)
    with pytest.raises(TaskFailed) as e:
        b.go_pickup(PICK, NO)
    assert e.value.code == 'NO_ROBOT'


def test_not_taken_and_nav_failed():
    for last, code in (({'state': 'returning', 'table': 'T3', 'taken': False}, 'NOT_TAKEN'),
                       ({'state': 'failed', 'table': 'T3', 'note': 'could not reach'}, 'NAV_FAILED')):
        b = make([{'serving1': idle()}, {'serving1': idle()},
                  {'serving1': {'running': True, 'state': 'to_table', 'table': 'T3'}},
                  {'serving1': {'running': True, **last}}])
        b.go_pickup(PICK, NO)
        with pytest.raises(TaskFailed) as e:
            b.deliver(DELIVER, NO)
        assert e.value.code == code


def test_deliver_without_pickup_and_cancel():
    b = make([{'serving1': idle()}])
    with pytest.raises(TaskFailed) as e:
        b.deliver(DELIVER, NO)
    assert e.value.code == 'NOT_AT_PICKUP'
    b.go_pickup(PICK, NO)
    with pytest.raises(TaskFailed) as e:
        b.deliver(DELIVER, lambda: True)
    assert e.value.code == 'CANCELLED'
