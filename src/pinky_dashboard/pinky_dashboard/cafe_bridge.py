"""CafeOS ↔ 핑키 서빙: cafe_interfaces 의 /cafe/serving/task (GO_PICKUP · DELIVER) 를 대시보드 서빙 운영으로 잇는다.

    ros2 run pinky_dashboard cafe_bridge --ros-args -p url:=http://localhost:8081

- 이 노드는 CafeOS 와 같은 ROS_DOMAIN_ID 에서 돈다. 로봇(37 · 38)과는 대시보드 HTTP API 로만 말한다.
- 액션은 하나(/cafe/serving/task)지만 로봇은 2대: GO_PICKUP 때 자기 픽업 자리에서 기다리는(idle) 로봇 하나를
  고르고 그 주문(order_id)에 묶는다. DELIVER 는 묶인 로봇에게 음료 올림(loaded)을 보낸다.
- GO_PICKUP 성공 = 그 로봇이 자기 픽업 자리에 서 있음 (서빙 운영이 꺼져 있으면 켜고 기다린다).
- DELIVER 성공 = 테이블에 도착해 받음(상부 카메라 · 버튼)이 확인되어 돌아가기 시작함.
  못 가면 NAV_FAILED, 기다려도 안 가져가면 NOT_TAKEN (음료를 싣고 돌아온다).
"""

import json
import time
import urllib.error
import urllib.request

from cafe_common.errors import TaskFailed

PICKUP_TIMEOUT_S = 300.0
DELIVER_TIMEOUT_S = 600.0
POLL_S = 0.5


def table_of(code):
    """TABLE-03 -> T3 (cafe_layout.yaml 의 테이블 이름)."""
    try:
        return f'T{int(code.rsplit("-", 1)[1])}'
    except (IndexError, ValueError):
        raise TaskFailed('INVALID_FIELD', f'table: {code}')


class Dashboard:
    """대시보드 HTTP API (pinky_dashboard server.py)."""

    def __init__(self, url):
        self.url = url.rstrip('/')

    def robots(self):
        with urllib.request.urlopen(self.url + '/api/state', timeout=5) as r:
            return json.load(r)['fleet']['service']['robots']

    def service(self, **body):
        req = urllib.request.Request(self.url + '/api/service', data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return json.load(r).get('result')
        except urllib.error.HTTPError as e:
            try:
                msg = json.load(e).get('error')
            except ValueError:
                msg = str(e)
            raise RuntimeError(msg)


class Bridge:
    """GO_PICKUP · DELIVER 를 서빙 운영 상태(service/state)로 바꾼다. ROS 없이 시험할 수 있다."""

    def __init__(self, api, log=print, clock=time.monotonic, sleep=time.sleep,
                 pickup_timeout=PICKUP_TIMEOUT_S, deliver_timeout=DELIVER_TIMEOUT_S):
        self.api, self.log, self.clock, self.sleep = api, log, clock, sleep
        self.pickup_timeout, self.deliver_timeout = pickup_timeout, deliver_timeout
        self.orders = {}       # order_id -> robot id (GO_PICKUP 에서 묶고 DELIVER 가 끝나면 푼다)
        self.used = {}         # robot id -> 마지막으로 고른 시각 (번갈아 쓰기)

    def robots(self):
        try:
            return self.api.robots()
        except Exception as e:
            raise TaskFailed('DASHBOARD_NOT_FOUND', str(e))

    def wait(self, timeout, cancelled):
        start = self.clock()
        while True:
            if cancelled():
                raise TaskFailed('CANCELLED')
            if self.clock() - start > timeout:
                return False
            yield self.robots()
            self.sleep(POLL_S)

    def go_pickup(self, goal, cancelled):
        oid = goal['order_id']
        if oid in self.orders:                 # 같은 주문을 다시 부름: 이미 고른 로봇
            return {'detail': self.orders[oid]}
        started = False
        for robots in self.wait(self.pickup_timeout, cancelled):
            if not started and not any(r.get('running') for r in robots.values()):
                self.log('서빙 운영이 꺼져 있어 켭니다')
                try:
                    self.api.service(action='start')
                except Exception as e:
                    raise TaskFailed('SERVING_START_FAILED', str(e))
                started = True
            busy = set(self.orders.values())
            free = [rid for rid, r in robots.items()
                    if r.get('running') and r.get('state') == 'idle' and rid not in busy]
            if free:
                rid = min(free, key=lambda r: self.used.get(r, 0.0))
                self.orders[oid], self.used[rid] = rid, self.clock()
                self.log(f'{oid}: {rid} ({robots[rid].get("zone")}) 픽업 자리에서 대기')
                return {'detail': f'{rid} {robots[rid].get("zone") or ""}'.strip()}
        raise TaskFailed('NO_ROBOT', f'{self.pickup_timeout:.0f} s 동안 픽업 자리에 빈 로봇이 없음')

    def deliver(self, goal, cancelled):
        oid = goal['order_id']
        rid = self.orders.get(oid)
        if rid is None:
            raise TaskFailed('NOT_AT_PICKUP', f'{oid}: GO_PICKUP 으로 고른 로봇이 없음')
        table = table_of(goal['table'])
        try:
            self.api.service(action='loaded', robot=rid, table=table)
        except Exception as e:
            raise TaskFailed('SERVING_REFUSED', str(e))
        self.log(f'{oid}: {rid} → {table}')
        left = False
        try:
            for robots in self.wait(self.deliver_timeout, cancelled):
                r = robots.get(rid) or {}
                s = r.get('state')
                if not r.get('running'):
                    raise TaskFailed('SERVING_STOPPED', f'{rid}: 서빙 운영이 꺼짐')
                if s not in ('idle', None):
                    left = True
                if s == 'failed' and r.get('table') == table and not r.get('taken'):
                    raise TaskFailed('NAV_FAILED', r.get('note') or f'{table}에 가지 못함')
                if s == 'returning':
                    if r.get('taken'):
                        return {'detail': f'{rid} {table}'}
                    raise TaskFailed('NOT_TAKEN', f'{table}에서 음료를 가져가지 않아 싣고 돌아옴')
                if s == 'idle' and left:       # returning 을 두 번 사이에 놓침
                    raise TaskFailed('NOT_CONFIRMED', f'{rid}: 돌아왔지만 받음을 확인하지 못함')
            raise TaskFailed('DELIVER_TIMEOUT', f'{self.deliver_timeout:.0f} s')
        finally:
            self.orders.pop(oid, None)


def main():
    import rclpy
    from cafe_common import names
    from cafe_common.task_server import TaskServerNode, spin

    class PinkyServing(TaskServerNode):
        def __init__(self):
            super().__init__('pinky_serving', names.SERVING_TASK, names.SERVING_STATUS, names.SERVING_TASKS)
            url = self.declare_parameter('url', 'http://localhost:8081').value
            self.bridge = Bridge(Dashboard(url), log=self.get_logger().info,
                                 pickup_timeout=self.declare_parameter('pickup_timeout', PICKUP_TIMEOUT_S).value,
                                 deliver_timeout=self.declare_parameter('deliver_timeout', DELIVER_TIMEOUT_S).value)
            self.get_logger().info(f'{names.SERVING_TASK} ↔ 대시보드 {url}')

        def execute_task(self, goal, feedback, cancelled):
            if goal['task'] == names.GO_PICKUP:
                return self.bridge.go_pickup(goal, cancelled)
            return self.bridge.deliver(goal, cancelled)

    rclpy.init()
    spin(PinkyServing())
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
