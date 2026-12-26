"""한 번에 시작: sim (or each real robot's bringup) -> Nav2 on both -> 서빙 운영 on both, each step waiting
until the previous one is up. One background sequence at a time; its steps are shown on the 실행 tab."""
import threading
import time

ODOM_WAIT = 90.0       # s: sim / bringup until odom comes in
NAV_WAIT = 120.0       # s: Nav2 until AMCL publishes a pose


class Startup:
    def __init__(self, fleet):
        self.fleet = fleet
        self.state = {'running': False, 'mode': None, 'steps': [], 'error': '', 'started': None, 'ended': None}
        self.cancel = threading.Event()
        self.lock = threading.Lock()

    def snapshot(self):
        with self.lock:
            return {**self.state, 'steps': [dict(s) for s in self.state['steps']]}

    def start(self, mode='sim'):
        if mode not in ('sim', 'real'):
            raise ValueError("mode: 'sim' 또는 'real'")
        with self.lock:
            if self.state['running']:
                raise RuntimeError('한 번에 시작이 이미 진행 중입니다')
            names = {'sim': '시뮬 (두 대 한 세상)', 'real': '실물 bringup (두 대)'}
            self.state = {'running': True, 'mode': mode, 'error': '', 'started': time.time(), 'ended': None,
                          'steps': [{'id': i, 'name': n, 'state': 'wait', 'note': ''} for i, n in
                                    (('base', names[mode]), ('nav2', 'Nav2 (두 대)'), ('service', '서빙 운영 (두 대)'))]}
        self.cancel.clear()
        threading.Thread(target=self.run, args=(mode,), daemon=True, name='startup').start()
        return self.snapshot()

    def stop(self):
        """Stop the sequence (if running) and everything the dashboard started."""
        self.cancel.set()
        return self.fleet.procs.stop_all()

    # ------------------------------------------------------------------ sequence
    def step(self, sid, state, note=''):
        with self.lock:
            for s in self.state['steps']:
                if s['id'] == sid:
                    s.update(state=state, note=note)

    def wait_for(self, check, timeout, sid, what):
        end = time.time() + timeout
        while time.time() < end:
            if self.cancel.is_set():
                raise RuntimeError('취소됨')
            missing = check()
            if not missing:
                return
            self.step(sid, 'run', f'{what} 기다림: {", ".join(missing)}')
            time.sleep(0.5)
        raise RuntimeError(f'{what} {timeout:.0f} s 안에 안 옴: {", ".join(check())}')

    def run(self, mode):
        procs, nodes = self.fleet.procs, self.fleet.nodes
        rids = list(self.fleet.order)
        name = lambda r: nodes[r].robot['name']  # noqa: E731
        try:
            # 1) the robots: one shared sim, or each robot's own bringup
            self.step('base', 'run')
            if mode == 'sim':
                if not procs.running(rids[0], 'sim') and not all(nodes[r].topic_alive('odom') for r in rids):
                    procs.start(rids[0], 'sim', {'viewer': True, 'camera': False})
            else:
                for r in rids:
                    if not procs.running(r, 'bringup'):
                        procs.start(r, 'bringup', {})
                    for extra, label in (('camera', '로봇 카메라'), ('face', '얼굴 화면')):   # 관제 카드 카메라 · 앞 LCD (2026-12-26)
                        if not procs.running(r, extra):
                            try:
                                procs.start(r, extra, {})
                            except Exception as error:           # noqa: BLE001 — neither is a reason to stop
                                nodes[r].note(f'{label}: {error}', 'warn')
            self.wait_for(lambda: [name(r) for r in rids if not nodes[r].topic_alive('odom')], ODOM_WAIT, 'base', 'odom')
            self.step('base', 'ok')
            # 2) Nav2 on each robot, until AMCL gives a pose
            self.step('nav2', 'run')
            for r in rids:
                if not procs.running(r, 'nav2'):
                    procs.start(r, 'nav2', {})
            self.wait_for(lambda: [name(r) for r in rids if nodes[r].rate('amcl').age() is None], NAV_WAIT, 'nav2', 'AMCL 위치')
            time.sleep(3.0)                       # costmaps / BT navigator activate right after AMCL
            if mode != 'sim':                     # the robot may not stand on its pickup spot: the overhead camera says where
                for r in rids:
                    for i in range(20):            # the RealSense drops out for a second now and then
                        try:
                            self.fleet.locator.apply(r)
                            break
                        except Exception as error:     # noqa: BLE001 — not calibrated / not seen: keep the start pose
                            if i == 19:
                                nodes[r].note(f'상부 카메라로 위치 못 잡음 (시작 위치 그대로): {error}', 'warn')
                            time.sleep(0.5)
                time.sleep(2.0)
            self.step('nav2', 'ok')
            # 3) 서빙 운영: each robot waits in its pickup zone for a drink
            self.step('service', 'run')
            for r in rids:
                if not procs.running(r, 'serve_tour'):
                    self.fleet.service.start(r)
            self.wait_for(lambda: [name(r) for r in rids                 # one-way loop: one waits in the waiting zone
                                   if self.fleet.service.state_of(r).get('state') not in ('idle', 'queued')],
                          60.0, 'service', '픽업존 대기')
            self.step('service', 'ok')
        except Exception as error:
            with self.lock:
                self.state['error'] = str(error)
                for s in self.state['steps']:
                    if s['state'] == 'run':
                        s.update(state='bad', note=str(error))
        finally:
            with self.lock:
                self.state.update(running=False, ended=time.time())
