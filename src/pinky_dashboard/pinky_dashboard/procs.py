"""실행 탭: start / stop / watch the ROS processes of each robot (서빙 1 · 서빙 2).

Every process runs in the robot's ROS_DOMAIN_ID, in its own process group, so stop
reaches everything ros2 launch started: SIGINT (ros2 launch shuts down cleanly),
then SIGTERM, then SIGKILL. Output goes to a ring buffer for the page and to
<ws>/log/dashboard_sim|dashboard_real/<robot>_<item>.log (sim and real dashboards can run together).
"""
import collections
import os
import re
import pathlib
import shlex
import signal
import subprocess
import threading
import time

from . import calib_odom as odo

ANSI = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')
STOP_STEPS = ((signal.SIGINT, 10.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0))


# --------------------------------------------------------------------------- catalog
# kind: 'service' keeps running, 'task' runs to the end (exit 0 = success)
CATALOG = [
    {'id': 'sim', 'name': '시뮬레이션', 'kind': 'service', 'shared': True,
     'desc': 'MuJoCo 카페 하나에 두 로봇 모두 (서빙 1 · 서빙 2가 같이 켜지고 같이 꺼짐). 서로 라이다에 보이고 부딪힘. '
             '로봇마다 자기 domain으로 odom · scan · camera · ground_truth. 실물 bringup과 같이 못 켬.',
     'options': [{'key': 'viewer', 'label': 'MuJoCo 창', 'type': 'bool', 'default': True},
                 {'key': 'camera', 'label': '카메라', 'type': 'bool', 'default': True}]},
    {'id': 'bringup', 'name': '실물 bringup', 'kind': 'service',
     'desc': '로봇 라즈베리파이에서 SSH로 실행. 저장된 캘리브레이션 값(wheel_radius · wheel_separation)을 넣음.',
     'options': []},
    {'id': 'camera', 'name': '로봇 카메라', 'kind': 'service',
     'desc': '로봇 앞 카메라(라즈베리파이 CSI) → camera/image_raw/compressed (JPEG 640×480, 10 fps). '
             'scripts/robot/pi_camera_pub.py 를 SSH로 복사해 로봇에서 실행. 관제 카드에 보임.',
     'options': []},
    {'id': 'face', 'name': '얼굴 화면', 'kind': 'service',
     'desc': '앞 LCD: 기다릴 때 웃는 얼굴(happy), 테이블로 갈 때 테이블 번호 · LED 띠 = robots.yaml led 색. '
             'scripts/robot/pi_face.py 를 SSH로 복사해 로봇에서 실행 (service/state를 읽음).',
     'options': []},
    {'id': 'nav2', 'name': 'Nav2', 'kind': 'service',
     'desc': 'AMCL + 카페 지도 + 경로 계획. 초기 위치 = 로봇 start_pose. 시뮬이 켜져 있으면 시뮬 시간 사용.',
     'options': []},
    {'id': 'rviz', 'name': 'RViz', 'kind': 'service',
     'desc': '이 로봇의 domain에서 Nav2 화면 (지도 · 경로 · 라이다).', 'options': []},
    {'id': 'serve_tour', 'name': '서빙 투어', 'kind': 'task',
     'desc': '자유 주행 카페: 서빙 운영으로 돎 (자기 픽업존에서 대기 → 음료 올림 테이블 → 받음 · 60 s → 자기 픽업존). 정지 위치 목록은 예전 배치에서만. Nav2가 먼저 떠 있어야 함.',
     'options': [{'key': 'stops', 'label': '정지 위치 (비우면 전체)', 'type': 'text', 'default': '',
                  'placeholder': 'serve_T1 pickup serve_T2 pickup'}]},
]
ITEMS = {c['id']: c for c in CATALOG}
FLEET = 'fleet'          # owner of shared processes (one sim for every robot)


def key(robot_id, item):
    return (FLEET, item) if ITEMS.get(item, {}).get('shared') else (robot_id, item)


class Proc:
    def __init__(self, robot_id, item, cmd, env, log_path):
        self.robot_id, self.item, self.cmd = robot_id, item, cmd
        self.lines = collections.deque(maxlen=3000)
        self.seq = 0
        self.started = time.time()
        self.ended = None
        self.code = None
        self.stopping = False
        self.stopped_by_user = False
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log_path = log_path
        self.log = open(log_path, 'w', buffering=1)
        self.log.write(f'# {time.strftime("%Y-%m-%d %H:%M:%S")} {shlex.join(cmd)}\n')
        self.popen = subprocess.Popen(cmd, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, start_new_session=True, text=True,
                                      errors='replace', bufsize=1)
        self.pid = self.popen.pid
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.popen.stdout:
            line = ANSI.sub('', line.rstrip('\n'))
            self.lines.append(line)
            self.seq += 1
            self.log.write(line + '\n')
        self.code = self.popen.wait()
        self.ended = time.time()
        self.lines.append(f'[대시보드] 종료 코드 {self.code}')
        self.seq += 1
        self.log.write(f'# exit {self.code}\n')
        self.log.close()

    def alive(self):
        return self.popen.poll() is None

    def stop(self):
        if not self.alive() or self.stopping:
            return
        self.stopping = True
        self.stopped_by_user = True

        def run():
            for sig, wait in STOP_STEPS:
                try:
                    os.killpg(self.pid, sig)
                except ProcessLookupError:
                    break
                self.lines.append(f'[대시보드] {signal.Signals(sig).name} 보냄')
                self.seq += 1
                end = time.time() + wait
                while time.time() < end and self.alive():
                    time.sleep(0.1)
                if not self.alive():
                    break
            # stragglers in the group after the leader exited (e.g. bridge windows)
            try:
                os.killpg(self.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.stopping = False
        threading.Thread(target=run, daemon=True).start()

    def status(self):
        if self.alive():
            state = 'stopping' if self.stopping else 'running'
        elif self.stopped_by_user or self.code == 0:
            state = 'done' if self.code == 0 and not self.stopped_by_user else 'stopped'
        else:
            state = 'failed'
        return {
            'state': state, 'pid': self.pid, 'code': self.code, 'started': self.started,
            'uptime': (self.ended or time.time()) - self.started,
            'cmd': shlex.join(self.cmd), 'last': self.lines[-1] if self.lines else '',
            'log_path': self.log_path, 'seq': self.seq,
        }


class ProcessManager:
    def __init__(self, fleet, ws_dir):
        self.fleet = fleet
        self.ws = ws_dir
        self.procs = {}           # (robot_id, item) -> Proc
        self.lock = threading.Lock()

    # ------------------------------------------------------------------ commands
    def build(self, robot_id, item, options):
        node = self.fleet.get(robot_id)
        robot = node.robot
        pose = robot.get('start_pose', 'pickup_1')
        sim_on = self.running(robot_id, 'sim') or node.topic_alive('ground_truth')
        env = dict(os.environ, ROS_DOMAIN_ID=str(robot['domain_id']), PYTHONUNBUFFERED='1',
                   RCUTILS_COLORIZED_OUTPUT='0')
        opt = {o['key']: options.get(o['key'], o['default']) for o in ITEMS[item]['options']}
        if item == 'serve_tour':          # set by the dashboard itself (서빙 운영), not shown in the 실행 tab
            opt.update({k: options[k] for k in ('service', 'pickup_wait', 'load_first', 'wait_load') if k in options})
            # free-driving cafe: the old fixed-order tour parks in any free pickup, waits for nothing and knows no gate /
            # camera 받음 — on 2026-12-26 it put 서빙 1 into 서빙 2's spot and left 서빙 2 waiting mid-floor.
            # The 실행 tab's 서빙 투어 therefore runs 서빙 운영 here; a stop list is refused.
            svc = getattr(self.fleet, 'service', None)
            if svc is not None and svc.free and not opt.get('service'):
                if str(opt.get('stops') or '').strip():
                    raise RuntimeError('자유 주행 카페에서는 정해진 순서 투어를 쓰지 않습니다 — 서빙 운영(음료 올림으로 테이블 지정)을 쓰세요')
                opt['service'] = True
        sim_mode = getattr(self.fleet, 'sim_mode', False)
        if item == 'sim' and not sim_mode and any(r.robot.get('sim_domain_id', r.robot['domain_id']) != r.robot['domain_id']
                                                  for r in self.fleet.nodes.values()):
            raise RuntimeError('실물 모드(실물 로봇 도메인)에서는 시뮬을 켜지 않습니다 — 시뮬 명령이 실물 로봇을 움직임. '
                               '대시보드를 --sim 으로 다시 켜세요 (ros2 run pinky_dashboard dashboard --sim)')
        if item == 'bringup' and sim_mode:
            raise RuntimeError('시뮬 모드(--sim)에서는 실물 bringup을 하지 않습니다 — 대시보드를 --sim 없이 다시 켜세요')
        if item == 'sim':                 # one world, every robot; the bridge picks each robot's domain
            cmd = ['ros2', 'launch', 'pinky_serving_sim', 'cafe_sim_two.launch.py', f'robots:={self.fleet.robots_file}',
                   'nav:=false', f'viewer:={str(bool(opt["viewer"])).lower()}',
                   f'camera:={str(bool(opt["camera"])).lower()}']
        elif item == 'bringup':
            if not robot.get('ssh'):
                raise RuntimeError(f'{robot["name"]}: config/robots.yaml 에 ssh (예: pinky@192.168.0.11)가 없습니다')
            # a non-interactive ssh shell skips ~/.bashrc (it returns early), so set the ROS env here
            remote = ('source /opt/ros/jazzy/setup.bash; '
                      'source ~/pinky_pro/install/local_setup.bash; '
                      'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; '
                      '[ -f ~/cyclonedds.xml ] && export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml; '
                      f'export ROS_DOMAIN_ID={robot["domain_id"]}; '
                      + self.bringup_launch(node))
            # BatchMode: key login only, never a password prompt; -tt: closing ssh stops the remote launch
            cmd = ['ssh', '-tt', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', robot['ssh'],
                   f'bash -lc {shlex.quote(remote)}']
        elif item in ('camera', 'face'):
            if sim_mode:
                raise RuntimeError(f'{ITEMS[item]["name"]}은(는) 실물 모드에서만')
            if not robot.get('ssh'):
                raise RuntimeError(f'{robot["name"]}: config/robots.yaml 에 ssh 가 없습니다')
            src, dst, args = (('pi_camera_pub.py', 'pinky_serving_camera.py', '') if item == 'camera' else
                              ('pi_face.py', 'pinky_serving_face.py',
                               ' --rgb ' + ','.join(str(int(v)) for v in robot.get('led') or (255, 255, 255))))
            script = pathlib.Path(self.fleet.robots_file).resolve().parents[1] / 'scripts' / 'robot' / src
            remote = ('source /opt/ros/jazzy/setup.bash; [ -f ~/pinky_pro/install/setup.bash ] && source ~/pinky_pro/install/setup.bash; '
                      'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; '
                      '[ -f ~/cyclonedds.xml ] && export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml; '
                      f'export ROS_DOMAIN_ID={robot["domain_id"]}; exec python3 ~/{dst}{args}')
            ssh = ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5']
            cmd = ['bash', '-c', f'scp -q {" ".join(ssh)} {shlex.quote(str(script))} {robot["ssh"]}:{dst} && '
                   f'exec ssh -tt {" ".join(ssh)} {robot["ssh"]} {shlex.quote("bash -lc " + shlex.quote(remote))}']
        elif item == 'nav2':
            cmd = ['ros2', 'launch', 'pinky_serving_sim', 'cafe_nav.launch.py', f'start_pose:={pose}',
                   f'use_sim_time:={str(sim_on).lower()}']
            # the shared two-robot sim (multi_sim) spawns each robot with its start pose's yaw: AMCL takes the pose yaw
        elif item == 'rviz':
            cmd = ['ros2', 'launch', 'pinky_navigation', 'gz_nav2_view.launch.xml',
                   f'use_sim_time:={str(sim_on)}']
        elif item == 'serve_tour':
            cmd = ['ros2', 'run', 'pinky_serving_sim', 'serve_tour']
            stops = str(opt.get('stops') or '').split()
            if stops and not opt.get('service'):
                cmd += ['--stops'] + stops
            if opt.get('load_first'):                 # a fixed wait before leaving
                cmd += ['--load-first', str(float(opt['load_first']))]
            if opt.get('service'):                    # 서빙 운영: drinks decide where it goes (tray/loaded)
                cmd = ['ros2', 'run', 'pinky_serving_sim', 'serve_tour', '--service',
                       '--pickup-wait', str(float(opt.get('pickup_wait') or 60))]
                if str(robot.get('start_pose', '')).startswith('pickup_'):   # its own pickup spot (colour), wherever it stands now
                    cmd += ['--home', robot['start_pose']]
                stops = []
            if opt.get('wait_load'):                  # 주문 배정: leave when tray/loaded names this order
                cmd += ['--wait-load', str(opt['wait_load'])]
        else:
            raise KeyError(f'실행 항목 {item!r} 없음')
        return cmd, env

    @staticmethod
    def bringup_launch(node):
        saved = node.load_saved().get('odometry') or {}
        r = saved.get('wheel_radius', odo.DEFAULT_WHEEL_RADIUS)
        s = saved.get('wheel_separation', odo.DEFAULT_WHEEL_SEPARATION)
        return (f'ros2 launch pinky_bringup bringup_robot.launch.xml '
                f'wheel_radius:={r:.6f} wheel_separation:={s:.6f}')

    # ------------------------------------------------------------------ guards
    def check(self, robot_id, item):
        node = self.fleet.get(robot_id)
        name = node.robot['name']
        if self.running(robot_id, item):
            raise RuntimeError(f'{name} {ITEMS[item]["name"]}: 이미 실행 중입니다')
        if item == 'sim':                 # the shared world needs every robot's domain free
            for other in self.fleet.nodes.values():
                oname = other.robot['name']
                if self.running(other.robot['id'], 'bringup'):
                    raise RuntimeError(f'{oname}: 실물 bringup이 켜져 있어 시뮬을 켤 수 없습니다 (시뮬은 두 로봇 공용)')
                if other.topic_alive('odom'):
                    raise RuntimeError(f'{oname}: 이미 odom이 들어옵니다 (domain {other.robot["domain_id"]}에 다른 시뮬이나 '
                                       '실물 로봇이 있음). 그것을 먼저 끄세요')
        if item == 'bringup' and self.running(robot_id, 'sim'):
            raise RuntimeError(f'{name}: 시뮬이 켜져 있어 실물 bringup을 켤 수 없습니다 (같은 domain)')
        if item == 'serve_tour' and not self.running(robot_id, 'nav2'):
            raise RuntimeError(f'{name}: Nav2를 먼저 켜세요')

    # ------------------------------------------------------------------ actions
    def running(self, robot_id, item):
        p = self.procs.get(key(robot_id, item))
        return bool(p and p.alive())

    def start(self, robot_id, item, options=None):
        if item not in ITEMS:
            raise KeyError(f'실행 항목 {item!r} 없음')
        with self.lock:
            self.check(robot_id, item)
            cmd, env = self.build(robot_id, item, options or {})
            owner = key(robot_id, item)[0]
            # sim (8080) and real (8081) dashboards run side by side: separate folders, or one robot's log mixes both
            sub = 'dashboard_sim' if getattr(self.fleet, 'sim_mode', False) else 'dashboard_real'
            log_path = os.path.join(self.ws, 'log', sub, f'{owner}_{item}.log')
            proc = Proc(owner, item, cmd, env, log_path)
            self.procs[(owner, item)] = proc
        for node in self.affected(robot_id, item):
            node.note(f'실행: {ITEMS[item]["name"]} (pid {proc.pid}) — {shlex.join(cmd)}')
        return proc.status()

    def affected(self, robot_id, item):
        return list(self.fleet.nodes.values()) if key(robot_id, item)[0] == FLEET else [self.fleet.get(robot_id)]

    def stop(self, robot_id, item):
        p = self.procs.get(key(robot_id, item))
        if not p or not p.alive():
            raise RuntimeError(f'{ITEMS.get(item, {}).get("name", item)}: 실행 중이 아닙니다')
        p.stop()
        for node in self.affected(robot_id, item):
            node.note(f'정지: {ITEMS[item]["name"]} (pid {p.pid})')

    def stop_all(self, robot_id=None, wait=False):
        # one robot: its own processes only (the shared sim keeps running for the other robot)
        procs = [p for (rid, _), p in self.procs.items() if p.alive() and (robot_id is None or rid == robot_id)]
        for p in procs:
            p.stop()
        if wait:
            end = time.time() + sum(w for _, w in STOP_STEPS) + 1
            while time.time() < end and any(p.alive() for p in procs):
                time.sleep(0.1)
        return len(procs)

    def log(self, robot_id, item, after=0):
        p = self.procs.get(key(robot_id, item))
        if not p:
            return {'lines': [], 'seq': 0, 'status': None}
        seq, lines = p.seq, list(p.lines)
        new = seq - after                 # lines added since the client's last seq
        reset = after <= 0 or new < 0 or new > len(lines)
        if not reset:
            lines = lines[len(lines) - new:] if new else []
        return {'lines': lines, 'seq': seq, 'status': p.status(), 'reset': reset}

    def snapshot(self, robot_id):
        node = self.fleet.get(robot_id)
        out = {}
        for c in CATALOG:
            p = self.procs.get(key(robot_id, c['id']))
            st = p.status() if p else None
            if st is None or st['state'] not in ('running', 'stopping'):
                # started elsewhere (another terminal / the robot itself)?
                ext = {'sim': node.topic_alive('ground_truth'),
                       'bringup': node.topic_alive('odom') and not node.topic_alive('ground_truth')}.get(c['id'])
                if ext:
                    st = dict(st or {}, state='external')
            out[c['id']] = st
        out['_commands'] = {'bringup': (f'export ROS_DOMAIN_ID={node.robot["domain_id"]}; '
                                        + self.bringup_launch(node)),
                            'ssh': node.robot.get('ssh') or ''}
        return out
