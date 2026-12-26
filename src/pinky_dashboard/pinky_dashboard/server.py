"""Pinky dashboard web server: one page for launch, monitoring, commands and calibration
of every serving robot listed in config/robots.yaml (서빙 1, 서빙 2).

Standard library only (http.server): JSON API, Server-Sent Events for live state,
multipart MJPEG for the camera. Each robot gets its own rclpy Context (its own
ROS_DOMAIN_ID) and executor thread.

    ros2 run pinky_dashboard dashboard            # http://localhost:8080
"""
import argparse
import json
import math
import mimetypes
import os
import pathlib
import signal
import threading
import time
import traceback
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from . import cafe_map
from .service import Service
from .startup import Startup
from .overhead import OverheadCameras
from .cup_watch import CupWatch
from .marker_pose import Locator
from .procs import CATALOG, ProcessManager
from .ros_node import RobotNode
from .traffic import Traffic

FLEET = None
WEB_DIR = None


STRIP = 0.40   # m east of the pickup zones: a robot here (not parked) uses the strip in front of both


class Fleet:
    """One RobotNode per robot, each in its own Context (domain) with its own executor."""

    def __init__(self, robots, data_dir, ros_args, ws_dir, robots_file=None, overhead=True):
        ids = [r['id'] for r in robots]
        if len(set(ids)) != len(ids):
            raise ValueError(f'robot id가 겹칩니다: {ids}')
        self.order = ids
        self.robots_file = str(robots_file or pathlib.Path(ws_dir) / 'config' / 'robots.yaml')
        self.colors_file, self.colors_stamp = pathlib.Path(ws_dir) / 'config' / 'robots.yaml', None
        self.nodes, self.contexts, self.executors = {}, [], []
        for robot in robots:
            robot.setdefault('domain_id', int(os.environ.get('ROS_DOMAIN_ID', 0)))
            context = Context()
            # our own SIGINT/SIGTERM handler stops the HTTP server (rclpy's would leave it running)
            rclpy.init(args=ros_args, context=context, domain_id=int(robot['domain_id']),
                       signal_handler_options=SignalHandlerOptions.NO)
            node = RobotNode(robot, os.path.join(data_dir, robot['id']), context)
            executor = MultiThreadedExecutor(num_threads=4, context=context)
            executor.add_node(node)
            threading.Thread(target=executor.spin, daemon=True, name=robot['id']).start()
            self.nodes[robot['id']] = node
            self.contexts.append(context)
            self.executors.append(executor)
        self.procs = ProcessManager(self, str(ws_dir))
        self.map, self.map_stamp = None, None
        self.refresh_map()
        self.traffic = Traffic(self)
        self.data_dir = data_dir
        self.service = Service(self)
        self.startup = Startup(self)
        # the ceiling camera is a real USB device: only one dashboard may open it. A sim dashboard running next to
        # the real one (8080 + 8081, 2026-12-26) took turns with it and both streams kept dropping -> off in --sim
        self.overhead = OverheadCameras(pathlib.Path(ws_dir) / 'config' / ('overhead_cameras.yaml' if overhead else '-'),
                                        layout=lambda: self.map['info'] if self.map else None)
        # 받음 by the ceiling camera (cup from the tray onto the table, 2026-12-26): the first camera with a pose
        cam = next((c for c in self.overhead.cams.values() if c.pose), None)
        self.cups = CupWatch(self, cam) if cam else None
        # 상부 카메라로 위치 잡기 (robot markers -> /initialpose, 2026-12-26)
        self.locator = Locator(self, cam, os.path.join(data_dir, 'markers.yaml'))
        poses = self.map['info']['poses'] if self.map else {}
        for node in self.nodes.values():
            p = poses.get(node.robot.get('start_pose', 'pickup_1'))
            if p:
                node.start_pose = (p['x'], p['y'], p['yaw'])

    def refresh_colors(self):
        """관제 색 (robots.yaml color) without a restart: re-read when the file changes (2026-12-26)."""
        try:
            stamp = self.colors_file.stat().st_mtime
            if stamp == self.colors_stamp:
                return
            self.colors_stamp = stamp
            for r in (yaml.safe_load(self.colors_file.read_text()) or {}).get('robots', []):
                node = self.nodes.get(r.get('id'))
                if node and r.get('color'):
                    node.robot['color'] = r['color']
        except (OSError, yaml.YAMLError, AttributeError):
            pass

    def refresh_map(self):
        """(Re)load the cafe map when its files changed (`generate` after a layout edit): the 관제 page
        reloads it when map_version changes, no dashboard restart needed."""
        stamp = cafe_map.stamp()
        if stamp == self.map_stamp:
            return
        try:
            self.map = cafe_map.load()
            self.map['info']['version'] = stamp
        except Exception as error:      # the page still works without the map
            self.map = None
            print(f'[pinky_dashboard] 카페 지도 없음: {error}')
        self.map_stamp = stamp

    def get(self, robot_id):
        if robot_id not in self.nodes:
            raise KeyError(f'로봇 {robot_id!r} 없음 (config/robots.yaml: {", ".join(self.order)})')
        return self.nodes[robot_id]

    def ok(self):
        return any(c.ok() for c in self.contexts)

    def snapshot(self, detail=None, view=None):
        """All robots; trial paths only for the robot shown in detail (or all when None),
        map trail / plan / lidar only for the 관제 view."""
        robots = []
        for rid in self.order:
            snap = self.nodes[rid].snapshot(monitor=view == 'monitor')
            if detail and rid != detail:
                for t in snap['odometry']['trials']:
                    t['path'] = t['gt_path'] = []
                if snap['odometry']['active']:
                    snap['odometry']['active']['path'] = snap['odometry']['active']['gt_path'] = []
            snap['procs'] = self.procs.snapshot(rid)
            robots.append(snap)
        fleet = self.fleet_state(robots)
        fleet['traffic'] = self.traffic.state()
        fleet['service'] = self.service.state()
        fleet['startup'] = self.startup.snapshot()
        fleet['overhead'] = self.overhead.state()
        fleet['cups'] = self.cups.state() if self.cups else {}
        fleet['locate'] = self.locator.state()
        self.refresh_colors()
        self.refresh_map()
        return {'time': time.time(), 'robots': robots, 'catalog': CATALOG, 'fleet': fleet,
                'map_version': self.map_stamp}

    @staticmethod
    def fleet_state(robots):
        """Distances between robots on the map (same cafe in reality, even if the sims are separate)."""
        pairs = []
        for i, a in enumerate(robots):
            for b in robots[i + 1:]:
                pa, pb = a['monitor']['pose'], b['monitor']['pose']
                if pa and pb:
                    pairs.append({'a': a['id'], 'b': b['id'], 'distance': math.hypot(pa[0] - pb[0], pa[1] - pb[1])})
        return {'pairs': pairs, 'min_distance': min((p['distance'] for p in pairs), default=None)}

    # ---------------------------------------------------------------- 명령: pickup
    def zone(self, name):
        for z in (self.map['info']['zones'] if self.map else []):
            if z['name'] == name:
                return z['rect']
        return None

    def pickup_zones(self):
        return sorted(z['name'] for z in (self.map['info']['zones'] if self.map else []) if z['name'].startswith('pickup_'))

    def waiting_at_aisle_end(self, other, p):
        """Standing at its aisle's west end (loop_west_*) waiting for its own pickup zone (서빙 운영, claim set):
        it holds only that zone (claim), not the strip. Two robots back at once each wait there — counting them
        as 'in front of the zones' made each wait for the other for ever (1370×960 cafe, TC-29)."""
        svc = getattr(other, 'service', None) or {}
        if other.nav.get('state') == 'navigating' or not svc.get('claim') or svc.get('state') not in ('returning', 'waiting_zone'):
            return False
        v, w = getattr(other, 'odom_twist', (0.0, 0.0))
        if abs(v) > 0.01 or abs(w) > 0.05:
            return False
        poses = self.map['info']['poses'] if self.map else {}
        return any(n.startswith('loop_west') and math.hypot(p[0] - q['x'], p[1] - q['y']) < 0.08 for n, q in poses.items())

    def free_pickup(self, node):
        """Pickup zones not taken by another robot (standing in it, or its goal / tour ends there).
        Pickup zones are not fixed per robot: a robot parks in whichever is free (the side it comes out on)."""
        if self.map and (self.map['info'].get('oneway') or self.map['info'].get('ring')):
            return self.free_pickup_oneway(node)
        free = []
        rects = [self.zone(n) for n in self.pickup_zones()]
        inside = lambda p, r, m=0.05: p and r and r[0] - m <= p[0] <= r[2] + m and r[1] - m <= p[1] <= r[3] + m  # noqa: E731
        strip_x = max((r[2] for r in rects if r), default=0.0) + STRIP
        for other in self.nodes.values():
            p = other.map_pose()
            if other is not node and p and p[0] < strip_x and not any(inside(p, r) for r in rects) \
                    and not self.waiting_at_aisle_end(other, p):
                return []         # moving in front of the zones (leaving, crossing, backing in): every zone waits
        for name in self.pickup_zones():
            r = self.zone(name)
            taken = False
            for other in self.nodes.values():
                if other is node or not r:
                    continue
                pts = [other.map_pose()]
                g = other.nav.get('goal') if other.nav.get('state') == 'navigating' else None
                pts.append(g)
                route = getattr(other, 'route', None)
                pts.append(route[-1] if route else None)
                if any(p and r[0] - 0.05 <= p[0] <= r[2] + 0.05 and r[1] - 0.05 <= p[1] <= r[3] + 0.05 for p in pts):
                    taken = True
                svc = getattr(other, 'service', None) or {}    # 서빙 운영: on its way back to this zone
                if svc.get('claim') == name and svc.get('state') in ('returning', 'moving') \
                        and self.procs.running(other.robot['id'], 'serve_tour'):
                    taken = True
            if not taken:
                free.append(name)
        return free

    def free_pickup_oneway(self, node):
        """One-way loop: the pickup zone is free when no other robot stands in it or is driving into it
        (from the waiting zone). Leaving it, a robot is out once its pose has left the zone rectangle."""
        free = []
        for name in self.pickup_zones():
            r = self.zone(name)
            taken = False
            for other in self.nodes.values():
                if other is node or not r:
                    continue
                p = other.map_pose()
                if p and r[0] - 0.03 <= p[0] <= r[2] + 0.03 and r[1] - 0.03 <= p[1] <= r[3] + 0.03:
                    taken = True
                svc = getattr(other, 'service', None) or {}
                if svc.get('claim') == name and svc.get('state') == 'moving' \
                        and self.procs.running(other.robot['id'], 'serve_tour'):
                    taken = True
            if not taken:
                free.append(name)
        return free

    def command(self, robot_id, target):
        """Send a robot to the nearest free pickup zone (under the arm), or to a named pose."""
        node = self.get(robot_id)
        name = node.robot['name']
        poses = self.map['info']['poses'] if self.map else {}
        if target == 'pickup':
            free = self.free_pickup(node)
            if not free:
                raise RuntimeError('빈 픽업존이 없습니다')
            me = node.map_pose()
            place = min(free, key=lambda n: abs(poses[n]['y'] - me[1]) if me and n in poses else 0)
        elif target in poses:
            place = target
        else:
            raise ValueError(f'목적지 {target!r} 없음 (pickup 또는 poses.yaml 이름)')
        label = '픽업 ' + place.rsplit('_', 1)[-1] if place.startswith('pickup_') else place
        if place not in poses:
            raise RuntimeError(f'poses.yaml 에 {place} 가 없습니다 (generate 다시 실행)')
        if not node.topic_alive('odom'):
            raise RuntimeError(f'{name}: 연결되어 있지 않습니다')
        if node.trial and node.trial['state'] in ('running', 'settling'):
            raise RuntimeError(f'{name}: 캘리브레이션 시험 중입니다')
        if self.procs.running(robot_id, 'serve_tour'):
            raise RuntimeError(f'{name}: 서빙 투어가 Nav2를 쓰는 중입니다 (실행 탭에서 정지)')
        if self.traffic.busy(node):
            raise RuntimeError(f'{name}: 교통 정리(양보) 중입니다 — 끝나면 다시 보내세요')
        pose = poses[place]
        return node.go_to(place, (pose['x'], pose['y'], pose['yaw']), label)

    def service_action(self, b):
        """서빙 운영: start / stop (serve_tour --service), loaded / taken (simulator stand-ins), clear (records)."""
        a, rid = b.get('action'), b.get('robot')
        rids = [rid] if rid else list(self.order)
        if a == 'start':
            return [self.service.start(r, float(b.get('pickup_wait') or 60)) for r in rids
                    if not self.procs.running(r, 'serve_tour')]
        if a == 'stop':
            return [self.service.stop(r) for r in rids if self.procs.running(r, 'serve_tour')]
        if a == 'loaded':
            return self.service.loaded(rid, str(b.get('table', '')))
        if a == 'taken':
            return self.service.taken(rid)
        if a == 'retry':
            return self.service.retry(rid)
        if a == 'home':
            todo = rids if rid else [r for r in rids if self.service.state_of(r).get('state') != 'idle']   # both: skip the one waiting
            return [self.service.home(r, float(b.get('pickup_wait') or 60), delay=10.0 * i) for i, r in enumerate(todo)]
        if a == 'clear':
            return self.service.clear()
        if a == 'reset_stats':
            return self.service.reset_stats()
        raise ValueError(f'서빙 운영 동작 {a!r} 없음 (start / stop / home / loaded / taken / retry / clear / reset_stats)')

    def locate(self, b):
        """상부 카메라 마커로 위치 잡기 (apply) / 지금 AMCL 위치로 마커 맞추기 (calibrate)."""
        a, rid = b.get('action', 'apply'), b.get('robot')
        if a == 'calibrate':
            return self.locator.calibrate(rid)
        if a == 'apply':
            if rid:
                return self.locator.apply(rid)
            out = {}
            for r in self.order:
                try:
                    out[r] = self.locator.apply(r)
                except Exception as error:     # noqa: BLE001 — the other robot may still be seen
                    out[r] = {'error': str(error)}
            return out
        raise ValueError(f'위치 잡기 동작 {a!r} 없음 (apply / calibrate)')

    def teleop(self, robot_id, linear, angular):
        """수동 조종 (held button). Refused while Nav2 or a serving tour drives the robot; stop always goes."""
        node = self.get(robot_id)
        name = node.robot['name']
        if float(linear) or float(angular):
            if not node.topic_alive('odom'):
                raise RuntimeError(f'{name}: 연결되어 있지 않습니다')
            if self.procs.running(robot_id, 'serve_tour'):
                raise RuntimeError(f'{name}: 서빙 투어 중입니다 — 먼저 투어를 정지하세요')
            if node.nav.get('state') in ('navigating', 'canceling'):
                raise RuntimeError(f'{name}: Nav2로 이동 중입니다 — 먼저 목표를 취소하세요')
            if self.traffic.busy(node):
                raise RuntimeError(f'{name}: 교통 정리(양보) 중입니다')
        return node.teleop(linear, angular)

    def estop(self, robot_id=None):
        for rid in ([robot_id] if robot_id else self.order):
            self.get(rid).estop()

    def shutdown(self):
        self.overhead.stop()
        if self.cups:
            self.cups.stop()
        n = self.procs.stop_all(wait=True)      # processes the dashboard started go down with it
        if n:
            print(f'[pinky_dashboard] {n}개 프로세스 정지')
        for node in self.nodes.values():
            node.publish_cmd(0.0, 0.0)
        for executor in self.executors:
            executor.shutdown()
        for node in self.nodes.values():
            node.destroy_node()
        for context in self.contexts:
            rclpy.try_shutdown(context=context)


def load_robots(path):
    with open(path) as f:
        robots = (yaml.safe_load(f) or {}).get('robots') or []
    if not robots:
        raise SystemExit(f'{path}: robots 목록이 비어 있습니다')
    return robots


def find_paths():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = pathlib.Path(get_package_share_directory('pinky_dashboard'))
        web = share / 'web'
        ws = share.parents[3]          # <ws>/install/pinky_dashboard/share/pinky_dashboard
    except Exception:
        here = pathlib.Path(__file__).resolve().parent
        web = here.parent / 'web'
        ws = here.parents[3]
    return web, ws / 'calibration', ws / 'config' / 'robots.yaml'


def json_default(o):
    if hasattr(o, 'tolist'):
        return o.tolist()
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return str(o)


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, fmt, *args):
        pass

    # ---------------------------------------------------------------- helpers
    def send(self, code, body, ctype='application/json; charset=utf-8', headers=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, default=json_default, ensure_ascii=False).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def body(self):
        n = int(self.headers.get('Content-Length') or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n) or b'{}')

    # ---------------------------------------------------------------- GET
    def do_GET(self):
        url = urllib.parse.urlparse(self.path)
        q = dict(urllib.parse.parse_qsl(url.query))
        try:
            if url.path == '/api/events':
                return self.events(q.get('detail'), q.get('view'))
            if url.path == '/api/map':
                return self.send(200, FLEET.map['info'] if FLEET.map else {'error': 'no map'})
            if url.path == '/api/map.png':
                return self.send(200, FLEET.map['png'], 'image/png') if FLEET.map else self.send(404, {'error': 'no map'})
            if url.path == '/api/state':
                return self.send(200, FLEET.snapshot())
            if url.path == '/api/camera/stream':
                return self.mjpeg(FLEET.get(q.get('robot', '')), int(q.get('w', 960)))
            if url.path == '/api/overhead/stream':      # ceiling camera (USB on this PC), ?id=cam1&w=960
                cam = FLEET.overhead.get(q.get('id', ''))
                return self.mjpeg_src(lambda: cam.seq, lambda: cam.jpeg(int(q.get('w', 960)), q.get('markers') == '1',
                                                                             q.get('layout') == '1'))
            if url.path == '/api/overhead/snapshot':
                jpg = FLEET.overhead.get(q.get('id', '')).jpeg(int(q.get('w', 1280)), q.get('markers') == '1',
                                                               q.get('layout') == '1')
                return self.send(200, jpg, 'image/jpeg') if jpg else self.send(404, {'error': 'no frame'})
            if url.path == '/api/camera/snapshot':
                jpg = FLEET.get(q.get('robot', '')).preview_jpeg(int(q.get('w', 960)))
                return self.send(200, jpg, 'image/jpeg') if jpg else self.send(404, {'error': 'no frame'})
            if url.path == '/api/proc/log':
                return self.send(200, FLEET.procs.log(q.get('robot', ''), q.get('item', ''), int(q.get('after', 0))))
            if url.path == '/api/camera/thumb':
                jpg = FLEET.get(q.get('robot', '')).thumb(int(q['i']))
                return self.send(200, jpg, 'image/jpeg') if jpg else self.send(404, {'error': 'missing'})
            return self.static(url.path)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as error:
            self.fail(error)

    def static(self, path):
        rel = 'index.html' if path in ('/', '') else path.lstrip('/')
        # normpath, not resolve(): with --symlink-install the files are symlinks into src/
        root = os.path.normpath(str(WEB_DIR))
        file = pathlib.Path(os.path.normpath(os.path.join(root, rel)))
        if not str(file).startswith(root + os.sep) or not file.is_file():
            return self.send(404, {'error': 'not found'})
        ctype = mimetypes.guess_type(str(file))[0] or 'application/octet-stream'
        if ctype.startswith('text/') or ctype.endswith('javascript'):
            ctype += '; charset=utf-8'
        self.send(200, file.read_bytes(), ctype)

    def events(self, detail, view):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'keep-alive')
        self.end_headers()
        while FLEET.ok():
            data = json.dumps(FLEET.snapshot(detail, view), default=json_default, ensure_ascii=False)
            self.wfile.write(f'data: {data}\n\n'.encode())
            self.wfile.flush()
            time.sleep(0.2)

    def mjpeg_src(self, seq, jpeg):
        """MJPEG from any source: seq() changes on a new frame, jpeg() gives it (or None)."""
        boundary = 'pinkyframe'
        self.send_response(200)
        self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={boundary}')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        last = -1
        while FLEET.ok():
            now = seq()
            if now == last:
                time.sleep(0.02)
                continue
            last = now
            jpg = jpeg()
            if jpg is None:
                time.sleep(0.3)
                continue
            self.wfile.write(f'--{boundary}\r\nContent-Type: image/jpeg\r\n'
                             f'Content-Length: {len(jpg)}\r\n\r\n'.encode() + jpg + b'\r\n')
            self.wfile.flush()
            time.sleep(0.05)

    def mjpeg(self, node, width):
        boundary = 'pinkyframe'
        self.send_response(200)
        self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={boundary}')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        last = -1
        while node.context.ok():
            seq = node.frame_seq
            if seq == last:
                time.sleep(0.03)
                continue
            last = seq
            jpg = node.preview_jpeg(width)
            if jpg is None:
                time.sleep(0.2)
                continue
            self.wfile.write(f'--{boundary}\r\nContent-Type: image/jpeg\r\n'
                             f'Content-Length: {len(jpg)}\r\n\r\n'.encode() + jpg + b'\r\n')
            self.wfile.flush()
            time.sleep(0.08)

    def fail(self, error):
        code = 400 if isinstance(error, (RuntimeError, ValueError, KeyError, IndexError)) else 500
        if code == 500:
            traceback.print_exc()
        msg = error.args[0] if isinstance(error, KeyError) and error.args else str(error)
        try:
            self.send(code, {'error': msg})
        except (BrokenPipeError, ConnectionResetError):
            pass

    # ---------------------------------------------------------------- POST
    def do_POST(self):
        url = urllib.parse.urlparse(self.path)
        try:
            b = self.body()
            if url.path == '/api/estop':      # no robot -> every robot
                return self.send(200, {'ok': True, 'result': FLEET.estop(b.get('robot'))})
            if url.path == '/api/proc/stop_all':
                return self.send(200, {'ok': True, 'result': FLEET.procs.stop_all(b.get('robot'))})
            if url.path == '/api/startup':    # {action: start|stop, mode: sim|real}
                act = b.get('action', 'start')
                res = FLEET.startup.start(b.get('mode', 'sim')) if act == 'start' else FLEET.startup.stop()
                return self.send(200, {'ok': True, 'result': res})
            if url.path == '/api/service':    # {action: start|stop|loaded|taken|clear, robot, table}
                return self.send(200, {'ok': True, 'result': FLEET.service_action(b)})
            if url.path == '/api/locate':     # {action: apply|calibrate, robot} — no robot: every robot
                return self.send(200, {'ok': True, 'result': FLEET.locate(b)})
            if url.path == '/api/traffic':    # {enabled: bool}
                return self.send(200, {'ok': True, 'result': FLEET.traffic.set_enabled(b.get('enabled'))})
            route = ROUTES.get(url.path)
            if route is None:
                return self.send(404, {'error': f'unknown {url.path}'})
            result = route(FLEET.get(b.get('robot', '')), b)
            self.send(200, {'ok': True, 'result': result})
        except Exception as error:
            self.fail(error)


def _undistort(node, b):
    if b.get('on') and node.undistort is None:
        raise RuntimeError('캘리브레이션 결과가 없습니다')
    node.undistort_on = bool(b.get('on'))
    return node.undistort_on


# every route gets (robot node, body); body['robot'] picks the robot
ROUTES = {
    '/api/odom/trial': lambda n, b: n.start_trial(
        b['kind'], float(b['target']), int(b.get('direction', 1)), float(b['speed'])),
    '/api/odom/manual': lambda n, b: n.set_manual(b['id'], b.get('value')),
    '/api/odom/delete': lambda n, b: n.delete_trial(b['id']),
    '/api/odom/clear': lambda n, b: [n.delete_trial(t['id']) for t in list(n.trials)
                                     if t['state'] not in ('running', 'settling')],
    '/api/odom/params': lambda n, b: n.set_params(b['wheel_radius'], b['wheel_separation'],
                                                  b.get('source', '직접 입력')),
    '/api/odom/read_params': lambda n, b: n.read_robot_params(),
    '/api/odom/save': lambda n, b: n.save_odom(),
    '/api/camera/topic': lambda n, b: n.set_camera_topic(b['topic']),
    '/api/camera/board': lambda n, b: n.set_board(b['cols'], b['rows'], b['square_mm']),
    '/api/camera/capture': lambda n, b: n.capture(),
    '/api/camera/load_dir': lambda n, b: n.load_dir(b['path']),
    '/api/camera/delete': lambda n, b: n.delete_sample(b['index']),
    '/api/camera/clear': lambda n, b: n.clear_samples(),
    '/api/camera/calibrate': lambda n, b: n.calibrate_camera(),
    '/api/camera/save': lambda n, b: n.save_camera(),
    '/api/camera/undistort': _undistort,
    '/api/imu/topic': lambda n, b: n.set_imu_topic(b['topic']),
    '/api/imu/sample': lambda n, b: n.sample_imu(float(b.get('seconds', 10))),
    '/api/imu/save': lambda n, b: n.save_imu(),
    '/api/nav/goto': lambda n, b: FLEET.command(n.robot['id'], b['target']),
    '/api/nav/cancel': lambda n, b: n.cancel_goal(),
    '/api/teleop': lambda n, b: FLEET.teleop(n.robot['id'], b.get('linear', 0.0), b.get('angular', 0.0)),
    '/api/proc/start': lambda n, b: FLEET.procs.start(n.robot['id'], b['item'], b.get('options')),
    '/api/proc/stop': lambda n, b: FLEET.procs.stop(n.robot['id'], b['item']),
}


def main(args=None):
    global FLEET, WEB_DIR
    web, data, robots_file = find_paths()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--data-dir', default=os.environ.get('PINKY_DASHBOARD_DATA', str(data)))
    parser.add_argument('--robots', default=str(robots_file), help='robot list (config/robots.yaml)')
    parser.add_argument('--web-dir', default=str(web))
    parser.add_argument('--overhead', action='store_true',
                        help='open the ceiling camera in --sim too (off by default: the real dashboard owns it)')
    parser.add_argument('--sim', action='store_true',
                        help="simulator: each robot on its sim_domain_id (robots.yaml), never the real robots' domains")
    opts, ros_args = parser.parse_known_args(args)
    WEB_DIR = pathlib.Path(opts.web_dir)

    robots, robots_path = load_robots(opts.robots), opts.robots
    if not opts.sim:             # real robots send the front camera as JPEG (scripts/robot/pi_camera_pub.py)
        for r in robots:
            r.setdefault('topics', {}).setdefault('camera', 'camera/image_raw/compressed')
    if opts.sim:                 # sim domains: the simulator's cmd_vel must never reach a real robot
        for r in robots:
            r['domain_id'] = int(r.get('sim_domain_id', r['domain_id']))
            r['ssh'] = ''
        robots_path = os.path.join(opts.data_dir, 'robots_sim.yaml')      # what the sim / Nav2 launches read
        os.makedirs(opts.data_dir, exist_ok=True)
        with open(robots_path, 'w') as f:
            yaml.safe_dump({'robots': robots}, f, allow_unicode=True, sort_keys=False)
    if not opts.sim:             # real robots: CycloneDDS unicast peers = the robot IPs (config/dds/cyclonedds_robots.xml)
        dds = pathlib.Path(opts.robots).parent / 'dds' / 'cyclonedds_robots.xml'
        if dds.is_file():
            os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
            os.environ['CYCLONEDDS_URI'] = f'file://{dds.resolve()}'
            print(f'[pinky_dashboard] DDS 설정: {dds.resolve()}', flush=True)
    FLEET = Fleet(robots, opts.data_dir, ros_args, pathlib.Path(robots_file).parents[1], robots_path,
                  overhead=opts.overhead or not opts.sim)
    FLEET.sim_mode = opts.sim
    print(f"[pinky_dashboard] {'시뮬' if opts.sim else '실물'} 모드: "
          + ', '.join(f"{r['name']} domain {r['domain_id']}" for r in robots), flush=True)
    server = ThreadingHTTPServer((opts.host, opts.port), Handler)
    server.daemon_threads = True

    def stop(signum, frame):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    for node in FLEET.nodes.values():
        node.note(f'웹 대시보드: http://localhost:{opts.port}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        FLEET.shutdown()


if __name__ == '__main__':
    main()
