"""Pinky dashboard web server: one page for launch, monitoring, commands and calibration.

Standard library only (http.server): JSON API, Server-Sent Events for live state,
multipart MJPEG for the camera.

    ros2 run pinky_dashboard dashboard            # http://localhost:8080
"""
import argparse
import json
import math
import mimetypes
import os
import pathlib
import threading
import time
import traceback
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.executors import MultiThreadedExecutor

from .ros_node import DashboardNode

NODE = None
WEB_DIR = None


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
    return web, ws / 'calibration'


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
                return self.events()
            if url.path == '/api/state':
                return self.send(200, NODE.snapshot())
            if url.path == '/api/camera/stream':
                return self.mjpeg(int(q.get('w', 960)))
            if url.path == '/api/camera/snapshot':
                jpg = NODE.preview_jpeg(int(q.get('w', 960)))
                return self.send(200, jpg, 'image/jpeg') if jpg else self.send(404, {'error': 'no frame'})
            if url.path == '/api/camera/thumb':
                jpg = NODE.thumb(int(q['i']))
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

    def events(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'keep-alive')
        self.end_headers()
        while rclpy.ok():
            data = json.dumps(NODE.snapshot(), default=json_default, ensure_ascii=False)
            self.wfile.write(f'data: {data}\n\n'.encode())
            self.wfile.flush()
            time.sleep(0.2)

    def mjpeg(self, width):
        boundary = 'pinkyframe'
        self.send_response(200)
        self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={boundary}')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        last = -1
        while rclpy.ok():
            seq = NODE.frame_seq
            if seq == last:
                time.sleep(0.03)
                continue
            last = seq
            jpg = NODE.preview_jpeg(width)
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
            route = ROUTES.get(url.path)
            if route is None:
                return self.send(404, {'error': f'unknown {url.path}'})
            result = route(b)
            self.send(200, {'ok': True, 'result': result})
        except Exception as error:
            self.fail(error)


def _undistort(b):
    if b.get('on') and NODE.undistort is None:
        raise RuntimeError('캘리브레이션 결과가 없습니다')
    NODE.undistort_on = bool(b.get('on'))
    return NODE.undistort_on


ROUTES = {
    '/api/estop': lambda b: NODE.estop(),
    '/api/odom/trial': lambda b: NODE.start_trial(
        b['kind'], float(b['target']), int(b.get('direction', 1)), float(b['speed'])),
    '/api/odom/manual': lambda b: NODE.set_manual(b['id'], b.get('value')),
    '/api/odom/delete': lambda b: NODE.delete_trial(b['id']),
    '/api/odom/clear': lambda b: [NODE.delete_trial(t['id']) for t in list(NODE.trials)
                                  if t['state'] not in ('running', 'settling')],
    '/api/odom/params': lambda b: NODE.set_params(b['wheel_radius'], b['wheel_separation'],
                                                  b.get('source', '직접 입력')),
    '/api/odom/read_params': lambda b: NODE.read_robot_params(),
    '/api/odom/save': lambda b: NODE.save_odom(),
    '/api/camera/topic': lambda b: NODE.set_camera_topic(b['topic']),
    '/api/camera/board': lambda b: NODE.set_board(b['cols'], b['rows'], b['square_mm']),
    '/api/camera/capture': lambda b: NODE.capture(),
    '/api/camera/load_dir': lambda b: NODE.load_dir(b['path']),
    '/api/camera/delete': lambda b: NODE.delete_sample(b['index']),
    '/api/camera/clear': lambda b: NODE.clear_samples(),
    '/api/camera/calibrate': lambda b: NODE.calibrate_camera(),
    '/api/camera/save': lambda b: NODE.save_camera(),
    '/api/camera/undistort': _undistort,
    '/api/imu/topic': lambda b: NODE.set_imu_topic(b['topic']),
    '/api/imu/sample': lambda b: NODE.sample_imu(float(b.get('seconds', 10))),
    '/api/imu/save': lambda b: NODE.save_imu(),
}


def main(args=None):
    global NODE, WEB_DIR
    web, data = find_paths()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--data-dir', default=os.environ.get('PINKY_DASHBOARD_DATA', str(data)))
    parser.add_argument('--web-dir', default=str(web))
    opts, ros_args = parser.parse_known_args(args)
    WEB_DIR = pathlib.Path(opts.web_dir)

    rclpy.init(args=ros_args)
    NODE = DashboardNode(opts.data_dir)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(NODE)
    threading.Thread(target=executor.spin, daemon=True).start()

    server = ThreadingHTTPServer((opts.host, opts.port), Handler)
    server.daemon_threads = True
    NODE.note(f'웹 대시보드: http://localhost:{opts.port}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        NODE.publish_cmd(0.0, 0.0)
        server.server_close()
        executor.shutdown()
        NODE.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
