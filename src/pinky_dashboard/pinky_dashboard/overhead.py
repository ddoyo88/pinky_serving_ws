"""Overhead (ceiling) cameras plugged into the dashboard PC (USB, V4L2), read directly with OpenCV.

One camera sees the whole cafe (config/overhead_cameras.yaml; more can be listed). Each camera is opened in
its own thread and re-opened every few seconds when it is missing or unplugged, so the 관제 page shows it as
soon as it is connected. No ROS needed: the frames go straight to the page as MJPEG.
"""
import fcntl
import glob
import os
import pathlib
import struct
import threading
import time

import cv2
import yaml

RETRY_S = 3.0          # re-open a missing / unplugged camera after this long
JPEG_QUALITY = 80
DETECT_S = 0.2         # ArUco detection at most this often (5 Hz) — the stream keeps its full rate


VIDIOC_ENUM_FMT = 0xC0405602     # _IOWR('V', 2, struct v4l2_fmtdesc) (64 bytes)


def formats(dev):
    """Pixel formats (fourcc strings) a /dev/videoN offers for capture, [] if none / not readable."""
    out = []
    try:
        fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return out
    try:
        for i in range(32):
            buf = bytearray(struct.pack('II', i, 1) + bytes(56))     # index, V4L2_BUF_TYPE_VIDEO_CAPTURE
            try:
                fcntl.ioctl(fd, VIDIOC_ENUM_FMT, buf)
            except OSError:
                break
            out.append(struct.unpack_from('4s', buf, 44)[0].decode('ascii', 'replace'))
    finally:
        os.close(fd)
    return out


def find_by_name(text, fourcc):
    """First /dev/videoN whose driver name contains `text` (case ignored) and that offers `fourcc`.
    For cameras with several nodes whose numbers move when re-plugged (RealSense: depth, IR, colour)."""
    for path in sorted(glob.glob('/sys/class/video4linux/video*'), key=lambda p: int(p.rsplit('video', 1)[1])):
        try:
            name = pathlib.Path(path, 'name').read_text().strip()
        except OSError:
            continue
        dev = '/dev/' + os.path.basename(path)
        if text.lower() in name.lower() and fourcc in formats(dev):
            return dev
    return None


class Aruco:
    """ArUco detector for both OpenCV APIs (4.6: detectMarkers, 4.7+: ArucoDetector)."""

    def __init__(self, dict_name):
        self.name = dict_name
        aruco = cv2.aruco
        if hasattr(aruco, 'ArucoDetector'):
            d = aruco.getPredefinedDictionary(getattr(aruco, dict_name))
            det = aruco.ArucoDetector(d, aruco.DetectorParameters())
            self.detect = lambda g: det.detectMarkers(g)[:2]
        else:
            d = aruco.Dictionary_get(getattr(aruco, dict_name))
            params = aruco.DetectorParameters_create()
            self.detect = lambda g: aruco.detectMarkers(g, d, parameters=params)[:2]

    def find(self, img):
        """[(id, 4×2 corners in pixels)]"""
        corners, ids = self.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if ids is None:
            return []
        return sorted(((int(i), c.reshape(4, 2)) for i, c in zip(ids.flatten(), corners)), key=lambda m: m[0])


class OverheadCamera:
    def __init__(self, cfg, aruco=None, labels=None):
        self.aruco, self.labels = aruco, labels or {}
        self.markers, self.marker_t = [], 0.0
        self.id = str(cfg['id'])
        self.name = cfg.get('name', self.id)
        self.area = cfg.get('area', '')
        self.device = str(cfg.get('device') or '')
        self.size = (int(cfg.get('width', 1280)), int(cfg.get('height', 720)))
        self.fps_wanted = int(cfg.get('fps', 30))
        self.rotate = int(cfg.get('rotate', 0)) % 360          # 0 / 90 / 180 / 270: how it is mounted
        self.fourcc = str(cfg.get('fourcc', 'MJPG'))[:4]      # MJPG (webcams) / YUYV (RealSense colour)
        self.pose = cfg.get('pose')                            # camera pose over the floor (overhead_calib), or None
        self.layout = None                                     # () -> cafe map info (tables, zones), set by the server
        self.overlays = None                                   # () -> [(polygon px, BGR)] (cup_watch), drawn with the layout
        self.lock = threading.Lock()
        self.frame, self.seq = None, 0
        self.state, self.error = 'off', ''
        self.fps, self.res = 0.0, None
        self.opened = ''
        self.running = True
        threading.Thread(target=self.loop, daemon=True, name=f'overhead-{self.id}').start()
        if self.aruco:
            threading.Thread(target=self.detect_loop, daemon=True, name=f'overhead-aruco-{self.id}').start()

    def detect_loop(self):
        last = -1
        while self.running:
            time.sleep(DETECT_S)
            with self.lock:
                img, seq = self.frame, self.seq
            if img is None:
                self.markers = []
                continue
            if seq == last:
                continue
            last = seq
            try:
                self.markers, self.marker_t = self.aruco.find(img), time.time()
            except Exception as error:         # bad dictionary name etc.: show it, keep the stream
                self.error = f'ArUco: {error}'
                self.aruco = None
                return

    def label(self, mid):
        return self.labels.get(mid) or self.labels.get(str(mid)) or ''

    def resolve(self):
        """Device path as written (prefer /dev/v4l/by-id/...: stays the same whichever USB port), or None."""
        if not self.device:
            return None
        if self.device.startswith('name:'):          # name:RealSense -> the node of that camera with our fourcc
            return find_by_name(self.device[5:], self.fourcc)
        if self.device.isdigit():
            return int(self.device)
        return self.device if os.path.exists(self.device) else None

    def loop(self):
        while self.running:
            dev = self.resolve()
            if dev is None:
                self.state, self.error = 'missing', ('device 비어 있음' if not self.device else f'{self.device} 없음 (연결 안 됨)')
                self.opened = ''
                time.sleep(RETRY_S)
                continue
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            if not cap.isOpened():
                self.state, self.error = 'error', f'{self.device} 열 수 없음 (다른 프로그램이 쓰는 중?)'
                time.sleep(RETRY_S)
                continue
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))   # webcams: 1280×720 30 fps needs MJPG
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
            cap.set(cv2.CAP_PROP_FPS, self.fps_wanted)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.state, self.error, self.opened = 'ok', '', str(dev)
            t0, n = time.monotonic(), 0
            while self.running:
                ok, img = cap.read()
                if not ok or img is None:
                    self.state, self.error = 'error', '프레임이 안 옴 (뽑혔거나 끊김) — 다시 여는 중'
                    break
                if self.rotate:
                    img = cv2.rotate(img, {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
                                           270: cv2.ROTATE_90_COUNTERCLOCKWISE}[self.rotate])
                with self.lock:
                    self.frame, self.seq = img, self.seq + 1
                    self.res = (img.shape[1], img.shape[0])
                n += 1
                dt = time.monotonic() - t0
                if dt >= 2.0:
                    self.fps, t0, n = n / dt, time.monotonic(), 0
            cap.release()
            with self.lock:
                self.frame = None
            time.sleep(RETRY_S)

    def jpeg(self, width=960, markers=False, layout=False):
        with self.lock:
            img = self.frame
        if img is None:
            return None
        k = 1.0
        if width and img.shape[1] > width:
            k = width / img.shape[1]
            img = cv2.resize(img, (width, int(img.shape[0] * k)), interpolation=cv2.INTER_AREA)
        elif markers or layout:
            img = img.copy()
        if layout and self.pose and self.layout:
            try:
                self.draw_layout(img, k)
            except Exception as error:         # a bad pose / layout: show it, keep the stream
                self.error = f'배치 자리 표시: {error}'
        if layout and self.overlays:
            import numpy as np
            for poly, bgr in self.overlays():
                cv2.polylines(img, [(np.asarray(poly) * k).astype(np.int32)], True, bgr, 2, cv2.LINE_AA)
        if markers and self.markers and time.time() - self.marker_t < 1.0:
            self.draw(img, k)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        return buf.tobytes() if ok else None

    def draw(self, img, k):
        """Marker outlines (green, red dot = first corner = marker's top-left) and id / label."""
        import numpy as np
        for mid, c in self.markers:
            pts = (c * k).astype(np.int32)
            cv2.polylines(img, [pts], True, (60, 220, 90), 2, cv2.LINE_AA)
            cv2.circle(img, tuple(int(v) for v in pts[0]), 4, (40, 40, 255), -1, cv2.LINE_AA)
            text = f'{mid}' + (f' {self.label(mid)}' if self.label(mid) and self.label(mid).isascii() else '')
            x, y = int(pts[:, 0].min()), int(pts[:, 1].min()) - 6
            cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (90, 255, 120), 2, cv2.LINE_AA)

    def project(self, pts, k=1.0):
        """floor-frame points (x, y[, z]) in metres -> image pixels (scaled by k)"""
        import numpy as np
        P = np.atleast_2d(np.asarray(pts, float)) * 1000.0
        if P.shape[1] == 2:
            P = np.c_[P, np.zeros(len(P))]
        p = self.pose
        K = np.array([[p['f'], 0, p['c'][0]], [0, p['f'], p['c'][1]], [0, 0, 1.0]])
        out, _ = cv2.projectPoints(P, np.asarray(p['rvec'], float), np.asarray(p['tvec'], float), K, None)
        return (out.reshape(-1, 2) * k).astype(np.int32)

    def draw_layout(self, img, k):
        """Where things go (cafe_layout.yaml): pickup / waiting zone tape on the floor (filled), each table's
        footprint on the floor (thick yellow — put the table's bottom edges on it) and its top edges (thin),
        the name on the top. Needs the camera pose (ros2 run pinky_dashboard overhead_calib --write)."""
        import numpy as np
        info = self.layout() or {}
        over = img.copy()
        for z in info.get('zones', []):
            x0, y0, x1, y1 = z['rect']
            poly = self.project([tuple(p) for p in z.get('poly') or [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]], k)
            c = z.get('color', '#3399ff').lstrip('#')
            bgr = (int(c[4:6], 16), int(c[2:4], 16), int(c[0:2], 16))
            cv2.fillPoly(over, [poly], bgr)
            cv2.polylines(img, [poly], True, bgr, 2, cv2.LINE_AA)
        cv2.addWeighted(over, 0.35, img, 0.65, 0, img)
        names = {'pickup_1': 'PICKUP', 'wait_1': 'WAIT'}
        for z in info.get('zones', []):
            x0, y0, x1, y1 = z['rect']
            p = self.project([((x0 + x1) / 2, (y0 + y1) / 2)], k)[0]
            self.text(img, names.get(z['name'], z['name']), p, (255, 255, 255))
        for f in info.get('furniture', []):            # chairs (generate): seat box to seat height, back to 0.15 m
            if f.get('kind') not in ('seat', 'back'):
                continue
            x0, y0, x1, y1 = f['rect']
            zt = 0.075 if f['kind'] == 'seat' else 0.15
            sq = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
            base, top = self.project(sq, k), self.project([(a, b, zt) for a, b in sq], k)
            col = (255, 200, 0) if f['kind'] == 'seat' else (255, 140, 0)
            cv2.polylines(img, [base], True, col, 2, cv2.LINE_AA)
            cv2.polylines(img, [top], True, col, 1, cv2.LINE_AA)
        h = 0.15
        for t in info.get('tables', []):
            x, y, w, d = t['x'], t['y'], t['w'], t['h']
            sq = [(x - w / 2, y - d / 2), (x + w / 2, y - d / 2), (x + w / 2, y + d / 2), (x - w / 2, y + d / 2)]
            base = self.project(sq, k)
            top = self.project([(a, b, h) for a, b in sq], k)
            for i in range(4):
                cv2.line(img, tuple(base[i]), tuple(top[i]), (0, 200, 255), 1, cv2.LINE_AA)
            cv2.polylines(img, [top], True, (0, 200, 255), 1, cv2.LINE_AA)
            cv2.polylines(img, [base], True, (0, 255, 255), 3, cv2.LINE_AA)
            self.text(img, t['name'], self.project([(x, y, h)], k)[0], (0, 255, 255))

    @staticmethod
    def text(img, s, p, col):
        (tw, th), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        org = (int(p[0] - tw / 2), int(p[1] + th / 2))
        cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2, cv2.LINE_AA)

    def state_dict(self):
        return {'id': self.id, 'name': self.name, 'area': self.area, 'device': self.device, 'state': self.state,
                'error': self.error, 'fps': round(self.fps, 1), 'res': self.res, 'rotate': self.rotate,
                'fourcc': self.fourcc, 'opened': self.opened, 'pose': bool(self.pose), 'aruco': self.aruco.name if self.aruco else None,
                'markers': [{'id': m, 'label': self.label(m),
                             'center': [round(float(v), 1) for v in c.mean(axis=0)]} for m, c in self.markers]}


class OverheadCameras:
    def __init__(self, path, layout=None):
        self.path = pathlib.Path(path)
        self.cams = {}
        try:
            cfg = yaml.safe_load(self.path.read_text()) or {}
        except FileNotFoundError:
            cfg = {}
        a = cfg.get('aruco') or {}
        labels = {int(k): str(v) for k, v in (a.get('labels') or {}).items()}
        for c in cfg.get('cameras') or []:
            cam = OverheadCamera(c, Aruco(a['dict']) if a.get('dict') else None, labels)
            cam.layout = layout
            self.cams[cam.id] = cam

    def get(self, cam_id):
        if cam_id not in self.cams:
            raise KeyError(f'상부 카메라 {cam_id!r} 없음 ({self.path.name}: {", ".join(self.cams)})')
        return self.cams[cam_id]

    def state(self):
        return [c.state_dict() for c in self.cams.values()]

    def stop(self):
        for c in self.cams.values():
            c.running = False
