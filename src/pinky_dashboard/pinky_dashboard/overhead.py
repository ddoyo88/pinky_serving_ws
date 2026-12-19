"""Overhead (ceiling) cameras plugged into the dashboard PC (USB, V4L2), read directly with OpenCV.

The cafe is split in two halves, one camera each (config/overhead_cameras.yaml). Each camera is opened in
its own thread and re-opened every few seconds when it is missing or unplugged, so the 관제 page shows it as
soon as it is connected. No ROS needed: the frames go straight to the page as MJPEG.
"""
import os
import pathlib
import threading
import time

import cv2
import yaml

RETRY_S = 3.0          # re-open a missing / unplugged camera after this long
JPEG_QUALITY = 80


class OverheadCamera:
    def __init__(self, cfg):
        self.id = str(cfg['id'])
        self.name = cfg.get('name', self.id)
        self.area = cfg.get('area', '')
        self.device = str(cfg.get('device') or '')
        self.size = (int(cfg.get('width', 1280)), int(cfg.get('height', 720)))
        self.fps_wanted = int(cfg.get('fps', 30))
        self.rotate = int(cfg.get('rotate', 0)) % 360          # 0 / 90 / 180 / 270: how it is mounted
        self.fourcc = str(cfg.get('fourcc', 'MJPG'))[:4]      # MJPG (webcams) / YUYV (RealSense colour)
        self.lock = threading.Lock()
        self.frame, self.seq = None, 0
        self.state, self.error = 'off', ''
        self.fps, self.res = 0.0, None
        self.running = True
        threading.Thread(target=self.loop, daemon=True, name=f'overhead-{self.id}').start()

    def resolve(self):
        """Device path as written (prefer /dev/v4l/by-id/...: stays the same whichever USB port), or None."""
        if not self.device:
            return None
        if self.device.isdigit():
            return int(self.device)
        return self.device if os.path.exists(self.device) else None

    def loop(self):
        while self.running:
            dev = self.resolve()
            if dev is None:
                self.state, self.error = 'missing', ('device 비어 있음' if not self.device else f'{self.device} 없음 (연결 안 됨)')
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
            self.state, self.error = 'ok', ''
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

    def jpeg(self, width=960):
        with self.lock:
            img = self.frame
        if img is None:
            return None
        if width and img.shape[1] > width:
            img = cv2.resize(img, (width, int(img.shape[0] * width / img.shape[1])), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        return buf.tobytes() if ok else None

    def state_dict(self):
        return {'id': self.id, 'name': self.name, 'area': self.area, 'device': self.device, 'state': self.state,
                'error': self.error, 'fps': round(self.fps, 1), 'res': self.res, 'rotate': self.rotate,
                'fourcc': self.fourcc}


class OverheadCameras:
    def __init__(self, path):
        self.path = pathlib.Path(path)
        self.cams = {}
        try:
            cfg = yaml.safe_load(self.path.read_text()) or {}
        except FileNotFoundError:
            cfg = {}
        for c in cfg.get('cameras') or []:
            cam = OverheadCamera(c)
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
