#!/usr/bin/env python3
"""Pinky Pro front LCD + LED strip for serving: a face while waiting, the table number while driving there.

Runs ON THE ROBOT (rclpy, PIL, pinkylib and pinky_emotion are there). The dashboard copies it over SSH and starts it
(실행 탭 '얼굴 화면', or 실물로 시작). Reads service/state (serve_tour --service, latched) in the robot's ROS_DOMAIN_ID.

    idle / waiting / returning   -> emotion GIF (--face, default happy) from pinky_emotion
    to_table                     -> big table number ("T3") + "테이블로 가는 중"
    at_table                     -> table number + "음료를 가져가세요"
    failed                       -> sad GIF

LED strip (pinkylib LED, 8 px) = --rgb, the robot's colour. Only one process may own the LCD / LED:
do not run emotion_server, led_server or the soccer pinky_display.py at the same time.

    python3 pi_face.py [--face happy] [--rgb 255,180,0]
"""
import argparse
import json
import os
import threading
import time

import rclpy
from PIL import Image, ImageDraw, ImageFont, ImageSequence
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

W, H = 320, 240               # drawn landscape; pinky_lcd.img_show rotates to the 240x320 panel
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


def emotion_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('pinky_emotion'), 'emotion')
    except Exception:
        return os.path.expanduser('~/pinky_pro/install/pinky_emotion/share/pinky_emotion/emotion')


def load_gif(name, skip=2):
    img = Image.open(os.path.join(emotion_dir(), f'{name}.gif'))
    return [f.copy().convert('RGB').resize((W, H)) for i, f in enumerate(ImageSequence.Iterator(img)) if i % skip == 0]


def font(size):
    try:
        return ImageFont.truetype(FONT, size, index=1)      # index 1 = KR in the Noto CJK collection
    except Exception:
        return ImageFont.load_default()


def table_card(table, line, rgb):
    img = Image.new('RGB', (W, H), (0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, W - 1, 14], fill=rgb)
    d.rectangle([0, H - 15, W - 1, H - 1], fill=rgb)
    big = font(130)
    box = d.textbbox((0, 0), table, font=big)
    d.text(((W - (box[2] - box[0])) / 2 - box[0], 18 - box[1] + 8), table, font=big, fill=(255, 255, 255))
    small = font(30)
    box = d.textbbox((0, 0), line, font=small)
    d.text(((W - (box[2] - box[0])) / 2 - box[0], H - 62), line, font=small, fill=rgb)
    return [img]


class Face(Node):
    def __init__(self, a):
        super().__init__('pinky_serving_face')
        self.a = a
        self.rgb = tuple(int(v) for v in a.rgb.split(','))
        from pinky_emotion.pinky_lcd import LCD
        for i in range(10):       # right after boot the GPIO lines may not be ready yet ('GPIO not allocated')
            try:
                self.lcd = LCD()
                break
            except Exception as e:
                if i == 9:
                    raise
                self.get_logger().warning(f'LCD not ready ({e}), trying again in 3 s')
                time.sleep(3.0)
        self.led = None
        try:
            from pinkylib import LED
            self.led = LED()
            self.led.fill(self.rgb)
        except Exception as e:
            self.get_logger().warning(f'LED not available: {e}')
        self.gifs = {n: load_gif(n) for n in {a.face, 'sad'}}
        self.frames, self.key, self.lock = self.gifs[a.face], None, threading.Lock()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'service/state', self.on_state, qos)
        self.get_logger().info(f'face={a.face} LED {self.rgb}: waiting for service/state')

    def on_state(self, msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        st, table = s.get('state'), str(s.get('table') or '')
        if st == 'to_table' and table:
            key, make = ('go', table), lambda: table_card(table, '테이블로 가는 중', self.rgb)
        elif st == 'at_table' and table:
            key, make = ('at', table), lambda: table_card(table, '음료를 가져가세요', self.rgb)
        elif st == 'failed':
            key, make = 'sad', lambda: self.gifs['sad']
        else:
            key, make = 'face', lambda: self.gifs[self.a.face]
        if key != self.key:
            with self.lock:
                self.key, self.frames = key, make()

    def run(self):
        i, period = 0, 1.0 / self.a.fps
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            with self.lock:
                frames = self.frames
            self.lcd.img_show(frames[i % len(frames)])
            i += 1
            time.sleep(period if len(frames) > 1 else 0.3)

    def close(self):
        try:
            self.lcd.clear()
            self.lcd.close()
            if self.led:
                self.led.clear()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--face', default='happy',
                    help='pinky_emotion GIF while waiting: angry basic bored fun happy hello interest sad')
    ap.add_argument('--rgb', default='255,180,0', help='LED strip colour r,g,b (0-255)')
    ap.add_argument('--fps', type=float, default=10.0)
    a = ap.parse_args()
    rclpy.init()
    node = Face(a)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
