#!/usr/bin/env python3
"""Pinky Pro front LCD + LED strip for serving: a face while waiting, the table number while driving there.

Runs ON THE ROBOT (rclpy, PIL, pinkylib and pinky_emotion are there). The dashboard copies it over SSH and starts it
(실행 탭 '얼굴 화면', or 실물로 시작). Reads service/state (serve_tour --service, latched) in the robot's ROS_DOMAIN_ID.

    idle / waiting / returning   -> emotion GIF (--face, default happy) from pinky_emotion
    to_table                     -> big table number ("T3") + "테이블로 가는 중"
    at_table                     -> table number + "음료를 가져가세요"
    failed                       -> sad GIF
Buzzer (pinkylib, --volume 0-100, 0 = off): 솔-도 leaving for a table · '자전거' song (1절) while driving
forward · 엘리제를 위하여 (truck reverse tune) while reversing · 딩동 at the table · 도-미-솔 when the drink was taken · 삑 삑 on failure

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


# 소리 (부저, 2026-12-26 사용자 결정): (Hz, s) — 0 Hz = 쉼
C5, E5, G5, C6 = 523, 659, 784, 1047
NOTE = {'도': 523, '레': 587, '미': 659, '파': 698, '솔': 784, '라': 880, '시': 988}   # 한 옥타브 올림 (부저가 또렷함)
EIGHTH = 0.15         # s, 8분음표 (play()가 음마다 0.03 s 끊음)


def melody(text):
    """'미8 솔8 솔4' -> [(Hz, s)]: 계이름 + 길이(8 = 8분, 4 = 4분, 2 = 2분, 16 = 16분, 점 = '8.')"""
    out = []
    for tok in text.split():
        name, length = tok[0], tok[1:]
        beats = {'16': 0.5, '8': 1, '8.': 1.5, '4': 2, '2': 4}[length]
        out.append((NOTE.get(name, 0), beats * EIGHTH - 0.03))
    return out


def hz(name):
    """'E6' / 'D#6' / 'G#5' -> Hz (A4 = 440)"""
    i = 'C C# D D# E F F# G G# A A# B'.split().index(name[:-1])
    return 440.0 * 2 ** ((i - 9) / 12 + int(name[-1]) - 4)


# 후진음: 엘리제를 위하여 (사용자 2026-12-26) — 모든 음을 같은 길이 · 같은 세기로 또박또박 끊음 (전자 경보음 느낌).
# 사용자 계이름(E5 D#5 … C4 E4 A4 B4 … E4 G#4 B4 C5)을 한 옥타브 올림: 부저는 낮은 도(262 Hz)가 거의 안 들림
STACCATO = 0.22       # s per note (+ 0.03 s cut in play()) = 0.25 s — 0.15 s was too fast (사용자 2026-12-26)
REVERSE = [(hz(n), STACCATO) if n != '-' else (0, STACCATO) for n in
           'E6 D#6 E6 D#6 E6 B5 D6 C6 A5 - C5 E5 A5 B5 - E5 G#5 B5 C6'.split()]

# 주행음: 동요 '자전거' 1절 (사용자 계이름 2026-12-26, 박자는 사용자 악보 2/4) — 앞으로 가는 동안 끝까지, 1 s 쉬고 다시
RIDE = melody('미8 솔8 솔4 미8 솔8 솔4 라8 라8 라8 라8 라2 '       # 미솔솔 미솔솔 라라 라라라
              '솔8 솔8 솔8 솔8 파8 파8 파8 파8 미8 미8 미8 미8 미2 '  # 솔솔솔솔 파파파파 미미미미미
              '미8 솔8 솔4 미8 솔8 솔4 라8 라8 파8 파8 솔2 '          # 미솔솔 미솔솔 라라파파솔
              '파8 파8 파8 파8 미8 미8 미8 미8 레8 레8 솔8 솔8 도2')   # 파파파파 미미미미 레레솔솔도
SOUNDS = {
    'depart': [(G5, 0.12), (C6, 0.22)],                # 솔-도: 테이블로 출발
    'arrive': [(E5, 0.18), (C5, 0.30)],                # 딩동: 테이블 도착 ("음료를 가져가세요")
    'done': [(C5, 0.12), (E5, 0.12), (G5, 0.32)],      # 도 미 솔: 받음 확인 = 서빙 완료
    'fail': [(880, 0.10), (0, 0.08), (880, 0.10)],     # 삑 삑: 실패
    'ride': RIDE,                                       # 자전거 1절 (앞으로 가는 동안)
    'reverse': REVERSE,                                 # 엘리제를 위하여 (트럭 후진음, 뒤로 가는 동안 되풀이)
}
RIDE_REST_S = 1.0     # 주행음 한 번 끝나고 다시 시작하기 전 쉼
REVERSE_S = 0.6       # 후진음 사이 쉼
MOVING = 0.02         # m/s: 이보다 빠르면 움직이는 중 (odom)
DRIVING = ('to_table', 'returning', 'moving')


def play(notes, volume, log, keep=None):
    """notes on the Pinky buzzer (pinkylib), opened and closed each time like battery_buzzer.py does."""
    try:
        from pinkylib import Buzzer
        bz = Buzzer()
    except Exception as e:      # noqa: BLE001 — busy / no GPIO: no sound, the screen still works
        log(f'buzzer not available: {e}')
        return
    try:
        bz.buzzer_start(1000)
        t = time.monotonic()           # keep the beat on the clock: a late wake-up does not stretch the next notes
        for freq, dur in notes:
            if keep and not keep():          # 후진이 끝나면 노래도 바로 멈춤
                break
            if freq > 0:
                bz.set_buzzer_freq(int(round(freq)))
                bz.set_buzzer_duty(volume)
            else:
                bz.set_buzzer_duty(0)
            t += dur
            time.sleep(max(0.0, t - time.monotonic()))
            bz.set_buzzer_duty(0)
            t += 0.03
            time.sleep(max(0.0, t - time.monotonic()))
        bz.buzzer_stop()
    except Exception as e:      # noqa: BLE001
        log(f'buzzer: {e}')
    finally:
        try:
            bz.close()
        except Exception:       # noqa: BLE001
            pass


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
        self.last_state = None
        self.state, self.speed, self.once, self.playing = None, 0.0, None, False
        if a.volume > 0:
            from nav_msgs.msg import Odometry
            self.create_subscription(Odometry, 'odom', self.on_odom, 10)
            threading.Thread(target=self.sound_loop, daemon=True).start()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'service/state', self.on_state, qos)
        self.get_logger().info(f'face={a.face} LED {self.rgb}: waiting for service/state')

    def on_state(self, msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        st, table = s.get('state'), str(s.get('table') or '')
        self.state = st
        sound = None
        if st != self.last_state:
            if self.last_state is None:     # first (latched) message: no sound for a state from before we started
                pass
            elif st == 'to_table':
                sound = 'depart'
            elif st == 'at_table':
                sound = 'arrive'
            elif st == 'returning' and s.get('taken'):
                sound = 'done'
            elif st == 'failed':
                sound = 'fail'
            self.last_state = st
        if sound:
            self.once = sound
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

    def on_odom(self, msg):
        self.speed = msg.twist.twist.linear.x

    def tune(self, name, **kw):
        self.playing = True
        try:
            play(SOUNDS[name], self.a.volume, self.get_logger().warning, **kw)
        finally:
            self.playing = False

    def sound_loop(self):
        """one buzzer: event sounds first (출발 · 도착 · 완료 · 실패), then while driving the 자전거 song going
        forward or the reverse beep going backwards (odom speed; standing still = quiet)."""
        last_bell = 0.0
        while rclpy.ok():
            if self.once:
                name, self.once = self.once, None
                self.tune(name)
                last_bell = time.time()            # no bell right on top of the depart / done sound
                continue
            if self.state in DRIVING and self.speed < -MOVING:
                self.tune('reverse', keep=lambda: self.state in DRIVING and self.speed < -MOVING)
                time.sleep(REVERSE_S)
                continue
            if (self.a.ride and self.state in DRIVING and self.speed > MOVING
                    and time.time() - last_bell > RIDE_REST_S):
                # stops when the drive is over (arrived / waiting) or the robot starts backing up (-> 후진음)
                self.tune('ride', keep=lambda: self.state in DRIVING and self.speed > -MOVING)
                last_bell = time.time()
            time.sleep(0.1)

    def run(self):
        i, period, shown, shown_key = 0, 1.0 / self.a.fps, None, None
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            with self.lock:
                frames, key = self.frames, self.key
            # the LCD is written over SPI from Python: while a tune plays, or for a still picture already shown,
            # do not redraw — redrawing the table card every 0.3 s broke the tune's beat while driving (2026-12-26)
            frame = frames[i % len(frames)]
            if frame is not shown and (not self.playing or key != shown_key):   # a new screen always goes
                self.lcd.img_show(frame)
                shown, shown_key = frame, key
            i += 1
            time.sleep(period if len(frames) > 1 else 0.1)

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
    ap.add_argument('--volume', type=int, default=50, help='buzzer duty 0-100 (0 = no sound)')
    ap.add_argument('--ride', action='store_true', help='play the 자전거 tune while driving forward (off: 2026-12-26)')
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
