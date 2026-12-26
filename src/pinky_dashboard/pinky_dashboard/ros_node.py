"""ROS 2 side of the dashboard, one node per robot: topic health, calibration trials, camera, IMU.

Each robot node lives in its own rclpy Context, so robots can be split by
ROS_DOMAIN_ID (default here: the pinned pinky_pro bringup has no namespace
support) or by namespace (pinky_pro dev/multi style), or both. Topic names are
relative, so they resolve inside the robot's namespace.

All public methods are called from HTTP threads; the executor runs in its own
thread. self.lock guards shared state.
"""
import collections
import glob
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import tf2_ros
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import BackUp, NavigateToPose
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:                       # older nav2_msgs: no collision monitor state
    CollisionMonitorState = None
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import Float32, String

from . import calib_camera as cam
from . import calib_imu
from . import calib_odom as odo

# nav2_msgs/CollisionMonitorState action_type
COLLISION_LABEL = {0: '정상', 1: '정지', 2: '감속', 3: '닿기 전 감속', 4: '속도 제한'}

NAV_STATE = {GoalStatus.STATUS_ACCEPTED: 'navigating', GoalStatus.STATUS_EXECUTING: 'navigating',
             GoalStatus.STATUS_CANCELING: 'canceling', GoalStatus.STATUS_SUCCEEDED: 'succeeded',
             GoalStatus.STATUS_CANCELED: 'canceled', GoalStatus.STATUS_ABORTED: 'aborted'}
NAV_TEXT = {'navigating': '이동 시작', 'succeeded': '목표 도착', 'canceled': '목표 취소',
            'aborted': '목표 실패 (Nav2 중단)', 'canceling': '취소 중'}
ODOM_RESET_S = 2.0          # odom gap longer than this: the robot/sim restarted, drop the map correction

SETTLE_S = 1.0
ODOM_STALE_S = 0.5
TELEOP_DEADMAN_S = 0.4   # manual drive: stop when the page has not repeated the command for this long
TELEOP_MAX = (0.15, 1.2) # m/s, rad/s
CONTROL_HZ = 30.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Planar pose a ⊕ b (b expressed in a's frame)."""
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], odo.wrap(a[2] + b[2]))


def inverse(a):
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s_ * a[1], s_ * a[0] - c * a[1], -a[2])


class Rate:
    """Message rate over the last few seconds (wall clock)."""

    def __init__(self, window=3.0):
        self.window = window
        self.times = collections.deque()

    def tick(self):
        now = time.monotonic()
        self.times.append(now)
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()

    def hz(self):
        now = time.monotonic()
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()
        if len(self.times) < 2:
            return 0.0
        return (len(self.times) - 1) / max(self.times[-1] - self.times[0], 1e-3)

    def age(self):
        return time.monotonic() - self.times[-1] if self.times else None


class RobotNode(Node):
    def __init__(self, robot, data_dir, context):
        super().__init__(f'pinky_dashboard_{robot["id"]}', namespace=robot.get('namespace') or '',
                         context=context)
        self.robot = robot
        self.lock = threading.RLock()
        self.data_dir = data_dir
        self.calib_file = os.path.join(data_dir, 'pinky_calibration.yaml')
        self.cam_dir = os.path.join(data_dir, 'camera')
        self.img_dir = os.path.join(self.cam_dir, 'images')
        os.makedirs(self.img_dir, exist_ok=True)

        self.rates = {}
        self.log = collections.deque(maxlen=200)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)   # 상부 카메라로 위치 잡기
        self._saved = None

        # robot state
        self.odom = None            # (x, y, yaw)
        self.odom_twist = (0.0, 0.0)
        self.gt = None
        self.imu = None             # dict
        self.battery = None
        self.scan_summary = None

        # odometry calibration
        saved = self.load_saved()
        od = saved.get('odometry') or {}
        self.params = {
            'wheel_radius': float(od.get('wheel_radius', odo.DEFAULT_WHEEL_RADIUS)),
            'wheel_separation': float(od.get('wheel_separation', odo.DEFAULT_WHEEL_SEPARATION)),
        }
        self.params_source = 'saved file' if od else 'pinky_params.yaml default'
        self.trials = []
        self.trial = None           # active trial dict
        self.teleop_cmd = None      # (linear, angular, monotonic time) while a 수동 조종 button is held
        self.plan = None
        self.next_trial_id = 1

        # camera calibration
        self.board = {'cols': cam.DEFAULT_COLS, 'rows': cam.DEFAULT_ROWS,
                      'square_mm': cam.DEFAULT_SQUARE_MM}
        self.frame = None
        self.frame_seq = 0
        self.live_corners = None
        self.live_view = None
        self.samples = []           # dicts: file, corners, view, size
        self.cam_result = saved.get('camera', {}).get('result')
        self.undistort = None
        self.undistort_on = False
        if self.cam_result:
            self.undistort = cam.undistorter(self.cam_result)
        self.cam_busy = None

        # imu
        self.imu_sampling = None    # list while sampling
        self.imu_result = saved.get('imu')

        self.subs = {}
        topics = robot.get('topics') or {}
        self.topics = {
            'odom': 'odom', 'scan': 'scan', 'ground_truth': 'ground_truth',
            'battery': 'battery/voltage', 'camera': 'camera/image_raw', 'imu': 'imu_raw',
        }
        self.topics.update(topics)
        self.subs['odom'] = self.create_subscription(Odometry, self.topics['odom'], self.on_odom, 20)
        self.subs['scan'] = self.create_subscription(
            LaserScan, self.topics['scan'], self.on_scan, qos_profile_sensor_data)
        self.subs['ground_truth'] = self.create_subscription(
            PoseStamped, self.topics['ground_truth'], self.on_gt, 20)
        self.subs['battery'] = self.create_subscription(
            Float32, self.topics['battery'], self.on_battery, 10)

        # 관제: Nav2 state, map-frame pose, plan, lidar in map frame
        self.start_pose = None          # (x, y, yaw) from poses.yaml, set by the fleet
        self.map_from_odom = None       # AMCL correction (map -> odom)
        self.amcl = None
        self.nav_plan = []              # Nav2 global plan, map frame (self.plan is the calibration motion)
        self.trail = collections.deque(maxlen=600)
        self.nav = {'state': 'idle', 'since': time.time(), 'distance': None, 'eta': None,
                    'recoveries': 0, 'nav_time': None, 'goal': None, 'target': None, 'target_label': None}
        self.cmd = (0.0, 0.0)
        self.scan_msg = None
        self.lidar_offset = None
        self.odom_wall = None
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, 10)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status', self.on_nav_status, 10)
        self.create_subscription(NavigateToPose.Impl.FeedbackMessage, 'navigate_to_pose/_action/feedback',
                                 self.on_nav_feedback, 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        # lidar collision monitor (cafe_navigation.launch.xml): what it is doing to Nav2's command now
        self.collision = {'action': 0, 'polygon': '', 'since': time.time(), 'count': 0}
        if CollisionMonitorState is not None:
            self.create_subscription(CollisionMonitorState, 'collision_monitor_state', self.on_collision, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None
        self.nav_target = None          # name of the place the dashboard sent this robot to
        # traffic (pinky_dashboard.traffic): hold = '' (go) / 'wait' / 'yield:<pocket>'. serve_tour listens and
        # pauses its tour while held; latched so a tour started later still sees it.
        self.hold = ''
        self.hold_pub = self.create_publisher(String, 'traffic/hold', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.hold_pub.publish(String(data=''))
        # the drink is on the tray (the arm; the dashboard's 음료 올림 or its simulated arm): serve_tour --wait-load
        self.loaded_pub = self.create_publisher(String, 'tray/loaded', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # 서빙 운영 (serve_tour --service): its state, and the sim-only drink buttons
        self.service = {}
        self.create_subscription(String, 'service/state', self.on_service, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.taken_pub = self.create_publisher(String, 'tray/taken', latched)
        self.move_pub = self.create_publisher(String, 'service/move', latched)
        self.retry_pub = self.create_publisher(String, 'service/retry', latched)   # 실패 뒤 "다시 시도" (serve_tour free)
        self.loaded_msg = {}            # last tray/loaded (whoever sent it: the arm itself, or us)
        self.create_subscription(String, 'tray/loaded', self.on_loaded, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pickup_pub = self.create_publisher(String, 'traffic/pickup_free', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ring_pub = self.create_publisher(String, 'traffic/ring', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ring_cmd = None            # two-way loop: {"go": "cw"|"ccw"|"", "bay": bool, "enter": bool} (traffic/ring)
        self.traffic = None             # this robot's part in a give-way episode (set by the traffic manager)
        self.route = []                 # serve_tour: current goal + every later stop (traffic/route, latched)
        self.route_pocket = ''          # serve_tour: give-way pocket it can still take ('' = none now)
        self.create_subscription(String, 'traffic/route', self.on_route, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cancel_client = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self.backup_client = ActionClient(self, BackUp, 'backup')
        self.tf_buffer = tf2_ros.Buffer()
        try:        # only the static lidar mount is needed
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, static_only=True)
        except TypeError:
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.set_camera_topic(self.topics['camera'])
        self.set_imu_topic(self.topics['imu'])

        self.param_client = self.create_client(GetParameters, 'pinky_bringup/get_parameters')
        self.timer = self.create_timer(1.0 / CONTROL_HZ, self.control_tick)
        self.detect_thread = threading.Thread(target=self.detect_loop, daemon=True)
        self.detect_thread.start()
        threading.Thread(target=self.load_captures, daemon=True).start()
        where = f'ROS_DOMAIN_ID {robot["domain_id"]}' + (f', namespace {self.get_namespace()}'
                                                          if self.get_namespace() != '/' else '')
        self.note(f'{robot["name"]} 연결 ({where}), 데이터 폴더 {data_dir}')

    # ---------------------------------------------------------------- utils
    def set_initial_pose(self, x, y, yaw, sd_xy=0.04, sd_yaw=0.08):
        """AMCL restarts from this map pose (the overhead camera's marker pose)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = sd_xy ** 2
        cov[35] = sd_yaw ** 2
        msg.pose.covariance = cov
        for _ in range(3):           # AMCL may miss the first one right after it starts
            self.initial_pub.publish(msg)
            time.sleep(0.1)

    def note(self, text, level='info'):
        with self.lock:
            self.log.append({'t': time.strftime('%H:%M:%S'), 'level': level, 'text': text})
        (self.get_logger().warning if level == 'warn' else self.get_logger().info)(text)

    def rate(self, key):
        return self.rates.setdefault(key, Rate())

    def topic_alive(self, key, max_age=1.5):
        age = self.rate(key).age()
        return age is not None and age < max_age

    def load_saved(self):
        if self._saved is None:
            try:
                with open(self.calib_file) as f:
                    self._saved = yaml.safe_load(f) or {}
            except FileNotFoundError:
                self._saved = {}
        return self._saved

    def write_saved(self, section, value):
        with self.lock:
            data = dict(self.load_saved())
            data[section] = value
            os.makedirs(self.data_dir, exist_ok=True)
            with open(self.calib_file, 'w') as f:
                f.write(f'# {self.robot["name"]} ({self.robot["id"]}) Pinky Pro 캘리브레이션 결과 (pinky_dashboard가 씀)\n')
                yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
            self._saved = data
        return self.calib_file

    # ---------------------------------------------------------------- callbacks
    def on_odom(self, msg):
        p = msg.pose.pose
        with self.lock:
            now = time.monotonic()
            if self.odom_wall is not None and now - self.odom_wall > ODOM_RESET_S:
                self.map_from_odom, self.amcl = None, None     # odom restarted from zero
                self.trail.clear()
            self.odom_wall = now
            self.rate('odom').tick()
            self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
            self.odom_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
            mp = self.map_pose()
            if mp and (not self.trail or math.hypot(self.trail[-1][0] - mp[0], self.trail[-1][1] - mp[1]) > 0.02):
                self.trail.append((round(mp[0], 3), round(mp[1], 3)))
            if self.trial and self.trial['state'] == 'running':
                path = self.trial['path']
                if not path or math.hypot(path[-1][0] - self.odom[0], path[-1][1] - self.odom[1]) > 0.005 \
                        or abs(odo.wrap(path[-1][2] - self.odom[2])) > 0.05:
                    path.append(list(self.odom))

    def on_gt(self, msg):
        p = msg.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        with self.lock:
            self.rate('ground_truth').tick()
            t = self.trial
            if t and t['state'] in ('running', 'settling') and self.gt is not None:
                t['_gt_turn'] += odo.wrap(pose[2] - self.gt[2])
                gp = t['gt_path']
                if not gp or math.hypot(gp[-1][0] - pose[0], gp[-1][1] - pose[1]) > 0.005:
                    gp.append(list(pose))
            self.gt = pose

    def on_scan(self, msg):
        with self.lock:
            self.scan_msg = msg
            self.rate('scan').tick()
            r = np.asarray(msg.ranges, dtype=float)
            valid = r[np.isfinite(r) & (r > msg.range_min)]
            self.scan_summary = {'n': int(len(r)), 'min': float(valid.min()) if len(valid) else None}

    def on_amcl(self, msg):
        p = msg.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        cov = msg.pose.covariance
        with self.lock:
            self.rate('amcl').tick()
            if self.odom is not None:
                self.map_from_odom = compose(pose, inverse(self.odom))
            self.amcl = {'pose': pose, 'std': math.sqrt(max(cov[0], 0) + max(cov[7], 0)),
                         'yaw_std': math.sqrt(max(cov[35], 0))}

    def on_plan(self, msg):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        if len(pts) > 200:
            step = len(pts) / 200
            pts = [pts[int(i * step)] for i in range(200)] + [pts[-1]]
        with self.lock:
            self.nav_plan = [(round(x, 3), round(y, 3)) for x, y in pts]
            if msg.poses:
                g = msg.poses[-1].pose
                self.nav['goal'] = (g.position.x, g.position.y, yaw_of(g.orientation))

    def on_nav_status(self, msg):
        if not msg.status_list:
            return
        latest = max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
        state = NAV_STATE.get(latest.status, 'idle')
        with self.lock:
            mine = self.goal_handle is not None and \
                bytes(latest.goal_info.goal_id.uuid) == bytes(self.goal_handle.goal_id.uuid)
            if not mine and self.nav_target is not None:      # someone else (serve_tour, RViz) took over
                self.nav_target = None
                self.nav.update(target=None, target_label=None)
            if state == self.nav['state']:
                return
            self.nav.update(state=state, since=time.time())
            if state != 'navigating':
                self.nav.update(distance=None, eta=None)
        level = 'warn' if state in ('aborted',) else 'info'
        self.note(f'Nav2: {NAV_TEXT.get(state, state)}', level)

    def on_nav_feedback(self, msg):
        f = msg.feedback
        with self.lock:
            self.nav.update(distance=float(f.distance_remaining),
                            eta=f.estimated_time_remaining.sec + f.estimated_time_remaining.nanosec * 1e-9,
                            nav_time=f.navigation_time.sec + f.navigation_time.nanosec * 1e-9,
                            recoveries=int(f.number_of_recoveries))

    def on_cmd(self, msg):
        with self.lock:
            self.rate('cmd_vel').tick()
            self.cmd = (msg.linear.x, msg.angular.z)

    # ---------------------------------------------------------------- 명령: Nav2 goals
    def go_to(self, name, pose, label, timeout=3.0):
        """Send a NavigateToPose goal (map frame) and wait until Nav2 accepts it."""
        if not self.nav_client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError(f'{self.robot["name"]}: Nav2가 꺼져 있습니다 (실행 탭에서 Nav2를 먼저 켜세요)')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose[0]), float(pose[1])
        goal.pose.pose.orientation.z = math.sin(pose[2] / 2)
        goal.pose.pose.orientation.w = math.cos(pose[2] / 2)
        future = self.nav_client.send_goal_async(goal)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        if not future.done() or not future.result().accepted:
            raise RuntimeError(f'{self.robot["name"]}: Nav2가 목표를 받지 않았습니다')
        with self.lock:
            self.goal_handle = future.result()
            self.nav_target = name
            self.nav.update(target=name, target_label=label)
        self.note(f'명령: {label}(으)로 이동 ({pose[0]:.3f}, {pose[1]:.3f})')
        return name

    def cancel_goal(self):
        with self.lock:
            handle = self.goal_handle
        if handle is None or self.nav['state'] not in ('navigating', 'canceling'):
            raise RuntimeError(f'{self.robot["name"]}: 진행 중인 이동이 없습니다')
        handle.cancel_goal_async()
        self.note('명령: 이동 취소')

    def on_loaded(self, msg):
        try:
            self.loaded_msg = json.loads(msg.data or '{}')
        except ValueError:
            self.loaded_msg = {}

    def on_service(self, msg):
        try:
            self.service = json.loads(msg.data or '{}')
        except ValueError:
            self.service = {}

    def tray_loaded(self, table, by='대시보드', stop=None):
        """Simulator stand-in for the arm: a drink for `table` is on the tray (serve_tour --service leaves).
        stop: which serving stop at that table (free driving, e.g. serve_T3_v), chosen by the dashboard."""
        msg = {'table': table, 'by': by, 't': time.time()}
        if stop:
            msg['stop'] = stop
        self.loaded_pub.publish(String(data=json.dumps(msg)))
        self.note(f'음료 올림: {table}' + (f' · {stop}' if stop and stop != f'serve_{table}' else '') + f' ({by})')

    def service_retry(self, by='대시보드'):
        """A robot stuck after a failure: recover and try again now (serve_tour free driving)."""
        self.retry_pub.publish(String(data=json.dumps({'by': by, 't': time.time()})))
        self.note(f'다시 시도 ({by})')

    def tray_taken(self, by='대시보드'):
        """Simulator stand-in for the tray sensor: the guest took the drink."""
        self.taken_pub.publish(String(data=json.dumps({'by': by, 't': time.time()})))
        self.note(f'음료 가져감 ({by})')

    def service_move(self, zone, why=''):
        self.move_pub.publish(String(data=json.dumps({'zone': zone, 't': time.time()})))
        self.note(f'{zone}(으)로 옮김' + (f' — {why}' if why else ''))

    def set_pickup_free(self, names):
        """Tell serve_tour which pickup zones it may park in (traffic/pickup_free, JSON list, latched)."""
        data = json.dumps(sorted(names))
        if data != getattr(self, '_pickup_free', None):
            self._pickup_free = data
            self.pickup_pub.publish(String(data=data))

    def set_ring(self, cmd):
        """Two-way loop: the way to take, the bay, entering the pickup spot (traffic/ring, JSON, latched)."""
        if cmd != self.ring_cmd:
            self.ring_cmd = dict(cmd)
            self.ring_pub.publish(String(data=json.dumps(cmd)))

    def set_hold(self, value):
        self.hold = value
        self.hold_pub.publish(String(data=value))

    def cancel_all_goals(self, timeout=2.0):
        """Cancel every navigate_to_pose goal, whoever sent it (serve_tour, RViz, us)."""
        if not self.cancel_client.wait_for_service(timeout_sec=timeout):
            return False
        future = self.cancel_client.call_async(CancelGoal.Request())   # zero id + zero stamp = all goals
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        return future.done()

    def back_up(self, distance, speed=0.06, timeout=3.0):
        """Nav2 BackUp behavior (straight back, collision-checked). Returns the result future or None."""
        if not self.backup_client.wait_for_server(timeout_sec=timeout):
            return None
        goal = BackUp.Goal()
        goal.target.x = float(distance)
        goal.speed = float(speed)
        goal.time_allowance = Duration(sec=int(distance / speed * 2.5) + 5)
        future = self.backup_client.send_goal_async(goal)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        if not future.done() or not future.result().accepted:
            return None
        return future.result().get_result_async()

    def on_collision(self, msg):
        a, started = int(msg.action_type), False
        with self.lock:
            if a != self.collision['action']:
                started = bool(a)
                self.collision['count'] += started
                self.collision.update(action=a, polygon=msg.polygon_name, since=time.time())
        if started:
            self.note(f'충돌 감시: {COLLISION_LABEL.get(a, a)} ({msg.polygon_name})', 'warn')

    def on_route(self, msg):
        """serve_tour's rest of the tour: a list of points, or {"pts": [...], "pocket": name or ""}
        (pocket = the give-way pocket it can still take: on a U-turn exit, before the half circle)."""
        try:
            data = json.loads(msg.data or '[]')
        except ValueError:
            data = []
        if isinstance(data, dict):
            self.route = [tuple(p) for p in data.get('pts', [])]
            self.route_pocket = data.get('pocket') or ''
        else:
            self.route = [tuple(p) for p in data]
            self.route_pocket = ''

    def remaining_plan(self, pose, ahead=None, route=False):
        """Where the robot will drive, from its own position: the Nav2 plan from the point nearest the
        robot onward, then (route=True) straight lines through serve_tour's later stops. Optionally only
        the first `ahead` metres."""
        if pose is None:
            return []
        plan = self.nav_plan if self.nav['state'] == 'navigating' else []
        pts = []
        if plan:
            i = min(range(len(plan)), key=lambda k: (plan[k][0] - pose[0]) ** 2 + (plan[k][1] - pose[1]) ** 2)
            pts = list(plan[i:])
        if route and self.route:
            later = self.route[1:] if plan else self.route      # route[0] is the goal the plan ends at
            for goal in later:
                start = pts[-1] if pts else (pose[0], pose[1])
                n = max(1, int(math.hypot(goal[0] - start[0], goal[1] - start[1]) / 0.05))
                pts += [(start[0] + (goal[0] - start[0]) * k / n, start[1] + (goal[1] - start[1]) * k / n)
                        for k in range(1, n + 1)]
        out, length, last = [(pose[0], pose[1])], 0.0, (pose[0], pose[1])
        for pt in pts:
            length += math.hypot(pt[0] - last[0], pt[1] - last[1])
            out.append(pt)
            last = pt
            if ahead is not None and length >= ahead:
                break
        return out if len(out) > 1 else []

    def heading_to(self, name):
        """True while this robot is on its way to (or parked at) the named place by a dashboard command."""
        return self.nav_target == name and self.nav['state'] in ('navigating', 'canceling')

    def map_pose(self):
        """Best robot pose on the cafe map: AMCL (corrected odom) > ground truth (sim) > start pose + odom."""
        if self.odom is not None and self.map_from_odom is not None:
            return compose(self.map_from_odom, self.odom) + ('amcl',)
        if self.gt is not None and self.topic_alive('ground_truth'):
            return self.gt + ('ground_truth',)
        if self.odom is not None and self.start_pose is not None:
            return compose(self.start_pose, self.odom) + ('odom',)
        return None

    def scan_points(self, pose):
        """Lidar hits in the map frame (every 2nd beam), using the static base -> lidar mount."""
        msg = self.scan_msg
        if msg is None or pose is None or not self.topic_alive('scan'):
            return []
        if self.lidar_offset is None:
            for base in ('base_footprint', 'base_link'):
                try:
                    t = self.tf_buffer.lookup_transform(base, msg.header.frame_id, rclpy_time_zero())
                    tr, q = t.transform.translation, t.transform.rotation
                    self.lidar_offset = (tr.x, tr.y, yaw_of(q))
                    break
                except Exception:
                    continue
        off = self.lidar_offset or (0.0, 0.0, 0.0)
        r = np.asarray(msg.ranges, dtype=float)[::2]
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment * 2
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 4.0))
        r, a = r[ok], a[ok]
        lidar = compose(pose[:3], off)
        ang = lidar[2] + a
        xs, ys = lidar[0] + r * np.cos(ang), lidar[1] + r * np.sin(ang)
        return np.round(np.stack([xs, ys], axis=1), 3).tolist()

    def on_battery(self, msg):
        with self.lock:
            self.rate('battery').tick()
            self.battery = float(msg.data)

    def on_imu(self, msg):
        q = msg.orientation
        yaw = yaw_of(q)
        g, a = msg.angular_velocity, msg.linear_acceleration
        with self.lock:
            self.rate('imu').tick()
            prev = self.imu
            self.imu = {'gyro': [g.x, g.y, g.z], 'accel': [a.x, a.y, a.z], 'yaw': yaw}
            if self.imu_sampling is not None:
                self.imu_sampling.append((g.x, g.y, g.z, a.x, a.y, a.z))
            t = self.trial
            if t and t['state'] in ('running', 'settling') and prev is not None:
                t['_imu_turn'] += odo.wrap(yaw - prev['yaw'])
                if t['kind'] == 'rotate' and t['state'] == 'running':
                    t['_gyro_pairs'].append((g.z, self.odom_twist[1]))

    def on_image(self, msg):
        try:
            frame = image_to_bgr(msg)
        except ValueError as error:
            self.rate('camera').tick()
            if self.frame_seq % 100 == 0:
                self.note(str(error), 'warn')
            self.frame_seq += 1
            return
        with self.lock:
            self.rate('camera').tick()
            self.frame = frame
            self.frame_seq += 1

    # ---------------------------------------------------------------- topic config
    def set_camera_topic(self, topic):
        with self.lock:
            if 'camera' in self.subs:
                self.destroy_subscription(self.subs['camera'])
            self.rates.pop('camera', None)
            self.frame = None
            self.topics['camera'] = topic
            mtype = CompressedImage if topic.endswith('/compressed') else Image
            self.subs['camera'] = self.create_subscription(mtype, topic, self.on_image, qos_profile_sensor_data)

    def set_imu_topic(self, topic):
        with self.lock:
            if 'imu' in self.subs:
                self.destroy_subscription(self.subs['imu'])
            self.rates.pop('imu', None)
            self.imu = None
            self.topics['imu'] = topic
            self.subs['imu'] = self.create_subscription(Imu, topic, self.on_imu, qos_profile_sensor_data)

    # ---------------------------------------------------------------- motion
    def publish_cmd(self, linear, angular):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(linear), float(angular)
        self.cmd_pub.publish(msg)

    def teleop(self, linear, angular):
        """수동 조종: the page repeats this while a button is held; control_tick publishes it and stops
        the robot TELEOP_DEADMAN_S after the last repeat (page closed, network lost, button released)."""
        lin = max(-TELEOP_MAX[0], min(TELEOP_MAX[0], float(linear)))
        ang = max(-TELEOP_MAX[1], min(TELEOP_MAX[1], float(angular)))
        with self.lock:
            if self.trial and self.trial['state'] in ('running', 'settling'):
                raise RuntimeError(f'{self.robot["name"]}: 캘리브레이션 시험 중입니다')
            if lin == 0.0 and ang == 0.0:
                if self.teleop_cmd:
                    self.teleop_cmd = None
                    self.publish_cmd(0.0, 0.0)
                return [0.0, 0.0]
            if not self.teleop_cmd:
                self.note(f'수동 조종 시작 ({lin:+.2f} m/s, {ang:+.2f} rad/s)')
            self.teleop_cmd = (lin, ang, time.monotonic())
            self.publish_cmd(lin, ang)
            return [lin, ang]

    def teleop_tick(self):
        c = self.teleop_cmd
        if not c:
            return
        if time.monotonic() - c[2] > TELEOP_DEADMAN_S:
            self.teleop_cmd = None
            self.publish_cmd(0.0, 0.0)
            return
        self.publish_cmd(c[0], c[1])

    def estop(self):
        with self.lock:
            self.teleop_cmd = None
            if self.trial and self.trial['state'] in ('running', 'settling'):
                self.finish_trial('aborted', '비상 정지')
        for _ in range(3):
            self.publish_cmd(0.0, 0.0)
        self.note('비상 정지: cmd_vel 0 발행', 'warn')

    def start_trial(self, kind, target, direction, speed):
        with self.lock:
            if self.trial and self.trial['state'] in ('running', 'settling'):
                raise RuntimeError('이미 시험이 진행 중입니다')
            if self.odom is None or (self.rate('odom').age() or 99) > ODOM_STALE_S:
                raise RuntimeError(f'{self.robot["name"]}: {self.resolve_topic_name(self.topics["odom"])} 이 들어오지 않습니다 (로봇 또는 시뮬을 먼저 켜세요)')
            if kind not in ('straight', 'rotate'):
                raise ValueError(kind)
            target_si = float(target) if kind == 'straight' else math.radians(float(target))
            self.plan = odo.MotionPlan(kind, target_si, direction, speed, self.odom)
            gt_live = self.gt is not None and (self.rate('ground_truth').age() or 99) < 1.0
            imu_live = self.imu is not None and (self.rate('imu').age() or 99) < 1.0
            self.trial = {
                'id': self.next_trial_id, 'kind': kind, 'direction': 1 if direction >= 0 else -1,
                'target': target_si, 'speed': speed, 'state': 'running',
                'started': time.time(), 'start_wall': time.monotonic(),
                'odom': None, 'gt': None, 'imu': None, 'manual': None, 'estimate': None,
                'progress': 0.0, 'path': [list(self.odom)], 'gt_path': [],
                'odom0': list(self.odom), 'gt0': list(self.gt) if gt_live else None,
                'imu_live': imu_live, 'gyro_unit': None, 'message': '',
                '_gt_turn': 0.0, '_imu_turn': 0.0, '_gyro_pairs': [], '_settle_until': None,
                'time': time.strftime('%H:%M:%S'),
            }
            self.next_trial_id += 1
            self.trials.append(self.trial)
            what = f'직진 {target_si:.3f} m' if kind == 'straight' else f'회전 {float(target):.0f}°'
            self.note(f'시험 #{self.trial["id"]} 시작: {what}, 방향 {"+" if direction >= 0 else "-"}')
            return self.trial['id']

    def control_tick(self):
        with self.lock:
            t = self.trial
            if not t or t['state'] not in ('running', 'settling'):
                self.teleop_tick()
                return
            now = time.monotonic()
            if (self.rate('odom').age() or 99) > ODOM_STALE_S:
                self.finish_trial('aborted', '/odom 끊김')
                self.publish_cmd(0.0, 0.0)
                return
            if t['state'] == 'running':
                if now - t['start_wall'] > self.plan.timeout():
                    self.finish_trial('aborted', '시간 초과')
                    self.publish_cmd(0.0, 0.0)
                    return
                lin, ang, done = self.plan.step(self.odom, 1.0 / CONTROL_HZ)
                t['progress'] = self.plan.progress
                self.publish_cmd(lin, ang)
                if done:
                    t['state'] = 'settling'
                    t['_settle_until'] = now + SETTLE_S
                return
            # settling: hold zero, then measure
            self.publish_cmd(0.0, 0.0)
            self.plan.update(self.odom)
            if now >= t['_settle_until']:
                self.measure_trial()

    def measure_trial(self):
        t = self.trial
        x0, y0, _ = t['odom0']
        if t['kind'] == 'straight':
            t['odom'] = math.hypot(self.odom[0] - x0, self.odom[1] - y0)
            if t['gt0'] is not None and self.gt is not None:
                t['gt'] = math.hypot(self.gt[0] - t['gt0'][0], self.gt[1] - t['gt0'][1])
        else:
            t['odom'] = abs(self.plan.turned)
            if t['gt0'] is not None:
                t['gt'] = abs(t['_gt_turn'])
            if t['imu_live']:
                t['imu'] = abs(t['_imu_turn'])
                t['gyro_unit'] = calib_imu.gyro_unit(t['_gyro_pairs'])
        t['progress'] = self.plan.progress
        auto = t['gt'] is not None or t['imu'] is not None
        t['state'] = 'done' if auto else 'measure'
        self.plan = None
        msg = f'시험 #{t["id"]} 끝: odom {fmt_trial(t, t["odom"])}'
        if t['gt'] is not None:
            msg += f', ground_truth {fmt_trial(t, t["gt"])}'
        if t['imu'] is not None:
            msg += f', IMU {fmt_trial(t, t["imu"])}'
        if not auto:
            msg += ' — 실측값을 입력하세요'
        self.note(msg)

    def finish_trial(self, state, message):
        t = self.trial
        t['state'] = state
        t['message'] = message
        self.plan = None
        self.note(f'시험 #{t["id"]} 중단: {message}', 'warn')

    def set_manual(self, trial_id, value):
        """value: straight -> actual distance in mm; rotate -> heading error in deg (+ = turned more)."""
        with self.lock:
            t = self.find_trial(trial_id)
            if t['odom'] is None:
                raise RuntimeError('끝난 시험에만 실측값을 넣을 수 있습니다')
            if value is None:
                t['manual'] = None
            elif t['kind'] == 'straight':
                t['manual'] = float(value) / 1000.0
            else:
                t['manual'] = t['target'] + math.radians(float(value))
            t['manual_input'] = value
            if t['state'] == 'measure':
                t['state'] = 'done'

    def delete_trial(self, trial_id):
        with self.lock:
            t = self.find_trial(trial_id)
            if t is self.trial and t['state'] in ('running', 'settling'):
                raise RuntimeError('진행 중인 시험은 먼저 정지하세요')
            self.trials.remove(t)
            if t is self.trial:
                self.trial = None

    def find_trial(self, trial_id):
        for t in self.trials:
            if t['id'] == int(trial_id):
                return t
        raise KeyError(f'시험 #{trial_id} 없음')

    def set_params(self, radius, separation, source='직접 입력'):
        with self.lock:
            self.params = {'wheel_radius': float(radius), 'wheel_separation': float(separation)}
            self.params_source = source

    def read_robot_params(self, timeout=2.0):
        if not self.param_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{self.robot["name"]}: pinky_bringup 노드가 없습니다 (실물 bringup이 켜져 있어야 함)')
        req = GetParameters.Request(names=['wheel_radius', 'wheel_separation'])
        future = self.param_client.call_async(req)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        if not future.done():
            raise RuntimeError('파라미터 응답 시간 초과')
        values = [v.double_value for v in future.result().values]
        self.set_params(values[0], values[1], '/pinky_bringup 에서 읽음')
        return self.params

    def odom_summary(self):
        with self.lock:
            return odo.summarize(self.trials, self.params['wheel_radius'], self.params['wheel_separation'])

    def save_odom(self):
        s = self.odom_summary()
        prop = s['proposed']
        value = {
            'wheel_radius': round(prop['wheel_radius'], 6),
            'wheel_separation': round(prop['wheel_separation'], 6),
            'previous': {k: round(v, 6) for k, v in s['current'].items()},
            'trials': {
                'straight': s['wheel_radius']['n'] if s['wheel_radius'] else 0,
                'rotate': s['wheel_separation']['n'] if s['wheel_separation'] else 0,
            },
            'std': {
                'wheel_radius': round(s['wheel_radius']['std'], 7) if s['wheel_radius'] else None,
                'wheel_separation': round(s['wheel_separation']['std'], 7) if s['wheel_separation'] else None,
            },
            'updated': time.strftime('%Y-%m-%d %H:%M:%S'),
            'launch': self.bringup_command(prop),
        }
        path = self.write_saved('odometry', value)
        self.note(f'오도메트리 저장: r={value["wheel_radius"]}, sep={value["wheel_separation"]} → {path}')
        return value

    def bringup_command(self, params):
        """Command to run on this robot's Raspberry Pi so bringup uses the calibrated values."""
        return (f'ROS_DOMAIN_ID={self.robot["domain_id"]} ros2 launch pinky_bringup bringup_robot.launch.xml '
                f'wheel_radius:={params["wheel_radius"]:.6f} '
                f'wheel_separation:={params["wheel_separation"]:.6f}')

    # ---------------------------------------------------------------- camera
    def detect_loop(self):
        seen = -1
        while self.context.ok():
            time.sleep(0.15)
            with self.lock:
                frame, seq, board = self.frame, self.frame_seq, dict(self.board)
            if frame is None or seq == seen:
                if frame is None:
                    self.live_corners = None
                continue
            seen = seq
            corners = cam.find_corners(frame, board['cols'], board['rows'], fast=True)
            view = cam.view_params(corners, board['cols'], board['rows'],
                                   (frame.shape[1], frame.shape[0])) if corners is not None else None
            with self.lock:
                self.live_corners, self.live_view = corners, view

    def preview_jpeg(self, width=None):
        with self.lock:
            frame, corners, board = self.frame, self.live_corners, self.board
            und = self.undistort if self.undistort_on else None
        if frame is None:
            return None
        if und is not None:
            out = und(frame)
        else:
            out = cam.draw_overlay(frame, corners, board['cols'], board['rows'])
        if width and out.shape[1] > width:
            out = cv2.resize(out, None, fx=width / out.shape[1], fy=width / out.shape[1])
        ok, buf = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None

    def set_board(self, cols, rows, square_mm):
        with self.lock:
            changed = (int(cols), int(rows)) != (self.board['cols'], self.board['rows'])
            self.board = {'cols': int(cols), 'rows': int(rows), 'square_mm': float(square_mm)}
        if changed:
            threading.Thread(target=self.redetect_all, daemon=True).start()

    def add_sample(self, image, filename, source):
        board = self.board
        corners = cam.find_corners(image, board['cols'], board['rows'])
        if corners is None:
            return None
        size = (image.shape[1], image.shape[0])
        sample = {'file': filename, 'corners': corners, 'size': size, 'source': source,
                  'view': cam.view_params(corners, board['cols'], board['rows'], size), 'error': None}
        with self.lock:
            if self.samples and self.samples[0]['size'] != size:
                raise RuntimeError(f'이미지 크기가 다릅니다 {size} ≠ {self.samples[0]["size"]}')
            self.samples.append(sample)
        return sample

    def capture(self):
        with self.lock:
            frame = None if self.frame is None else self.frame.copy()
        if frame is None:
            raise RuntimeError(f'{self.resolve_topic_name(self.topics["camera"])} 영상이 없습니다')
        name = os.path.join(self.img_dir, time.strftime('%Y%m%d_%H%M%S_') + f'{len(self.samples) + 1:02d}.png')
        sample = self.add_sample(frame, name, 'live')
        if sample is None:
            raise RuntimeError(f'체커보드({self.board["cols"]}×{self.board["rows"]} 내부 코너)를 찾지 못했습니다')
        cv2.imwrite(name, frame)
        self.note(f'캡처 {len(self.samples)}장째: {os.path.basename(name)}')
        return len(self.samples)

    def load_dir(self, path):
        path = os.path.expanduser(path)
        files = sorted(f for ext in ('*.png', '*.jpg', '*.jpeg', '*.bmp')
                       for f in glob.glob(os.path.join(path, ext)))
        if not files:
            raise RuntimeError(f'{path} 에 이미지가 없습니다')
        known = {s['file'] for s in self.samples}
        added = missed = 0
        for f in files:
            if f in known:
                continue
            image = cv2.imread(f)
            if image is not None and self.add_sample(image, f, 'folder'):
                added += 1
            else:
                missed += 1
        self.note(f'폴더 {path}: {added}장 추가, {missed}장 체커보드 못 찾음')
        return {'added': added, 'missed': missed}

    def load_captures(self):
        files = sorted(glob.glob(os.path.join(self.img_dir, '*.png')))
        for f in files:
            image = cv2.imread(f)
            if image is not None:
                try:
                    self.add_sample(image, f, 'live')
                except RuntimeError:
                    pass
        if files:
            self.note(f'이전 캡처 {len(self.samples)}장 불러옴')

    def redetect_all(self):
        with self.lock:
            old = list(self.samples)
            self.samples = []
        for s in old:
            image = cv2.imread(s['file'])
            if image is not None:
                self.add_sample(image, s['file'], s['source'])
        self.note(f'보드 크기 변경: {len(self.samples)}/{len(old)}장에서 코너 다시 찾음')

    def delete_sample(self, index):
        with self.lock:
            s = self.samples.pop(int(index))
        if s['source'] == 'live' and s['file'].startswith(self.img_dir):
            try:
                os.remove(s['file'])
            except OSError:
                pass

    def clear_samples(self):
        with self.lock:
            samples, self.samples = self.samples, []
        for s in samples:
            if s['source'] == 'live' and s['file'].startswith(self.img_dir):
                try:
                    os.remove(s['file'])
                except OSError:
                    pass

    def thumb(self, index, width=200):
        with self.lock:
            s = self.samples[int(index)]
            board = self.board
        image = cv2.imread(s['file'])
        if image is None:
            return None
        image = cam.draw_overlay(image, s['corners'], board['cols'], board['rows'])
        image = cv2.resize(image, None, fx=width / image.shape[1], fy=width / image.shape[1])
        ok, buf = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        return buf.tobytes() if ok else None

    def calibrate_camera(self):
        with self.lock:
            samples = list(self.samples)
            board = dict(self.board)
        if not samples:
            raise RuntimeError('캡처한 이미지가 없습니다')
        self.cam_busy = '계산 중'
        try:
            result = cam.calibrate([s['corners'] for s in samples], board['cols'], board['rows'],
                                   board['square_mm'], samples[0]['size'])
        finally:
            self.cam_busy = None
        result['topic'] = self.topics['camera']
        with self.lock:
            for s, e in zip(samples, result['per_view_error']):
                s['error'] = e
            self.cam_result = result
            self.undistort = cam.undistorter(result)
        self.note(f'카메라 캘리브레이션: {len(samples)}장, RMS {result["rms"]:.3f} px')
        return result

    def save_camera(self):
        with self.lock:
            result = self.cam_result
        if not result:
            raise RuntimeError('먼저 캘리브레이션을 계산하세요')
        path = cam.save(result, self.cam_dir)
        self.write_saved('camera', {'file': path, 'result': result})
        self.note(f'카메라 저장: {path}')
        return path

    # ---------------------------------------------------------------- imu
    def sample_imu(self, seconds):
        with self.lock:
            if (self.rate('imu').age() or 99) > 1.0:
                raise RuntimeError(f'{self.resolve_topic_name(self.topics["imu"])} 가 들어오지 않습니다')
            self.imu_sampling = []
        try:
            time.sleep(float(seconds))
        finally:
            with self.lock:
                samples, self.imu_sampling = self.imu_sampling, None
        result = calib_imu.rest_stats(samples)
        result['seconds'] = float(seconds)
        result['topic'] = self.topics['imu']
        result['time'] = time.strftime('%Y-%m-%d %H:%M:%S')
        with self.lock:
            self.imu_result = result
        self.note(f'IMU 정지 측정 {len(samples)}개: |a|={result["accel_norm"]:.3f}, '
                  f'gyro bias z={result["gyro_bias"][2]:.4f}')
        return result

    def save_imu(self):
        with self.lock:
            result = self.imu_result
        if not result:
            raise RuntimeError('먼저 정지 측정을 하세요')
        path = self.write_saved('imu', result)
        self.note(f'IMU 결과 저장 → {path}')
        return path

    # ---------------------------------------------------------------- snapshot for the UI
    def monitor(self, full):
        """관제 data; full adds trail, plan and lidar points."""
        mp = self.map_pose()
        out = {'pose': mp, 'nav': dict(self.nav), 'cmd': self.cmd, 'collision': dict(self.collision),
               'service': dict(self.service),
               'amcl': self.amcl and {'std': self.amcl['std'], 'yaw_std': self.amcl['yaw_std']},
               'loc_error': None}
        if mp and mp[3] == 'amcl' and self.gt is not None and self.topic_alive('ground_truth'):
            out['loc_error'] = {'pos': math.hypot(mp[0] - self.gt[0], mp[1] - self.gt[1]),
                                'yaw': abs(odo.wrap(mp[2] - self.gt[2]))}
        if full:
            out['plan'] = self.nav_plan
            # serve_tour: the rest of the tour from here (FollowPath legs too, which Nav2 does not report)
            out['route'] = self.remaining_plan(mp, route=True) if self.route else []
            out['route_pocket'] = self.route_pocket
            out['trail'] = list(self.trail)
            out['scan_pts'] = self.scan_points(mp)
        return out

    def snapshot(self, monitor=False):
        with self.lock:
            topics = {}
            for key, name in self.topics.items():
                r = self.rates.get(key)
                topics[key] = {'name': self.resolve_topic_name(name), 'hz': round(r.hz(), 1) if r else 0.0,
                               'age': round(r.age(), 2) if r and r.age() is not None else None}
            trials = [public_trial(t) for t in self.trials]
            alive = topics['odom']['age'] is not None and topics['odom']['age'] < 1.5
            summary = odo.summarize(self.trials, self.params['wheel_radius'], self.params['wheel_separation'])
            return {
                'id': self.robot['id'], 'name': self.robot['name'], 'color': self.robot.get('color'),
                'domain_id': self.robot['domain_id'], 'namespace': self.get_namespace(),
                'traffic': self.traffic and {k: v for k, v in self.traffic.items() if not k.startswith('_')},
                'alive': alive,
                'busy': bool(self.trial and self.trial['state'] in ('running', 'settling')),
                'time': time.time(),
                'topics': topics,
                'odom': self.odom, 'odom_twist': self.odom_twist, 'gt': self.gt,
                'imu': self.imu, 'battery': self.battery, 'scan': self.scan_summary,
                'log': list(self.log)[-40:],
                'odometry': {
                    'params': self.params, 'params_source': self.params_source,
                    'trials': trials,
                    'active': public_trial(self.trial) if self.trial else None,
                    'summary': summary,
                    'saved': self.load_saved().get('odometry'),
                    'command': self.bringup_command(summary['proposed']),
                },
                'camera': {
                    'board': self.board,
                    'live_found': self.live_corners is not None,
                    'live_view': self.live_view,
                    'frame_size': None if self.frame is None else [self.frame.shape[1], self.frame.shape[0]],
                    'samples': [{'file': os.path.basename(s['file']), 'view': s['view'], 'error': s['error'],
                                 'source': s['source']} for s in self.samples],
                    'coverage': cam.coverage([s['view'] for s in self.samples]),
                    'result': self.cam_result, 'undistort': self.undistort_on,
                    'busy': self.cam_busy, 'dir': self.cam_dir,
                },
                'imu_calib': {
                    'sampling': self.imu_sampling is not None,
                    'n': len(self.imu_sampling) if self.imu_sampling is not None else 0,
                    'result': self.imu_result,
                },
                'calib_file': self.calib_file,
                'monitor': self.monitor(monitor),
            }


def rclpy_time_zero():
    from rclpy.time import Time
    return Time()


def public_trial(t):
    out = {k: v for k, v in t.items() if not k.startswith('_')}
    for key in ('path', 'gt_path'):
        pts = out[key]
        if len(pts) > 300:
            step = len(pts) / 300
            out[key] = [pts[int(i * step)] for i in range(300)] + [pts[-1]]
    return out


def fmt_trial(t, value):
    return f'{value * 1000:.1f} mm' if t['kind'] == 'straight' else f'{math.degrees(value):.2f}°'


def image_to_bgr(msg):
    if isinstance(msg, CompressedImage):
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError('압축 영상을 풀 수 없습니다')
        return frame
    enc = msg.encoding.lower()
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(enc)
    if channels is None:
        if enc in ('yuv422', 'yuv422_yuy2', 'yuyv'):
            raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 2, 2)[:, :msg.width]
            return cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_YUY2)
        raise ValueError(f'지원하지 않는 영상 인코딩: {msg.encoding}')
    raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
    raw = raw.reshape(msg.height, msg.width, channels) if channels > 1 else raw.reshape(msg.height, msg.width)
    if enc == 'rgb8':
        return cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(raw, cv2.COLOR_RGBA2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(raw, cv2.COLOR_BGRA2BGR)
    if enc == 'mono8':
        return cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)
    return raw.copy()
