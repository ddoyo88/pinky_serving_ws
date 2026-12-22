#!/usr/bin/env python3
"""Every robot of config/robots.yaml in ONE MuJoCo cafe (서빙 1 · 서빙 2 in the same world).

pinky_mujoco's bridge simulates one robot and publishes on absolute topics, so it cannot hold two
robots (and pinky_pro is not modified here). This bridge reuses pinky_mujoco's URDF -> MJCF builder
for one robot, copies that robot once per entry of robots.yaml (names prefixed with the robot id),
and publishes each robot's topics in that robot's own ROS_DOMAIN_ID — the same topics and frames
as pinky_mujoco (clock, odom + TF odom->base_footprint, scan, joint_states, ground_truth, camera),
so Nav2, the dashboard and serve_tour work unchanged.

Robots see each other: each robot gets an invisible box over its footprint (body + tray), in geom
group 3, that the other robots' lidar rays hit (a robot's own box is excluded from its own rays),
and the boxes collide with each other (contype/conaffinity 4) so robots that drive into each other
push instead of passing through. Meshes keep pinky_mujoco's contact settings.

    ros2 run pinky_serving_sim multi_sim --robots <ws>/config/robots.yaml --urdf-file robot.urdf \
        --world worlds/cafe.world [--viewer] [--no-camera] [--simple-render]
Normally started by cafe_sim_two.launch.py (which also runs robot_state_publisher per robot).
"""
import argparse
import copy
import math
import signal
import time
import xml.etree.ElementTree as ET
from contextlib import nullcontext
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from tf2_ros import TransformBroadcaster

from .layout import footprint

PKG = Path(get_package_share_directory('pinky_serving_sim'))
JOINTS = ['l_wheel_joint', 'r_wheel_joint', 'caster_rotate_joint', 'caster_wheel_joint']
NAMED = ('body', 'geom', 'joint', 'freejoint', 'site', 'camera')
SPAWN_Z = 0.030


def stamp(seconds):
    ns = round(seconds * 1_000_000_000)
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def set_planar_pose(pose, xyz):
    pose.position.x, pose.position.y = float(xyz[0]), float(xyz[1])
    pose.orientation.z, pose.orientation.w = math.sin(xyz[2] / 2), math.cos(xyz[2] / 2)


def yaw_from_quat(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# --------------------------------------------------------------------------- model
ACCESSORY_RGBA = {'cup_holder_link_visual': '0.95 0.75 0.55 1',       # cup holder v1 (PLA)
                  'cup_holder_caster': '0.75 0.75 0.78 1',
                  'bumper_link_visual': '0.1 0.45 0.9 1'}


def build_scene(robots, model_dir, urdf_file, world, physics_file, simple_render):
    """One-robot MJCF from pinky_mujoco, then one prefixed copy of the robot per entry."""
    from pinky_mujoco.model import build_model
    share = get_package_share_directory('pinky_mujoco')
    one = build_model(share, model_dir, Path(urdf_file).read_text(), physics_file, world,
                      simple_render=simple_render)
    root = ET.parse(one).getroot()
    wb, act = root.find('worldbody'), root.find('actuator')
    base = wb.find("body[@name='base_link']")
    motors = list(act)
    wb.remove(base)
    for m in motors:
        act.remove(m)
    for g in base.iter('geom'):          # MuJoCo drops URDF materials: colour the cafe accessories (tray.py)
        for key, rgba in ACCESSORY_RGBA.items():
            if g.get('name', '').startswith(key) and g.get('group') == '2':
                g.set('rgba', rgba)
    fp = footprint(yaml.safe_load((PKG / 'config' / 'cafe_layout.yaml').read_text()))
    for r in robots:
        pre = r['prefix']
        body = copy.deepcopy(base)
        for el in body.iter():
            if el.tag in NAMED and el.get('name'):
                el.set('name', pre + el.get('name'))
        x, y, yaw = r['spawn']
        body.set('pos', f'{x:.6g} {y:.6g} {SPAWN_Z}')
        body.set('quat', f'{math.cos(yaw / 2):.9g} 0 0 {math.sin(yaw / 2):.9g}')
        # footprint boxes (body, then the narrower cup holder behind it): seen by the other robots' lidar (group 3),
        # collide only with other boxes. Same shape as the Nav2 footprint, not its bounding box (2026-12-22)
        (fx, hy), (bx, _), (tx, _), ty = fp[0], fp[2], fp[4], abs(fp[3][1])
        for nm, a, b, h in (('traffic_box', bx, fx, hy), ('traffic_box_tray', tx, bx, ty)):
            ET.SubElement(body, 'geom', name=pre + nm, type='box', group='3',
                          pos=f'{(a + b) / 2:.4f} 0 0.07', size=f'{(b - a) / 2:.4f} {h:.4f} 0.07',
                          contype='4', conaffinity='4', rgba='1 0.6 0.1 0.3')   # alpha 0 = rays skip it
        wb.append(body)
        for m in motors:
            m2 = copy.deepcopy(m)
            m2.set('name', pre + m.get('name'))
            m2.set('joint', pre + m.get('joint'))
            act.append(m2)
    ET.indent(root)
    path = Path(model_dir) / 'scene_multi.xml'
    ET.ElementTree(root).write(path, encoding='unicode')
    return path


class RobotState:
    """One robot's indices in the shared model, wheel odometry and command."""

    def __init__(self, model, robot):
        pre = robot['prefix']
        self.robot = robot
        self.wheel_q = [model.joint(f'{pre}{s}_wheel_joint').qposadr[0] for s in ('l', 'r')]
        self.ctrl = [model.actuator(f'{pre}{s}_motor').id for s in ('l', 'r')]
        self.radius = float(model.geom(pre + 'l_wheel_collision_0').size[0])
        self.track = float(abs(model.body(pre + 'l_wheel').pos[1] + model.geom(pre + 'l_wheel_collision_0').pos[1]
                               - model.body(pre + 'r_wheel').pos[1] - model.geom(pre + 'r_wheel_collision_0').pos[1]))
        self.free_q = model.joint(pre + 'floating_base').qposadr[0]
        self.lidar = model.site(pre + 'lidar').id
        self.root = model.body(pre + 'base_link').id
        self.q_idx = [model.joint(pre + n).qposadr[0] for n in JOINTS]
        self.v_idx = [model.joint(pre + n).dofadr[0] for n in JOINTS]
        self.camera = pre + 'front_camera'
        self.odom = np.zeros(3)
        self.twist = np.zeros(2)
        self.command = (0.0, 0.0)
        self.command_time = -math.inf
        self.before = None


class MultiPhysics:
    def __init__(self, scene, settings, robots):
        import mujoco
        self.mj = mujoco
        self.settings = settings
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.bridge_period = 1 / settings['rates']['bridge_hz']
        self.robots = [RobotState(self.model, r) for r in robots]
        n = settings['lidar']['samples']
        self.angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
        self.rays = np.column_stack((np.cos(self.angles), np.sin(self.angles), np.zeros(n)))
        self.ray_group = np.array([1, 0, 0, 1, 1, 0], dtype=np.uint8)   # world (0, 4) + robot boxes (3)
        mujoco.mj_forward(self.model, self.data)

    def step(self, commands):
        steps = round(self.bridge_period / self.model.opt.timestep)
        motors = self.settings['motors']
        targets = []
        for r, (lin, ang) in zip(self.robots, commands):
            left = (lin - ang * r.track / 2) / r.radius
            right = (lin + ang * r.track / 2) / r.radius
            targets.append(np.clip([left, right], -motors['max_speed'], motors['max_speed']))
            r.before = self.data.qpos[r.wheel_q].copy()
        ramp = motors.get('wheel_accel')
        limit = ramp * self.model.opt.timestep if ramp else None
        for _ in range(steps):
            for r, t in zip(self.robots, targets):
                cur = self.data.ctrl[r.ctrl]
                self.data.ctrl[r.ctrl] = cur + np.clip(t - cur, -limit, limit) if limit else t
            self.mj.mj_step(self.model, self.data)
        dt = steps * self.model.opt.timestep
        for r in self.robots:
            dl, dr = (self.data.qpos[r.wheel_q] - r.before) * r.radius
            dist, ang = (dl + dr) / 2, (dr - dl) / r.track
            th = r.odom[2] + ang / 2
            r.odom += [dist * math.cos(th), dist * math.sin(th), ang]
            r.twist[:] = [dist / dt, ang / dt]

    def scan(self, r):
        rot = self.data.site_xmat[r.lidar].reshape(3, 3)
        rays = np.ascontiguousarray(self.rays @ rot.T)
        dist = np.empty(len(rays))
        ids = np.empty(len(rays), dtype=np.int32)
        lid = self.settings['lidar']
        self.mj.mj_multiRay(self.model, self.data, self.data.site_xpos[r.lidar], rays.ravel(), self.ray_group,
                            True, r.root, ids, dist, None, len(rays), lid['range_max'])
        dist[(dist < lid['range_min']) | (dist > lid['range_max'])] = np.inf
        return dist

    def pose(self, r):
        q = self.data.qpos
        return np.array([q[r.free_q], q[r.free_q + 1], yaw_from_quat(q[r.free_q + 3:r.free_q + 7])])


# --------------------------------------------------------------------------- ROS (one node per domain)
class Camera:
    """Offscreen render of one robot's front camera (like pinky_mujoco.bridge.FrontCamera)."""

    def __init__(self, node, physics, r):
        self.cfg = physics.settings['camera']
        self.node, self.physics, self.name = node, physics, r.camera
        self.width, self.height = int(self.cfg['width']), int(self.cfg['height'])
        self.period = 1.0 / float(self.cfg['fps'])
        self.last = -math.inf
        self.renderer = None
        self.disabled = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.image_pub = node.create_publisher(Image, self.cfg['topic'], qos)
        self.info_pub = node.create_publisher(CameraInfo, self.cfg['info_topic'], qos)
        fovy = math.radians(float(physics.model.cam(self.name).fovy[0]))
        f = (self.height / 2) / math.tan(fovy / 2)
        cx, cy = self.width / 2, self.height / 2
        self.info = CameraInfo(width=self.width, height=self.height, distortion_model='plumb_bob', d=[0.0] * 5,
                               k=[f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0], r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
                               p=[f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
        self.info.header.frame_id = self.cfg['frame_id']

    def due(self, t):
        return not self.disabled and t - self.last >= self.period - 1e-9

    def render(self):
        self.renderer.update_scene(self.physics.data, camera=self.name, scene_option=self.option)
        for flag in self.flags_off:
            self.renderer.scene.flags[flag] = 0
        return self.renderer.render()

    def create(self, share):
        import mujoco
        try:
            self.renderer = mujoco.Renderer(self.physics.model, self.height, self.width)
            self.option = mujoco.MjvOption()
            self.option.geomgroup[1] = 0
            f = mujoco.mjtRndFlag
            self.flags_off = [f.mjRND_SHADOW, f.mjRND_REFLECTION, f.mjRND_SKYBOX, f.mjRND_FOG] \
                if self.cfg.get('simple_render') else []
            t0 = time.perf_counter()
            for _ in range(3):
                self.render()
            took = (time.perf_counter() - t0) / 3
        except Exception as e:      # no OpenGL: keep simulating without images
            self.node.get_logger().warning(f'camera disabled: {e}')
            self.disabled = True
            return False
        limited = max(self.period, took / share)
        if limited > self.period * 1.01:
            self.node.get_logger().warning(f'camera: {took * 1000:.0f} ms per frame, limiting to {1 / limited:.1f} Hz')
            self.period = limited
        return True

    def publish(self, now, share):
        if self.renderer is None and not self.create(share):
            return
        self.last = self.physics.data.time
        rgb = self.render()
        img = Image(height=self.height, width=self.width, encoding='rgb8', is_bigendian=0, step=self.width * 3)
        img.header.stamp, img.header.frame_id = now, self.cfg['frame_id']
        img.data = rgb.tobytes()
        self.image_pub.publish(img)
        self.info.header.stamp = now
        self.info_pub.publish(self.info)


class RobotBridge:
    def __init__(self, physics, r):
        self.physics, self.r = physics, r
        robot = r.robot
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=int(robot['domain_id']),
                   signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node('pinky_mujoco', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        n = self.node
        self.control = physics.settings['control']
        n.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        n.create_subscription(TwistStamped, '/cmd_vel_stamped', lambda m: self.on_cmd(m.twist), 10)
        self.clock_pub = n.create_publisher(Clock, '/clock', 10)
        self.odom_pub = n.create_publisher(Odometry, '/odom', 10)
        self.truth_pub = n.create_publisher(PoseStamped, '/ground_truth', 10)
        self.scan_pub = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.joint_pub = n.create_publisher(JointState, '/joint_states', 10)
        self.tf = TransformBroadcaster(n)
        cam = physics.settings.get('camera') or {}
        self.camera = Camera(n, physics, r) if cam.get('enabled') else None
        n.get_logger().info(f"{robot['name']} ({robot['id']}) in the shared cafe: domain {robot['domain_id']}, "
                            f"spawn {robot['spawn']}, wheel r {r.radius:.4f} m, track {r.track:.4f} m"
                            + ('' if self.camera else ', camera off'))

    def on_cmd(self, msg):
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            return
        v, w = self.control['max_linear'], self.control['max_angular']
        self.r.command = (max(-v, min(v, msg.linear.x)), max(-w, min(w, msg.angular.z)))
        self.r.command_time = time.monotonic()

    def command(self):
        fresh = time.monotonic() - self.r.command_time < self.control['command_timeout']
        return self.r.command if fresh else (0.0, 0.0)

    def publish(self, now, tick, state_ticks, scan_ticks, cam_share):
        p, r = self.physics, self.r
        self.clock_pub.publish(Clock(clock=now))
        if tick % state_ticks == 0:
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id = now, 'odom'
            odom.child_frame_id = 'base_footprint'
            set_planar_pose(odom.pose.pose, r.odom)
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = map(float, r.twist)
            for i, var in enumerate([0.0025, 0.0025, 1e6, 1e6, 1e6, 0.01]):
                odom.pose.covariance[7 * i] = var
                odom.twist.covariance[7 * i] = var
            self.odom_pub.publish(odom)
            tf = TransformStamped()
            tf.header, tf.child_frame_id = odom.header, 'base_footprint'
            tf.transform.translation.x = odom.pose.pose.position.x
            tf.transform.translation.y = odom.pose.pose.position.y
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(tf)
            js = JointState(name=JOINTS, position=p.data.qpos[r.q_idx].tolist(), velocity=p.data.qvel[r.v_idx].tolist())
            js.header.stamp = now
            self.joint_pub.publish(js)
            truth = PoseStamped()
            truth.header.stamp, truth.header.frame_id = now, 'world'
            set_planar_pose(truth.pose, p.pose(r))
            self.truth_pub.publish(truth)
        if tick % scan_ticks == 0:
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, 'rplidar_link'
            s.angle_min, s.angle_max = float(p.angles[0]), float(p.angles[-1])
            s.angle_increment = float(p.angles[1] - p.angles[0])
            s.time_increment, s.scan_time = 0.0, 1 / p.settings['rates']['scan_hz']
            s.range_min, s.range_max = float(p.settings['lidar']['range_min']), float(p.settings['lidar']['range_max'])
            s.ranges = p.scan(r).astype('float32').tolist()
            self.scan_pub.publish(s)
        if self.camera and self.camera.due(p.data.time):
            self.camera.publish(now, cam_share)

    def close(self):
        try:
            self.executor.shutdown(timeout_sec=0.5)
            self.node.destroy_node()
            rclpy.shutdown(context=self.context)
        except Exception:
            pass


def load_robots(path):
    robots = yaml.safe_load(Path(path).read_text())['robots']
    poses = yaml.safe_load((PKG / 'config' / 'poses.yaml').read_text())['poses']
    out = []
    for r in robots:
        p = poses[r.get('start_pose', 'pickup_1')]
        # the simulator only ever runs on sim_domain_id (robots.yaml): on a real robot's domain its cmd_vel would drive it
        out.append(dict(r, domain_id=int(r.get('sim_domain_id', r['domain_id'])), prefix=r['id'] + '_',
                        spawn=(p['x'], p['y'], float(p['yaw']))))   # pose yaw (one-way cafe: facing south)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--robots', required=True, help='config/robots.yaml')
    ap.add_argument('--urdf-file', required=True)
    ap.add_argument('--world', default=str(PKG / 'worlds' / 'cafe.world'))
    ap.add_argument('--output-dir', default=str(Path.home() / '.cache/pinky_mujoco/cafe_multi'))
    ap.add_argument('--viewer', action='store_true')
    ap.add_argument('--no-camera', action='store_true')
    ap.add_argument('--simple-render', action='store_true')
    a, _ = ap.parse_known_args(argv)

    from pinky_mujoco.model import load_settings
    out = Path(a.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    settings = load_settings()
    if a.no_camera:
        settings['camera']['enabled'] = False
    if a.simple_render:
        settings['camera']['simple_render'] = True
    physics_file = out / 'mujoco_multi.yaml'
    physics_file.write_text(yaml.safe_dump(settings, sort_keys=False))
    robots = load_robots(a.robots)
    scene = build_scene(robots, out, a.urdf_file, a.world, physics_file, a.simple_render)
    physics = MultiPhysics(scene, settings, robots)
    bridges = [RobotBridge(physics, r) for r in physics.robots]
    rates = settings['rates']
    state_ticks = round(rates['bridge_hz'] / rates['state_hz'])
    scan_ticks = round(rates['bridge_hz'] / rates['scan_hz'])
    cam_share = float(settings['camera'].get('max_render_share', 0.25)) / max(1, len(bridges))
    print(f'[multi_sim] {len(bridges)} robots in one cafe: '
          + ', '.join(f"{r['name']} domain {r['domain_id']} @ {r['spawn'][:2]}" for r in robots), flush=True)

    stop = {'flag': False}

    def on_signal(*_):
        stop['flag'] = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    viewer = None
    if a.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(physics.model, physics.data)

        def place():
            viewer.cam.lookat[:] = [1.2, 0.9, 0]
            viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 3.6, 90, -60
            viewer.opt.geomgroup[1] = 0
        place()
    tick = 0
    deadline = time.monotonic()
    try:
        while not stop['flag'] and (viewer is None or viewer.is_running()):
            for b in bridges:
                b.executor.spin_once(timeout_sec=0.0)
            with viewer.lock() if viewer else nullcontext():
                physics.step([b.command() for b in bridges])
                tick += 1
                now = stamp(physics.data.time)
                if tick % scan_ticks == 0:          # sensor sites at the new state before the ray cast
                    physics.mj.mj_forward(physics.model, physics.data)
                for b in bridges:
                    b.publish(now, tick, state_ticks, scan_ticks, cam_share)
            if viewer and tick % 3 == 0:
                viewer.sync()
                if tick == 60:
                    with viewer.lock():
                        place()
            deadline += physics.bridge_period
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.25:
                deadline = time.monotonic()
    finally:
        if viewer:
            viewer.close()
        for b in bridges:
            b.close()


if __name__ == '__main__':
    main()
