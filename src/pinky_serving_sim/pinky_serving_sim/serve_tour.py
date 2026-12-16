#!/usr/bin/env python3
"""Drive a serving tour with Nav2 and report how close each stop is (layout check).

  ros2 run pinky_serving_sim serve_tour                      # pickup -> Tn -> loop exit, every table, then waiting
  ros2 run pinky_serving_sim serve_tour --stops pickup serve_T2 waiting_1
  ros2 run pinky_serving_sim serve_tour --no-exit ...        # skip the loop exit after serving stops

Serving stops are reached by Nav2's shortest path (always entering the aisle heading +x). Afterwards the
robot takes the loop exit in config/poses.yaml `routes`, one goal at a time: forward to the east corner
of its aisle (turn there), along the east passage to the other aisle's corner (turn to face west), then
to that aisle's west end. Entering low leaves high and vice versa; no spinning or reversing in an aisle.

Traffic: while the dashboard holds this robot (topic traffic/hold: 'wait' or 'yield:<pocket>', see
pinky_dashboard/traffic.py) the tour pauses — the dashboard cancels the goal and may park the robot in a
give-way pocket — and when the hold is released ('') the interrupted goal is sent again. Held time
does not count against --timeout. The rest of the tour (current goal and every later stop, as map
points) is published on traffic/route (JSON, latched) so the dashboard can see where the robot will go
next, not only its current Nav2 goal.

Needs cafe_sim.launch.py running (nav:=true). Error is measured against /ground_truth
(the simulator's true pose), so AMCL drift shows up too. Exit code 1 if any stop fails.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

TABLES = ['T1', 'T2', 'T3', 'T4', 'T5', 'T6']
DEFAULT = [s for t in TABLES for s in ('pickup', f'serve_{t}')]   # + --home at the end


def pose_msg(nav, p):
    m = PoseStamped()
    m.header.frame_id = 'map'
    m.header.stamp = nav.get_clock().now().to_msg()
    m.pose.position.x, m.pose.position.y = float(p['x']), float(p['y'])
    m.pose.orientation.z, m.pose.orientation.w = math.sin(p['yaw'] / 2), math.cos(p['yaw'] / 2)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stops', nargs='+', default=None, help='default: every table with a pickup before it, then --home')
    ap.add_argument('--home', default='waiting_1', help="this robot's waiting zone (waiting_1 / waiting_2), last stop of the default tour")
    ap.add_argument('--timeout', type=float, default=90.0, help='seconds per stop')
    ap.add_argument('--no-exit', action='store_true', help='do not take the loop exit after serving')
    a = ap.parse_args()
    if a.stops is None:
        a.stops = DEFAULT + [a.home]
    data = yaml.safe_load((Path(get_package_share_directory('pinky_serving_sim')) / 'config' / 'poses.yaml')
                          .read_text())
    poses, routes = data['poses'], ({} if a.no_exit else data.get('routes', {}))

    rclpy.init()
    nav = BasicNavigator()
    truth = {}
    nav.create_subscription(PoseStamped, '/ground_truth', lambda m: truth.update(m=m), 10)
    hold = {'v': ''}
    nav.create_subscription(String, 'traffic/hold', lambda m: hold.update(v=m.data), QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    route_pub = nav.create_publisher(String, 'traffic/route', QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def wait_release():
        """Block while the dashboard holds this robot; returns the seconds held."""
        if not hold['v']:
            return 0.0
        t = time.monotonic()
        print(f'  traffic hold ({hold["v"]}) — giving way', flush=True)
        while hold['v']:
            rclpy.spin_once(nav, timeout_sec=0.1)
        print(f'  traffic released after {time.monotonic() - t:.1f}s — resuming', flush=True)
        return time.monotonic() - t
    nav.waitUntilNav2Active(localizer='amcl')

    rows, ok_all = [], True
    legs = []
    for name in a.stops:
        legs.append((name, [name]))
        if name in routes:
            legs.append((f'exit_{name[6:]}', routes[name]))   # e.g. exit_T3: loop_east_lo, loop_corner_hi, loop_west_hi
    order = [n for _, names in legs for n in names]     # every goal of the tour, in order
    first = 0                                           # index in `order` of this leg's first goal
    for label, names in legs:
        t0 = time.monotonic()
        held_total = 0.0
        for i, n in enumerate(names):                # one goal at a time: turn at the corners, not before them
            p = poses[n]
            route_pub.publish(String(data=json.dumps([[poses[k]['x'], poses[k]['y']] for k in order[first + i:]])))
            while True:
                held_total += wait_release()
                nav.goToPose(pose_msg(nav, p))
                held = False
                while not nav.isTaskComplete():
                    rclpy.spin_once(nav, timeout_sec=0.1)
                    held = held or bool(hold['v'])
                    if not held and time.monotonic() - t0 - held_total > a.timeout:
                        nav.cancelTask()
                if held or hold['v']:                # given way (goal cancelled by the dashboard): send it again
                    if nav.getResult() == TaskResult.SUCCEEDED and not hold['v']:
                        break
                    held_total += wait_release()
                    continue
                break
            if nav.getResult() != TaskResult.SUCCEEDED:
                break
        first += len(names)
        result = nav.getResult()
        for _ in range(5):
            rclpy.spin_once(nav, timeout_sec=0.05)
        m = truth.get('m')
        if m is None:
            err, yaw_err = float('nan'), float('nan')
        else:
            q = m.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            err = math.hypot(m.pose.position.x - p['x'], m.pose.position.y - p['y'])
            yaw_err = abs(math.degrees(math.atan2(math.sin(yaw - p['yaw']), math.cos(yaw - p['yaw']))))
        ok = result == TaskResult.SUCCEEDED
        ok_all &= ok
        rows.append((label, 'OK' if ok else str(result), time.monotonic() - t0, err * 1000, yaw_err, held_total))
        print(f'{label:10s} {rows[-1][1]:10s} {rows[-1][2]:5.1f}s  pos err {err * 1000:5.0f} mm  yaw err {yaw_err:4.1f}°'
              + (f'  (gave way {held_total:.1f}s)' if held_total else ''), flush=True)

    route_pub.publish(String(data='[]'))
    for _ in range(3):
        rclpy.spin_once(nav, timeout_sec=0.05)
    print('\n| stop | result | time (s) | position error (mm) | heading error (°) | gave way (s) |\n|---|---|---|---|---|---|')
    for r in rows:
        print(f'| {r[0]} | {r[1]} | {r[2]:.1f} | {r[3]:.0f} | {r[4]:.1f} | {r[5]:.1f} |')
    nav.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok_all else 1)


if __name__ == '__main__':
    main()
