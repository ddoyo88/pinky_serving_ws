#!/usr/bin/env python3
"""Drive a serving tour with Nav2 and report how close each stop is (layout check).

  ros2 run pinky_serving_sim serve_tour                      # pickup -> Tn -> loop exit, every table, then waiting
  ros2 run pinky_serving_sim serve_tour --stops pickup serve_T2 waiting
  ros2 run pinky_serving_sim serve_tour --no-loop ...        # skip the loop exit after serving stops

Serving stops are reached by Nav2's shortest path (always entering the aisle heading +x). Afterwards the
robot leaves by the loop in config/poses.yaml `routes`: forward to the east end, across, and back west
along the other aisle (NavigateThroughPoses), so it never spins or reverses inside a 470 mm aisle.

Needs cafe_sim.launch.py running (nav:=true). Error is measured against /ground_truth
(the simulator's true pose), so AMCL drift shows up too. Exit code 1 if any stop fails.
"""
import argparse
import math
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

TABLES = ['T1', 'T2', 'T3', 'T4', 'T5', 'T6']
DEFAULT = [s for t in TABLES for s in ('pickup', f'serve_{t}')] + ['waiting']


def pose_msg(nav, p):
    m = PoseStamped()
    m.header.frame_id = 'map'
    m.header.stamp = nav.get_clock().now().to_msg()
    m.pose.position.x, m.pose.position.y = float(p['x']), float(p['y'])
    m.pose.orientation.z, m.pose.orientation.w = math.sin(p['yaw'] / 2), math.cos(p['yaw'] / 2)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stops', nargs='+', default=DEFAULT)
    ap.add_argument('--timeout', type=float, default=90.0, help='seconds per stop')
    ap.add_argument('--no-loop', action='store_true', help='do not take the loop exit after serving')
    a = ap.parse_args()
    data = yaml.safe_load((Path(get_package_share_directory('pinky_serving_sim')) / 'config' / 'poses.yaml')
                          .read_text())
    poses, routes = data['poses'], ({} if a.no_loop else data.get('routes', {}))

    rclpy.init()
    nav = BasicNavigator()
    truth = {}
    nav.create_subscription(PoseStamped, '/ground_truth', lambda m: truth.update(m=m), 10)
    nav.waitUntilNav2Active(localizer='amcl')

    rows, ok_all = [], True
    legs = []
    for name in a.stops:
        legs.append((name, [name]))
        if name in routes:
            legs.append((f'exit_{name[6:]}', routes[name]))   # e.g. exit_T3 via loop_east_lo, ...
    for label, names in legs:
        ps = [poses[n] for n in names]
        p = ps[-1]
        t0 = time.monotonic()
        if len(ps) == 1:
            nav.goToPose(pose_msg(nav, p))
        else:
            nav.goThroughPoses([pose_msg(nav, q) for q in ps])
        while not nav.isTaskComplete():
            rclpy.spin_once(nav, timeout_sec=0.1)
            if time.monotonic() - t0 > a.timeout:
                nav.cancelTask()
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
        rows.append((label, 'OK' if ok else str(result), time.monotonic() - t0, err * 1000, yaw_err))
        print(f'{label:10s} {rows[-1][1]:10s} {rows[-1][2]:5.1f}s  pos err {err * 1000:5.0f} mm  yaw err {yaw_err:4.1f}°',
              flush=True)

    print('\n| stop | result | time (s) | position error (mm) | heading error (°) |\n|---|---|---|---|---|')
    for r in rows:
        print(f'| {r[0]} | {r[1]} | {r[2]:.1f} | {r[3]:.0f} | {r[4]:.1f} |')
    nav.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok_all else 1)


if __name__ == '__main__':
    main()
