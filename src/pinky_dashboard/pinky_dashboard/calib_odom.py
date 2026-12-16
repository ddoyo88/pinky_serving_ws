"""Odometry calibration math (no ROS).

pinky_bringup integrates encoder ticks with two parameters:
    dist  = ticks / 4096 * 2*pi*wheel_radius          (per wheel)
    dyaw  = (dist_r - dist_l) / wheel_separation
so a reported distance scales with wheel_radius and a reported angle with
wheel_radius / wheel_separation.

Straight trial   ->  wheel_radius_new  = r * actual_dist / odom_dist
Rotation trial   ->  wheel_separation_new = sep * (r_new / r) * odom_angle / actual_angle
The (r_new / r) factor removes the share of the angle error that the radius
correction already fixes, so the two trial types can be run in any order.
"""
import math
import statistics

DEFAULT_WHEEL_RADIUS = 0.027      # pinky_bringup/config/pinky_params.yaml
DEFAULT_WHEEL_SEPARATION = 0.0961


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def radius_estimate(radius, odom_dist, actual_dist):
    if odom_dist <= 1e-6 or actual_dist <= 1e-6:
        return None
    return radius * actual_dist / odom_dist


def separation_estimate(separation, radius_ratio, odom_angle, actual_angle):
    if abs(odom_angle) <= 1e-6 or abs(actual_angle) <= 1e-6:
        return None
    return separation * radius_ratio * abs(odom_angle) / abs(actual_angle)


def _stats(values):
    if not values:
        return None
    mean = statistics.fmean(values)
    std = statistics.stdev(values) if len(values) > 1 else 0.0
    return {'mean': mean, 'std': std, 'n': len(values)}


def actual_of(trial):
    """Measured value of a finished trial: manual entry wins over automatic sources."""
    if trial.get('manual') is not None:
        return trial['manual'], 'manual'
    for source in ('gt', 'imu'):
        if trial.get(source) is not None:
            return trial[source], source
    return None, None


def summarize(trials, radius, separation):
    """New parameter estimates from all finished trials."""
    radii = []
    for t in trials:
        if t['kind'] != 'straight' or t['state'] != 'done':
            continue
        actual, _ = actual_of(t)
        est = radius_estimate(radius, t['odom'], actual) if actual is not None else None
        t['estimate'] = est
        if est is not None:
            radii.append(est)
    r_stats = _stats(radii)
    r_new = r_stats['mean'] if r_stats else radius
    seps = []
    for t in trials:
        if t['kind'] != 'rotate' or t['state'] != 'done':
            continue
        actual, _ = actual_of(t)
        est = (separation_estimate(separation, r_new / radius, t['odom'], actual)
               if actual is not None else None)
        t['estimate'] = est
        if est is not None:
            seps.append(est)
    s_stats = _stats(seps)
    return {
        'current': {'wheel_radius': radius, 'wheel_separation': separation},
        'wheel_radius': r_stats,
        'wheel_separation': s_stats,
        'proposed': {
            'wheel_radius': r_new,
            'wheel_separation': s_stats['mean'] if s_stats else separation,
        },
    }


class MotionPlan:
    """Closed-loop drive on odometry: straight for a distance or rotate for an angle.

    step(odom_xyyaw, dt) returns (linear, angular, finished). The caller publishes
    the command and stops on finish / abort / stale odometry.
    """

    def __init__(self, kind, target, direction, speed, start_pose):
        self.kind = kind
        self.target = abs(target)          # m or rad
        self.sign = 1.0 if direction >= 0 else -1.0
        self.speed = abs(speed)            # m/s or rad/s
        self.x0, self.y0, self.yaw0 = start_pose
        self.last_yaw = self.yaw0
        self.turned = 0.0                  # unwrapped yaw since start
        self.progress = 0.0
        self.command = 0.0

    def update(self, pose):
        x, y, yaw = pose
        self.turned += wrap(yaw - self.last_yaw)
        self.last_yaw = yaw
        if self.kind == 'straight':
            along = (x - self.x0) * math.cos(self.yaw0) + (y - self.y0) * math.sin(self.yaw0)
            self.progress = along * self.sign
        else:
            self.progress = self.turned * self.sign

    def step(self, pose, dt):
        self.update(pose)
        remaining = self.target - self.progress
        if self.kind == 'straight':
            tol, gain, floor, accel = 0.001, 1.5, 0.02, 0.3
        else:
            tol, gain, floor, accel = math.radians(0.3), 1.5, 0.12, 2.0
        if remaining <= tol:
            self.command = 0.0
            return 0.0, 0.0, True
        want = min(self.speed, max(floor, gain * remaining))
        # ramp up (like the Dynamixel profile) to avoid wheel slip at the start
        self.command = min(want, self.command + accel * dt)
        cmd = self.sign * self.command
        return (cmd, 0.0, False) if self.kind == 'straight' else (0.0, cmd, False)

    def timeout(self):
        return 3.0 * self.target / max(self.speed, 1e-3) + 15.0
