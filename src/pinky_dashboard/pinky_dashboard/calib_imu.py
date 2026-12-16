"""IMU (BNO055) checks (no ROS).

pinky_imu_bno055 runs the chip in IMU fusion mode (OPR_MODE 0x08, no magnetometer)
and does not expose the chip's own calibration status, so what can be checked from
ROS is: gyro bias and noise at rest, accelerometer magnitude (should be ~9.81),
and the gyro unit. The node divides the raw value by 16, which is deg/s on the
BNO055; sensor_msgs/Imu expects rad/s. The rotation trial compares gyro z with
the odometry yaw rate to show which one it is.
"""
import math

import numpy as np

G = 9.80665
DEG_RATIO = 180.0 / math.pi


def rest_stats(samples):
    """samples: list of (gx, gy, gz, ax, ay, az). Returns bias / noise / gravity check."""
    if len(samples) < 10:
        raise ValueError(f'too few IMU samples ({len(samples)}); is the topic publishing?')
    arr = np.array(samples, dtype=float)
    gyro, acc = arr[:, :3], arr[:, 3:6]
    norm = float(np.linalg.norm(acc.mean(axis=0)))
    return {
        'n': int(len(arr)),
        'gyro_bias': gyro.mean(axis=0).tolist(),
        'gyro_std': gyro.std(axis=0).tolist(),
        'accel_mean': acc.mean(axis=0).tolist(),
        'accel_std': acc.std(axis=0).tolist(),
        'accel_norm': norm,
        'accel_norm_error_pct': float((norm - G) / G * 100.0),
        'tilt_deg': float(math.degrees(math.acos(min(1.0, abs(acc.mean(axis=0)[2]) / max(norm, 1e-9))))),
    }


def gyro_unit(pairs):
    """pairs: (imu gz, odom yaw rate rad/s) while turning. Median ratio and its verdict."""
    ratios = [g / w for g, w in pairs if abs(w) > 0.2]
    if len(ratios) < 5:
        return None
    ratio = float(np.median(ratios))
    if abs(abs(ratio) - DEG_RATIO) < 0.25 * DEG_RATIO:
        unit = 'deg/s'
    elif abs(abs(ratio) - 1.0) < 0.25:
        unit = 'rad/s'
    else:
        unit = 'unknown'
    return {'ratio': ratio, 'unit': unit, 'sign_ok': ratio > 0, 'n': len(ratios)}
