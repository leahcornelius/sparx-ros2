"""Offline yaw-only EKF comparison using saved RF2O and recorded Gemini IMU."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import rclpy
from rclpy.time import Time

from compare_gemini_rf2o import IMU, read_bag, rotate, stamp_ns


def angle_error(measured, estimate):
    return (measured - estimate + np.pi) % (2 * np.pi) - np.pi


def run_filter(odom_t, yaw, gyro_t, rate, gyro_variance, dropout=None):
    # State is [yaw, yaw rate]. RF2O translation stays outside this trial.
    yaw_variance = np.deg2rad(2) ** 2  # provisional, not externally calibrated
    rate_process_density = np.deg2rad(90) ** 2  # rad^2/s^3
    state = np.array([yaw[0], 0.0])
    covariance = np.diag([yaw_variance, np.deg2rad(10) ** 2])
    previous = odom_t[0]
    trace = []
    sample = np.searchsorted(gyro_t, previous)

    def advance(stamp, coordinate, measurement, variance):
        nonlocal state, covariance, previous
        dt = stamp - previous
        transition = np.array([[1., dt], [0., 1.]])
        process = rate_process_density * np.array([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]])
        state = transition @ state
        covariance = transition @ covariance @ transition.T + process
        previous = stamp
        innovation = (angle_error(measurement, state[0]) if coordinate == 0
                      else measurement - state[1])
        gain = covariance[:, coordinate] / (covariance[coordinate, coordinate] + variance)
        state += gain * innovation
        correction = np.eye(2)
        correction[:, coordinate] -= gain
        covariance = correction @ covariance @ correction.T + variance * np.outer(gain, gain)

    for stamp, heading in zip(odom_t, yaw):
        while sample < len(gyro_t) and gyro_t[sample] <= stamp:
            t = gyro_t[sample]
            if dropout is None or not dropout[0] <= t < dropout[1]:
                advance(t, 1, rate[sample], gyro_variance)
            sample += 1
        advance(stamp, 0, heading, yaw_variance)
        trace.append(state.copy())
    return np.array(trace)


def describe(times, trace):
    # These windows were identified from the known-angle capture's stationary plateaus.
    windows = [(10, 16), (33, 39), (53, 60), (76, 83), (96, 108), (155, 165)]
    means = [np.mean(trace[(times >= a) & (times < b)]) for a, b in windows]
    targets = np.array([-90, 90, 90, -90])
    turns = np.degrees(np.diff(means[:5]))
    final_pause = trace[(times >= 100) & (times < 165)]
    return {
        'turn_deg': turns.tolist(),
        'nominal_turn_mae_deg': float(np.mean(np.abs(turns - targets))),
        'late_stationary_shift_deg': float(np.degrees(means[5] - means[4])),
        'late_stationary_peak_to_peak_deg': float(np.degrees(np.ptp(final_pause))),
        'end_relative_to_initial_pause_deg': float(np.degrees(means[5] - means[0])),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('rf2o_csv', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir()
    rclpy.init()
    try:
        records, tf = read_bag(args.bag)
        imu = [m for _, m in records[IMU]]
        frames = {m.header.frame_id for m in imu}
        if len(frames) != 1:
            raise ValueError('IMU frame changed')
        rotation = tf.lookup_transform('base_footprint', frames.pop(), Time()).transform.rotation
        raw_rate = np.array([rotate(rotation, np.array([m.angular_velocity.x,
                                                       m.angular_velocity.y,
                                                       m.angular_velocity.z]))[2] for m in imu])
    finally:
        rclpy.shutdown()
    origin = stamp_ns(imu[0].header)
    gyro_t = np.array([(stamp_ns(m.header) - origin) / 1e9 for m in imu])
    with args.rf2o_csv.open() as stream:
        rows = list(csv.DictReader(stream))
    odom_t = np.array([(int(row['stamp_ns']) - origin) / 1e9 for row in rows])
    yaw = np.unwrap([float(row['yaw_rad']) for row in rows])
    if np.any(np.diff(gyro_t) <= 0) or np.any(np.diff(odom_t) <= 0) or odom_t[-1] < 165:
        raise ValueError('Expected increasing timestamps covering the full known-angle trial')
    early = raw_rate[gyro_t <= 5]
    bias = float(np.mean(early))
    gyro_variance = max(float(np.var(early, ddof=1)), 0.005 ** 2)
    corrected = raw_rate - bias
    fused = run_filter(odom_t, yaw, gyro_t, corrected, gyro_variance)
    omitted = (65., 70.)
    dropped = run_filter(odom_t, yaw, gyro_t, corrected, gyro_variance, dropout=omitted)
    affected = (odom_t >= omitted[0]) & (odom_t <= omitted[1] + 1)
    moving = np.abs(np.interp(odom_t, gyro_t, corrected)) > np.deg2rad(5)
    reference_rate = np.interp(odom_t, gyro_t, corrected)
    summary = {
        'imu_bias_rad_s': bias, 'gyro_variance_rad2_s2': gyro_variance,
        'rf2o_yaw_std_deg_provisional': 2,
        'rf2o_only': describe(odom_t, yaw),
        'fused': describe(odom_t, fused[:, 0]),
        'fused_with_imu_dropout': describe(odom_t, dropped[:, 0]),
        'dropout_interval_s': omitted,
        'dropout_max_difference_from_full_fusion_deg': float(np.max(np.abs(np.degrees(
            dropped[affected, 0] - fused[affected, 0])))),
        'dropout_peak_yaw_difference_from_rf2o_deg': float(np.max(np.abs(np.degrees(
            dropped[affected, 0] - yaw[affected])))),
        'fused_vs_rf2o_yaw_rms_deg': float(np.sqrt(np.mean(np.degrees(fused[:, 0] - yaw) ** 2))),
        'moving_rate_error_vs_gyro_rms_deg_s': {
            'rf2o_derivative': float(np.sqrt(np.mean(np.degrees(
                np.gradient(yaw, odom_t)[moving] - reference_rate[moving]) ** 2))),
            'fused': float(np.sqrt(np.mean(np.degrees(
                fused[moving, 1] - reference_rate[moving]) ** 2))),
        },
    }
    with (args.output / 'yaw.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('time_s', 'rf2o_deg', 'fused_deg', 'fused_with_dropout_deg'))
        writer.writerows(zip(odom_t, np.degrees(yaw), np.degrees(fused[:, 0]), np.degrees(dropped[:, 0])))
    output = json.dumps(summary, indent=2)
    (args.output / 'summary.json').write_text(output + '\n')
    print(output)


if __name__ == '__main__':
    main()
