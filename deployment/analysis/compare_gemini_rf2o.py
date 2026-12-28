"""Compare recorded Gemini yaw with a fresh RF2O replay on a local ROS domain."""

import argparse
from collections import defaultdict
import csv
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
import rosbag2_py
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


IMU = '/camera/gyro_accel/sample'


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def rotate(rotation, xyz):
    vector = np.array([rotation.x, rotation.y, rotation.z])
    cross = 2 * np.cross(vector, xyz)
    return xyz + rotation.w * cross + np.cross(vector, cross)


def read_bag(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {IMU: Imu, '/scan': LaserScan, '/tf_static': TFMessage}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    records = defaultdict(list)
    tf = Buffer()
    while reader.has_next():
        topic, raw, received = reader.read_next()
        message = deserialize_message(raw, types[topic])
        records[topic].append((received, message))
        if topic == '/tf_static':
            for transform in message.transforms:
                tf.set_transform_static(transform, 'gemini_bag')
    return records, tf


def replay(scans, tf, destination):
    workspace = Path.home() / 'sparx_ws'
    source = workspace / 'src/rf2o_laser_odometry'
    library = workspace / 'build/rf2o_laser_odometry/librf2o_laser_odometry.a'
    project = Path(__file__).resolve().parent / 'rf2o-offline'
    with tempfile.TemporaryDirectory(prefix='sparx-rf2o-') as tmp:
        build = Path(tmp)
        with (destination / 'build.log').open('w') as log:
            subprocess.run(['cmake', '-S', str(project), '-B', str(build),
                            f'-DRF2O_SOURCE={source}', f'-DRF2O_LIBRARY={library}'],
                           check=True, stdout=log, stderr=subprocess.STDOUT)
            subprocess.run(['cmake', '--build', str(build), '-j', '2'],
                           check=True, stdout=log, stderr=subprocess.STDOUT)
        frames = {msg.header.frame_id for _, msg in scans}
        if len(frames) != 1:
            raise RuntimeError('Laser frame changed during capture.')
        transform = tf.lookup_transform('base_footprint', frames.pop(), Time()).transform
        p, q = transform.translation, transform.rotation
        input_file = build / 'scans.txt'
        with input_file.open('w') as stream:
            print(p.x, p.y, p.z, q.x, q.y, q.z, q.w, file=stream)
            for _, msg in scans:
                print(msg.header.stamp.sec, msg.header.stamp.nanosec, msg.angle_min,
                      msg.angle_max, msg.angle_increment, msg.range_min, msg.range_max,
                      len(msg.ranges), *msg.ranges, file=stream)
        raw = destination / 'rf2o-odom.csv'
        with (destination / 'rf2o.log').open('w') as log:
            subprocess.run([str(build / 'sparx_rf2o_offline'), str(input_file), str(raw)],
                           check=True, stdout=log, stderr=subprocess.STDOUT, timeout=max(40, .03 * len(scans)))
    with raw.open() as stream:
        rows = [(int(row['stamp_ns']), float(row['yaw_rad'])) for row in csv.DictReader(stream)]
    if len(rows) != len(scans) - 1:
        raise RuntimeError(f'Expected {len(scans) - 1} RF2O estimates, got {len(rows)}.')
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('output_directory', type=Path)
    args = parser.parse_args()
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or os.environ.get('ROS_DOMAIN_ID') in (None, '', '0', '42'):
        raise SystemExit('Set LOCALHOST discovery and use a dedicated domain other than 0 or 42.')
    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp':
        os.environ['CYCLONEDDS_URI'] = (
            '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
            '</Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery>'
            '<ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/>'
            '</Peers></Discovery></Domain></CycloneDDS>'
        )
    args.output_directory.mkdir()
    rclpy.init()
    try:
        records, tf = read_bag(args.bag)
        imu = records[IMU]
        scan = records['/scan']
        t0 = stamp_ns(imu[0][1].header)
        times = np.array([(stamp_ns(msg.header) - t0) / 1e9 for _, msg in imu])
        frames = sorted({msg.header.frame_id for _, msg in imu})
        if len(frames) != 1 or np.any(np.diff(times) <= 0):
            raise RuntimeError('IMU frame or timestamp sequence is inconsistent.')
        rotation = tf.lookup_transform('base_footprint', frames[0], Time()).transform.rotation
        rates = np.array([rotate(rotation, np.array([msg.angular_velocity.x,
                                                   msg.angular_velocity.y,
                                                   msg.angular_velocity.z]))[2]
                          for _, msg in imu])
        early = rates[times <= 5]
        late = rates[times >= times[-1] - 5]
        bias = float(np.mean(early))
        corrected = rates - bias
        integrated = np.r_[0, np.cumsum((corrected[1:] + corrected[:-1]) * np.diff(times) / 2)]
        rows = replay(scan, tf, args.output_directory)
    finally:
        rclpy.shutdown()

    odom_times = np.array([(ns - t0) / 1e9 for ns, _ in rows])
    if np.any(np.diff(odom_times) <= 0):
        raise RuntimeError('RF2O timestamps are not strictly increasing.')
    overlap = (odom_times >= times[0]) & (odom_times <= times[-1])
    if np.count_nonzero(overlap) < 20:
        raise RuntimeError('Insufficient timestamp overlap between RF2O and IMU.')
    rf_yaw = np.unwrap([yaw for _, yaw in rows])[overlap]
    imu_yaw = np.interp(odom_times[overlap], times, integrated)
    rf_yaw -= rf_yaw[0]
    imu_yaw -= imu_yaw[0]
    error_deg = np.degrees(imu_yaw - rf_yaw)
    summary = {
        'imu_samples': len(imu), 'scan_samples': len(scan), 'static_tf_messages': len(records['/tf_static']),
        'imu_frame': frames[0], 'imu_rate_hz': (len(times) - 1) / times[-1],
        'largest_imu_gap_ms': float(np.max(np.diff(times)) * 1000),
        'early_yaw_rate_rad_s_mean': bias, 'early_yaw_rate_rad_s_std': float(np.std(early)),
        'late_yaw_rate_rad_s_mean': float(np.mean(late)), 'late_yaw_rate_rad_s_std': float(np.std(late)),
        'rf2o_samples': len(rows), 'overlap_samples': int(np.count_nonzero(overlap)),
        'rf2o_yaw_min_max_deg': np.degrees([rf_yaw.min(), rf_yaw.max()]).tolist(),
        'imu_yaw_min_max_deg': np.degrees([imu_yaw.min(), imu_yaw.max()]).tolist(),
        'rf2o_final_yaw_deg': float(np.degrees(rf_yaw[-1])),
        'imu_final_yaw_deg': float(np.degrees(imu_yaw[-1])),
        'yaw_difference_rms_deg': float(np.sqrt(np.mean(error_deg ** 2))),
        'yaw_correlation': float(np.corrcoef(rf_yaw, imu_yaw)[0, 1]),
    }
    with (args.output_directory / 'yaw.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('seconds_from_first_imu', 'rf2o_yaw_deg', 'imu_yaw_deg', 'imu_minus_rf2o_deg'))
        writer.writerows(zip(odom_times[overlap], np.degrees(rf_yaw), np.degrees(imu_yaw), error_deg))
    output = json.dumps(summary, indent=2)
    (args.output_directory / 'summary.json').write_text(output + '\n', encoding='utf-8')
    print(output)


if __name__ == '__main__':
    main()
