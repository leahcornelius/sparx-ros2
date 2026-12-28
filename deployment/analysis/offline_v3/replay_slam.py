#!/usr/bin/env python3
"""Replay recorded lidar with one candidate planar odometry trace into private SLAM."""
import argparse
import csv
import hashlib
import json
import math
import os
import re
from pathlib import Path
import secrets
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import rosbag2_py as rb
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
import yaml


CYCLONE = (
    '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
    '</Interfaces><AllowMulticast>false</AllowMulticast>'
    '<MaxMessageSize>1400B</MaxMessageSize><FragmentSize>1152B</FragmentSize></General><Discovery>'
    '<ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/>'
    '</Peers></Discovery></Domain></CycloneDDS>'
)
BASE = 'base_footprint'
EXE = Path('/opt/ros/jazzy/lib/slam_toolbox/sync_slam_toolbox_node')


def isolate(out):
    for key in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                'ROS_SUPER_CLIENT', 'ROS_SECURITY_KEYSTORE'):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID='71', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', CYCLONEDDS_URI=CYCLONE,
                      ROS_LOG_DIR=str(out / 'logs'))
    if os.environ.get('ROS_DISTRO') != 'jazzy':
        raise RuntimeError('Source /opt/ros/jazzy/setup.bash first.')


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def inputs(bag, odometry):
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(bag), storage_id='mcap'), rb.ConverterOptions('', ''))
    reader.set_filter(rb.StorageFilter(topics=['/scan', '/tf_static']))
    scans, static = [], Buffer()
    seen = {}
    while reader.has_next():
        topic, buf, _ = reader.read_next()
        if topic == '/scan':
            scans.append(deserialize_message(buf, LaserScan))
        elif topic == '/tf_static':
            for tf in deserialize_message(buf, TFMessage).transforms:
                edge = (tf.header.frame_id, tf.transform)
                if seen.setdefault(tf.child_frame_id, edge) != edge:
                    raise ValueError('Conflicting static transforms')
                static.set_transform_static(tf, 'bag')
    times = [ns(m.header.stamp) for m in scans]
    if len(scans) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError('Need strictly increasing scans')
    if {m.header.frame_id for m in scans} != {'laser_frame'}:
        raise ValueError('Expected laser_frame throughout')
    mount = static.lookup_transform(BASE, 'laser_frame', Time())
    with odometry.open() as stream:
        poses = [(int(r['stamp_ns']), float(r['x']), float(r['y']),
                  float(r['yaw'] if 'yaw' in r else r['yaw_rad']))
                 for r in csv.DictReader(stream)]
    stamps = [p[0] for p in poses]
    if len(poses) < 2 or not np.isfinite(poses).all() or np.any(np.diff(stamps) <= 0):
        raise ValueError('Need finite, strictly increasing odometry')
    if len(times) - len(stamps) not in (0, 1, 2) or stamps != times[-len(stamps):]:
        raise ValueError('Odometry must match every scan timestamp except up to two initial scans')
    return scans[-len(poses):], poses, mount, len(times)


def setup_config(path, out, namespace):
    params = yaml.safe_load(path.read_text())['slam_toolbox']['ros__parameters']
    if params.get('map_file_name') or params['mode'] != 'mapping':
        raise ValueError('Only fresh mapping is supported')
    params.update(use_sim_time=True, use_lifecycle_manager=False, use_map_saver=False,
                  enable_interactive_mode=False, scan_topic=namespace + '/scan',
                  odom_frame='odom', base_frame=BASE, map_frame='map', restamp_tf=False)
    config = out / 'slam.yaml'
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    args = [str(EXE), '--ros-args', '--log-level', 'tf2_ros_message_filter:=debug', '--params-file', str(config),
            '-r', '__ns:=' + namespace, '-r', '__node:=slam_toolbox']
    for name in ('/clock', '/tf', '/tf_static', '/map', '/map_metadata', '/pose'):
        args.extend(['-r', name + ':=' + namespace + name])
    return args


class Replay:
    def __init__(self, node, namespace):
        self.node, self.namespace = node, namespace
        self.driver = None
        self.maps = 0
        self.grid = None
        self.poses, self.transforms = [], []
        self.graph = {}

    def spin(self, seconds, until=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if self.driver and self.driver.poll() is not None:
                raise RuntimeError(f'SLAM exited with {self.driver.returncode}')
            if until and until():
                return
            rclpy.spin_once(self.node, timeout_sec=max(0, min(0.02, deadline - time.monotonic())))
        if until and not until():
            raise TimeoutError(f'Expected graph or data did not arrive. {self.snapshot()}')

    def snapshot(self):
        return {'nodes': self.node.get_node_names_and_namespaces(),
                'topics': dict(self.node.get_topic_names_and_types())}

    def check_graph(self):
        foreign = [(n, s) for n, s in self.node.get_node_names_and_namespaces()
                   if s != self.namespace]
        if foreign:
            raise RuntimeError(f'Other nodes on local domain 71. Aborting: {foreign}')

    def on_map(self, msg):
        if msg.header.frame_id != 'map':
            raise RuntimeError('Unexpected occupancy frame')
        self.grid = msg
        self.maps += 1

    def on_pose(self, msg):
        if msg.header.frame_id != 'map':
            raise RuntimeError('Unexpected SLAM pose frame')
        p = msg.pose.pose
        self.poses.append((ns(msg.header.stamp), p.position.x, p.position.y, yaw(p.orientation)))

    def on_tf(self, msg):
        for t in msg.transforms:
            pair = t.header.frame_id, t.child_frame_id
            if pair == ('map', 'odom'):
                p = t.transform.translation
                self.transforms.append((ns(t.header.stamp), p.x, p.y, yaw(t.transform.rotation)))
            elif pair != ('odom', BASE):
                raise RuntimeError(f'Unexpected dynamic TF {pair}')

    def run(self, scans, poses, mount, speed):
        node = self.node
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        clock = node.create_publisher(Clock, 'clock', 20)
        tf = node.create_publisher(TFMessage, 'tf', 100)
        static = node.create_publisher(TFMessage, 'tf_static', transient)
        lidar = node.create_publisher(LaserScan, 'scan', 10)
        node.create_subscription(OccupancyGrid, 'map', self.on_map, 10)
        node.create_subscription(PoseWithCovarianceStamped, 'pose', self.on_pose, 100)
        node.create_subscription(TFMessage, 'tf', self.on_tf, 200)
        change = node.create_client(ChangeState, 'slam_toolbox/change_state')
        self.spin(10, change.service_is_ready)
        self.check_graph()
        self.spin(5, lambda: clock.get_subscription_count())
        clock.publish(Clock(clock=scans[0].header.stamp))
        self.spin(0.2)
        for action in [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]:
            future = change.call_async(ChangeState.Request(transition=Transition(id=action)))
            self.spin(15, future.done)
            if not future.result().success:
                raise RuntimeError(f'Failed lifecycle transition {action}')
        self.spin(10, lambda: lidar.get_subscription_count() == 1 and static.get_subscription_count()
                  and tf.get_subscription_count() >= 2 and clock.get_subscription_count())
        self.check_graph()
        self.graph = self.snapshot()
        for topic in self.graph['topics']:
            if topic not in ('/rosout', '/parameter_events') and not topic.startswith(self.namespace+'/'):
                raise RuntimeError(f'Unexpected topic outside replay namespace: {topic}')
        clock.publish(Clock(clock=scans[0].header.stamp))
        static.publish(TFMessage(transforms=[mount]))
        self.spin(0.35)
        for i, (scan, (stamp, x, y, angle)) in enumerate(zip(scans, poses, strict=True)):
            if i % 100 == 0:
                self.check_graph()
            t = TransformStamped(child_frame_id=BASE)
            t.header.frame_id = 'odom'
            t.header.stamp = scan.header.stamp
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.w = math.cos(angle / 2)
            t.transform.rotation.z = math.sin(angle / 2)
            clock.publish(Clock(clock=scan.header.stamp))
            tf.publish(TFMessage(transforms=[t]))
            self.spin(0.002)
            lidar.publish(scan)
            elapsed = (poses[i+1][0] - stamp) / 1e9 if i+1 < len(poses) else 0.1
            self.spin(max(0.002, elapsed / speed - 0.002))
        # Let the synchronous queue drain, then advance simulated time for a final map.
        self.spin(0.8)
        before = self.maps
        for j in range(1, 41):
            clock.publish(Clock(clock=Time(nanoseconds=poses[-1][0]+100_000_000*j).to_msg()))
            self.spin(0.04)
        self.spin(0.5)
        self.check_graph()
        if self.grid is None or not self.transforms or not self.poses:
            raise RuntimeError(f'Incomplete replay, {self.maps} grids, {len(self.transforms)} TF, '
                               f'{len(self.poses)} poses. {self.graph}')
        return self.maps - before

    def save(self, out):
        m = self.grid
        origin = m.info.origin
        grid = np.asarray(m.data, dtype=np.int8).reshape((m.info.height, m.info.width))
        np.savez_compressed(out / 'map.npz', grid=grid, resolution=m.info.resolution,
                            origin=[origin.position.x, origin.position.y, yaw(origin.orientation)])
        for name, rows in [('pose', self.poses), ('map_to_odom', self.transforms)]:
            with (out / (name + '.csv')).open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['stamp_ns', 'x', 'y', 'yaw'])
                writer.writerows(rows)
        return {'grids': self.maps, 'grid_stamp_ns': ns(m.header.stamp),
                'shape': grid.shape, 'occupied': int((grid == 100).sum()),
                'free': int((grid == 0).sum()), 'unknown': int((grid == -1).sum()),
                'slam_pose_count': len(self.poses), 'map_to_odom_tf_count': len(self.transforms),
                'last_pose_stamp_ns': self.poses[-1][0], 'graph': self.graph}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('odometry', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--config', type=Path, default=Path.home() / 'sparx_ws/config/slam.yaml')
    parser.add_argument('--speed', type=float, default=5.0)
    args = parser.parse_args()
    if not 0.1 <= args.speed <= 10:
        parser.error('speed must be in [0.1, 10]')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    isolate(out)
    namespace = '/sparx_replay_' + secrets.token_hex(5)
    command = setup_config(args.config, out, namespace)
    scans, poses, mount, count = inputs(args.bag, args.odometry)
    tic = time.monotonic()
    rclpy.init(args=[], domain_id=71)
    node = rclpy.create_node('replay', namespace=namespace)
    replay = Replay(node, namespace)
    try:
        replay.spin(1.0)
        replay.check_graph()
        with (out / 'slam.log').open('w') as log:
            child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
            replay.driver = child
            try:
                drained = replay.run(scans, poses, mount, args.speed)
            finally:
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:
                        child.wait(6)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    stats = replay.save(out)
    log_text = (out / 'slam.log').read_text()
    matches = re.findall(r'Successful Transforms: (\d+).*Messages received: (\d+), Total dropped: (\d+)', log_text)
    counts = tuple(map(int, matches[-1])) if matches else None
    checks = {'successful_exit': child.returncode == 0,
              'all_scans_transformed': counts == (len(scans), len(scans), 0),
              'map_covers_last_stamp': stats['grid_stamp_ns'] == poses[-1][0],
              'first_pose_anchored': replay.poses[0][0] == poses[0][0],
              'nonempty': min(stats['free'], stats['occupied']) > 0}
    stats.update(validation=checks, filter_success_received_dropped=counts,
                 first_odom_xyyaw=poses[0][1:], script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    stats.update(bag=str(args.bag.resolve()), odometry=str(args.odometry.resolve()),
                 odometry_sha256=hashlib.sha256(args.odometry.read_bytes()).hexdigest(),
                 input_config_sha256=hashlib.sha256(args.config.read_bytes()).hexdigest(),
                 requested_speed=args.speed, wall_seconds=time.monotonic() - tic,
                 domain_id=71, discovery='LOCALHOST', cyclonedds_uri=CYCLONE, command=command,
                 slam_version=ET.parse('/opt/ros/jazzy/share/slam_toolbox/package.xml').findtext('version'),
                 recorded_scans=count, replayed_scans=len(scans), first_ns=poses[0][0],
                 last_ns=poses[-1][0], final_grids_during_drain=drained, exit_code=child.returncode)
    (out / 'diagnostics.json').write_text(json.dumps(stats, indent=2) + '\n')
    print({k: v for k, v in stats.items() if k not in ('command', 'graph', 'cyclonedds_uri')})
    if not all(checks.values()):
        raise RuntimeError(f'Incomplete validation. {checks}')


if __name__ == '__main__':
    main()

