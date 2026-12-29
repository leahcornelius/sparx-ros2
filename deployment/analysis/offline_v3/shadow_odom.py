"""Shadow fused odometry. Runs beside the robot's odometry and nothing may use its output.

Publishes <prefix>/odom_shadow and <prefix>/status with matching stamps, and <prefix>/scan_input for its own
RF2O child. Never /odom, a transform or a velocity. The live mode publishes on the robot's network, so it needs
the owner's approval each time. shadow_lab.py runs the same node on isolated domain 71.
"""
import argparse
from array import array
import csv
from datetime import datetime, timezone
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time
from types import SimpleNamespace

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from experiment import IMU, rotate, save, stamp_ns
from shadow_core import Core, Pacer

BASE = 'base_footprint'
RF2O = Path.home()/'sparx_ws/build/rf2o_laser_odometry/rf2o_laser_odometry_node'
RELIABLE = QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE)
SETTLE = 2.  # s between RF2O appearing and its first scan. It reads the laser mounting only once.


class Shadow(Node):
    def __init__(self, out, inputs='', prefix='/sparx/fusion'):
        super().__init__('sparx_fusion_shadow', enable_rosout=False, start_parameter_services=False)
        self.core, self.pacer, self.prefix = Core(), Pacer(), prefix
        self.tf, self.rot = Buffer(), None
        self.child = self.error = self.seen = None
        self.last_out = time.monotonic()
        # A session can last hours, so nothing here may keep an object for every sweep.
        self.relayed, self.unanswered = 0, {}
        self.latency = array('d')
        self.first_scan = None
        self.out = out
        self.file = (out/'poses.csv').open('x', newline='')
        self.rows = csv.writer(self.file)
        self.rows.writerow(['stamp_ns', 'x', 'y', 'yaw', 'rf_x', 'rf_y', 'rf_yaw', 'source', 'epoch',
                            'calibrated', 'after_scan_ms'])
        self.odom = self.create_publisher(Odometry, prefix+'/odom_shadow', 20)
        self.status = self.create_publisher(DiagnosticArray, prefix+'/status', 20)
        self.relay = self.create_publisher(LaserScan, prefix+'/scan_input', RELIABLE)
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, inputs+'/tf_static', self.on_tf, static)
        self.create_subscription(Imu, inputs+IMU, self.on_imu, RELIABLE)
        self.create_subscription(LaserScan, inputs+'/scan', self.on_scan, RELIABLE)
        self.create_subscription(Odometry, prefix+'/odom_input', self.on_laser, RELIABLE)
        self.create_timer(.005, self.tick)
        self.create_timer(.5, self.heartbeat)
        self.command = [str(RF2O), '--ros-args', '--log-level', 'error', '-r', '__node:=sparx_fusion_rf2o',
                        '-r', '/tf_static:='+inputs+'/tf_static', '-r', '/tf:='+prefix+'/unused_tf',
                        '-p', 'laser_scan_topic:='+prefix+'/scan_input', '-p', 'odom_topic:='+prefix+'/odom_input',
                        '-p', 'publish_tf:=false', '-p', 'base_frame_id:='+BASE, '-p', 'odom_frame_id:=odom_rf2o',
                        '-p', 'init_pose_from_topic:=""', '-p', 'freq:=100.0']
        self.scan_times = {}
        self.pose_in = {}

    def start_rf2o(self):
        self.child = subprocess.Popen(self.command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        threading.Thread(target=self.watch, args=(self.child.stdout,), daemon=True).start()

    def watch(self, stream):
        """RF2O logs an error and carries on with a wrong mounting if the transform is late. Treat it as fatal."""
        with (self.out/'rf2o.log').open('x') as log:
            for line in stream:
                log.write(line)
                log.flush()
                if 'ERROR' in line or 'FATAL' in line:
                    self.error = 'RF2O: '+line.strip()

    def on_tf(self, msg):
        for tr in msg.transforms:
            self.tf.set_transform_static(tr, 'shadow')

    def on_imu(self, msg):
        if self.rot is None:
            try:
                self.rot = self.tf.lookup_transform(BASE, msg.header.frame_id, Time()).transform.rotation
            except TransformException:
                return
        w, a = msg.angular_velocity, msg.linear_acceleration
        v = rotate(self.rot, np.array([[w.x, w.y, w.z], [a.x, a.y, a.z]]))
        self.core.imu(stamp_ns(msg.header), v[0], v[1])

    def ready(self, msg):
        if self.rot is None or not self.tf.can_transform(BASE, msg.header.frame_id, Time()):
            return False
        if self.relay.get_subscription_count() == 0 or self.count_publishers(self.prefix+'/odom_input') == 0:
            self.seen = None
            return False
        self.seen = self.seen or time.monotonic()
        return time.monotonic()-self.seen >= SETTLE

    def on_scan(self, msg):
        if not self.ready(msg):
            return
        ns, now = stamp_ns(msg.header), time.monotonic()
        self.first_scan = self.first_scan or ns
        if self.core.scan(ns, (len(msg.ranges)-1)*msg.time_increment, now):
            self.scan_times[ns] = now
            self.pacer.add(ns, msg)
            self.send()

    def send(self):
        scan = self.pacer.next(time.monotonic())
        if scan:
            self.unanswered[scan[0]] = self.relayed
            self.relayed += 1
            self.relay.publish(scan[1])

    def on_laser(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        ns = stamp_ns(msg.header)
        pose = p.x, p.y, 2*np.arctan2(q.z, q.w)
        self.pose_in[ns] = pose
        self.unanswered.pop(ns, None)
        self.pacer.answered(ns)
        self.send()
        self.core.laser(ns, pose)
        self.tick()

    def tick(self):
        self.send()
        for o in self.core.poll(time.monotonic()):
            self.publish(o)

    def report(self, stamp, level, message, **values):
        s = DiagnosticStatus(level=level, name='sparx_fusion_shadow', message=message,
                             values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
        msg = DiagnosticArray(status=[s])
        msg.header.stamp = stamp
        self.status.publish(msg)

    def publish(self, o):
        msg = Odometry()
        msg.header.stamp = stamp = Time(nanoseconds=o.stamp).to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom_shadow', BASE
        x, y, yaw = map(float, o.pose)
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = float(np.sin(yaw/2)), float(np.cos(yaw/2))
        # Planar. Unused axes and all speeds are marked unknown.
        msg.pose.covariance = np.diag([o.xy_var, o.xy_var, 1e6, 1e6, 1e6, o.yaw_var]).ravel()
        msg.twist.covariance = np.diag([1e6]*6).ravel()
        self.odom.publish(msg)
        good = o.source == 'gyro'
        level = DiagnosticStatus.OK if good else DiagnosticStatus.ERROR if o.source == 'restart' else DiagnosticStatus.WARN
        text = {'gyro': 'Gyro heading', 'laser': 'Laser heading only',
                'restart': 'Restarted. Heading before this point is no longer reliable'}[o.source]
        self.report(stamp, level, text, source=o.source, epoch=o.epoch, calibrated=o.calibrated,
                    bias_rad_s=self.core.f.bias)
        now = time.monotonic()
        self.last_out = now
        after = (now-self.scan_times.pop(o.stamp, now))*1000
        self.latency.append(after)
        self.rows.writerow([o.stamp, x, y, yaw, *self.pose_in.pop(o.stamp), o.source, o.epoch,
                            int(o.calibrated), f'{after:.2f}'])

    def heartbeat(self):
        if self.count_publishers(self.prefix+'/odom_input') > 1 or self.count_publishers(self.prefix+'/odom_shadow') > 1:
            self.error = 'Another fusion node is running'
        if self.child is not None and self.child.poll() is not None:
            self.error = self.error or f'RF2O stopped with code {self.child.returncode}'
        if time.monotonic()-self.last_out > .5:
            self.report(self.get_clock().now().to_msg(), DiagnosticStatus.ERROR, 'No fused heading. Waiting for sensors',
                        source='invalid', epoch=self.core.epoch, calibrated=self.core.f.bias is not None)
        for d in (self.scan_times, self.pose_in):
            while len(d) > 200:
                d.pop(next(iter(d)))

    def close(self):
        if self.child is not None and self.child.poll() is None:
            self.child.send_signal(signal.SIGINT)
            try:
                self.child.wait(3)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
        self.file.close()
        c = self.core
        save(self.out/'shadow.json', dict(
            error=self.error, counts=c.count, relayed=self.relayed, scans_dropped=self.pacer.dropped,
            unanswered_scans=[(i, ns) for ns, i in self.unanswered.items()], epochs=c.epoch, late_imu_ns=c.late,
            origin_ns=c.origin, first_scan_ns=self.first_scan, poses=len(self.latency), bias_events=[list(map(float, e)) for e in c.f.events],
            after_scan_ms_p50_p99_max=np.percentile(self.latency, [50, 99, 100]).tolist() if self.latency else None))


def run(out, seconds, inputs='', prefix='/sparx/fusion', stop=None):
    """Spin until time runs out, stop() is true, or a fault. The caller checks the environment first."""
    node = Shadow(out, inputs, prefix)
    try:
        node.start_rf2o()
        end = time.monotonic()+seconds
        while rclpy.ok() and time.monotonic() < end and not node.error and not (stop and stop()):
            rclpy.spin_once(node, timeout_sec=.02)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.close()
        node.destroy_node()
    if node.error:
        raise RuntimeError(node.error)


def live(argv=None):
    from field import ROOT
    from guide import live_check
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--live42', action='store_true', required=True)
    p.add_argument('--ready', choices=['isolated'], required=True)
    p.add_argument('--owner-approved', required=True, metavar='WORDS', help="the owner's approval to publish, saved with the run")
    p.add_argument('--minutes', type=float, required=True)
    args = p.parse_args(argv)
    live_check(SimpleNamespace(step='control', power='psu', ready=args.ready, live42=args.live42), os.environ)
    if not 0 < args.minutes <= 60 or not args.owner_approved.strip():
        raise ValueError('Up to 60 minutes, with the approval in words')
    if shutil.disk_usage(ROOT).free < 2*1024**3:
        raise RuntimeError('Less than 2 GiB free')
    # No recorder lock here. The test plan records the same session beside the shadow.
    out = ROOT/'shadow'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out.mkdir(parents=True)
    save(out/'run.json', dict(minutes=args.minutes, approval=args.owner_approved, domain=42))
    print('Shadow', out, flush=True)
    rclpy.init(args=[], domain_id=42)
    try:
        run(out, args.minutes*60)
    finally:
        rclpy.try_shutdown()
    print((out/'shadow.json').read_text())


if __name__ == '__main__':
    live()
