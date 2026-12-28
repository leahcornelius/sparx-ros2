"""Run the shadow node and the real RF2O node against a recording on isolated domain 71. Offline only.

Publishes one bag in real time with its recorded arrival times. Checks that every message arrived, that the
streamed path equals the batch estimator given the same laser poses, and that nothing used /odom, /tf or /cmd_vel.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry

from buffered import run
from experiment import IMU, Time, read_bag, rotate, save, stamp_ns
from field import TYPES, offline
from replay_slam import isolate
import shadow_core
import shadow_odom
from shadow_odom import RELIABLE, QoSProfile, ReliabilityPolicy, DurabilityPolicy

FORBIDDEN = ('/odom', '/tf', '/tf_static', '/cmd_vel')


def against_offline(ns, laser, fused, reference):
    """Difference from the full offline replay after lining both up at the first shared pose past calibration."""
    from metrics import transform
    with np.load(reference/'inputs.npz') as f, np.load(reference/'paths.npz') as p:
        stamps = f['stamps']
        full = dict(laser=p['rf2o'], fused=p['mid_adapt' if 'mid_adapt' in p else 'header_adapt'])
    shared, i, j = np.intersect1d(ns, stamps, return_indices=True)
    usable = np.isfinite(full['fused'][j]).all(axis=1)
    out = dict(shared=len(shared), invalid_offline=int((~usable).sum()))
    i, j = i[usable], j[usable]
    if len(i) < 2:
        return out
    for key, live in (('laser', laser), ('fused', fused)):
        a, b = live[i], full[key][j]
        xy = [transform(v[:, :2], v[0], inverse=True) for v in (a, b)]
        turn = np.degrees((a[:, 2]-a[0, 2])-(b[:, 2]-b[0, 2]))
        out[key] = dict(max_heading_deg=np.abs(turn).max(), end_heading_deg=turn[-1],
                        max_position_mm=1000*np.linalg.norm(xy[0]-xy[1], axis=1).max(),
                        moved_mm=1000*np.linalg.norm(xy[1], axis=1).max())
    return out


def read_poses(folder):
    with (folder/'poses.csv').open() as f:
        rows = list(csv.DictReader(f))
    ns = np.array([int(r['stamp_ns']) for r in rows])
    fused, laser = (np.array([[float(r[k]) for k in keys] for r in rows])
                    for keys in (('x', 'y', 'yaw'), ('rf_x', 'rf_y', 'rf_yaw')))
    laser[:, 2] = np.unwrap(laser[:, 2])
    return rows, ns, fused, laser, np.array([r['calibrated'] == '1' for r in rows])


def compare(folder, reference):
    """A finished live shadow run against the offline replay of the recording made beside it."""
    info = json.loads((folder/'shadow.json').read_text())
    _, ns, fused, laser, ok = read_poses(folder)
    if not ok.any():
        raise SystemExit('The gyro never calibrated')
    k = int(np.argmax(ok))
    print(json.dumps(dict(error=info['error'], counts=info['counts'], restarts=info['epochs'],
                          unanswered_scans=len(info['unanswered_scans']), after_scan_ms=info['after_scan_ms_p50_p99_max'],
                          offline=against_offline(ns[k:], laser[k:], fused[k:], reference)), indent=1, default=float))


def check(out, records, tf, first, last, reference=None):
    """Compare what the node produced with a batch rerun from the recording."""
    info = json.loads((out/'node/shadow.json').read_text())
    rows, ns, fused, laser, ok = read_poses(out/'node')
    lost, origin = set(info['late_imu_ns']), info['origin_ns']
    imu = [m for r, m in records[IMU] if first <= r <= last and stamp_ns(m.header) >= origin]
    imu = [m for m in imu if stamp_ns(m.header) not in lost]
    rot = tf.lookup_transform('base_footprint', imu[0].header.frame_id, Time()).transform.rotation
    def mounted(key):
        return rotate(rot, np.array([(v.x, v.y, v.z) for v in (getattr(m, key) for m in imu)]))
    u = np.array([(stamp_ns(m.header)-origin)*1e-9 for m in imu])
    g, a = mounted('angular_velocity'), mounted('linear_acceleration')
    sweep = {stamp_ns(m.header): (len(m.ranges)-1)*m.time_increment for _, m in records['/scan']}
    if info['epochs'] == 0:
        q = np.array([shadow_core.query((s-origin)*1e-9, sweep[s], True) for s in ns])
        batch, against = run(u, g, a, q, laser, 'adapt')[0], 'buffered.run'
    else:
        c, batch, against = shadow_core.Core(), [], 'shadow_core, all data on time'
        c.origin = origin
        i = 0
        for s, p in zip(ns, laser):
            c.scan(s, sweep[s], 0)
            c.laser(s, p)
            while i < len(u) and u[i] <= c.pending[-1][0]:
                c.imu(origin+round(u[i]*1e9), g[i], a[i])
                i += 1
            batch += [o.pose for o in c.poll(np.inf)]
        batch = np.array(batch)
    sent = {k: sum(first <= r <= last for r, _ in records[k]) for k in (IMU, '/scan')}
    extra = {}
    if reference is not None:
        k = int(np.argmax(ok))
        extra['offline'] = against_offline(ns[k:], laser[k:], fused[k:], reference)
    due = sum(first <= r <= last and stamp_ns(m.header) >= info['first_scan_ns'] for r, m in records['/scan'])
    return dict(extra, sent=sent, scans_due=due, counts=info['counts'], relayed=info['relayed'], poses=len(ns), epochs=info['epochs'],
                unanswered_scans=[i for i, _ in info['unanswered_scans']], after_scan_ms=info['after_scan_ms_p50_p99_max'],
                sources={k: sum(r['source'] == k for r in rows) for k in ('gyro', 'laser', 'restart')},
                batch=against, batch_max_difference=np.abs(fused-batch).max(),
                calibrated_from=int(np.argmax(ok)) if ok.any() else None,
                span_after_calibration_deg={k: np.degrees(np.ptp(v[ok, 2])) if ok.any() else None
                                            for k, v in (('laser', laser), ('fused', fused))})


def lab(bag, out, start, end, reference=None):
    offline()
    out.mkdir(parents=True)
    isolate(out)
    records, tf = read_bag(bag)
    zero = records[IMU][0][0]
    first, last = zero+int(start*1e9), zero+int(end*1e9)
    ns = '/sparx_lab_'+secrets.token_hex(4)
    rclpy.init(args=[], domain_id=71)
    node = rclpy.create_node('source', namespace=ns, enable_rosout=False, start_parameter_services=False)
    def pump(seconds):
        stop = time.monotonic()+seconds
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=max(0, stop-time.monotonic()))
    child = None
    poses, states, seen = [], [], set()
    try:
        pump(1)
        if len(node.get_node_names()) != 1:
            raise RuntimeError('Other nodes on domain 71')
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pubs = {k: node.create_publisher(v[0], ns+k, static if k == '/tf_static' else RELIABLE) for k, v in TYPES.items()}
        node.create_subscription(Odometry, ns+'/fusion/odom_shadow', poses.append, RELIABLE)
        node.create_subscription(DiagnosticArray, ns+'/fusion/status', states.append, RELIABLE)
        for _, m in records['/tf_static']:
            pubs['/tf_static'].publish(m)
        child = subprocess.Popen([sys.executable, '-B', __file__, 'node', str(out/'node'), ns], start_new_session=True)
        limit = time.monotonic()+15
        while any(p.get_subscription_count() < 1 for p in pubs.values()):
            pump(.1)
            if time.monotonic() > limit or child.poll() is not None:
                raise RuntimeError('Shadow node did not start')
        pump(1)
        events = sorted((r, k, i) for k in (IMU, '/scan') for i, (r, _) in enumerate(records[k]) if first <= r <= last)
        t0 = time.monotonic()
        for n, (r, k, i) in enumerate(events):
            pump(t0+(r-first)*1e-9-time.monotonic())
            pubs[k].publish(records[k][i][1])
            if n % 1000 == 0:
                seen |= {t for t in FORBIDDEN if node.count_publishers(t)}
                if child.poll() is not None:
                    raise RuntimeError('Shadow node stopped early')
        pump(1)
    finally:
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
            child.wait(10)
        pump(.2)
        node.destroy_node()
        rclpy.try_shutdown()
    result = check(out, records, tf, first, last, reference)
    stamps = [stamp_ns(m.header) for m in poses]
    status = {stamp_ns(m.header) for m in states}
    result.update(bag=str(bag), start_s=start, end_s=end, received_poses=len(poses), forbidden_topics=sorted(seen),
                  poses_without_status=sum(s not in status for s in stamps),
                  invalid_reports=sum(m.status[0].message.startswith('No fused') for m in states))
    c = result['counts']
    result['pass'] = bool(c['imu'] == result['sent'][IMU] and c['scan'] == result['scans_due'] and
                          result['unanswered_scans'] == [0] and
                          result['batch_max_difference'] < 1e-9 and not seen and
                          len(poses) == result['poses'] and result['poses_without_status'] == 0)
    save(out/'lab.json', result)
    print(json.dumps(result, indent=1, default=float))
    if not result['pass']:
        raise SystemExit('Lab check failed')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('bag', type=Path)
    r.add_argument('out', type=Path)
    r.add_argument('--start', type=float, default=0)
    r.add_argument('--end', type=float, default=1e4)
    r.add_argument('--reference', type=Path, help='session folder from compare_sessions.py')
    c = sub.add_parser('compare', help='live shadow folder against a compare_sessions.py session folder')
    c.add_argument('shadow', type=Path)
    c.add_argument('reference', type=Path)
    n = sub.add_parser('node')
    n.add_argument('out', type=Path)
    n.add_argument('ns')
    args = p.parse_args()
    if args.cmd == 'run':
        lab(args.bag, args.out, args.start, args.end, args.reference)
    elif args.cmd == 'compare':
        compare(args.shadow, args.reference)
    else:
        if os.environ.get('ROS_DOMAIN_ID') != '71' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
            raise SystemExit('Domain 71 on this computer only')
        args.out.mkdir()
        rclpy.init(args=[], domain_id=71)
        try:
            shadow_odom.run(args.out, 700, args.ns, args.ns+'/fusion')
        finally:
            rclpy.try_shutdown()
