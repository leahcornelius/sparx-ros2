"""How many scans does RF2O lose with the normal start_odom.sh settings? Offline only, isolated domain 71.

Replays one bag's scans at their recorded arrival times to several RF2O copies: four at the script's 10 Hz,
started at different moments, and one at 100 Hz. --other adds two copies of another build, also at 10 Hz. Compares each path with the offline path that used every scan.
"""
import argparse
import hashlib
import json
from pathlib import Path
import secrets
import signal
import subprocess
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from experiment import IMU, read_bag, save, stamp_ns
from field import offline
from replay_slam import isolate
from shadow_odom import BASE, RELIABLE, RF2O

COPIES = {k: (RF2O, 10.) for k in ('10Hz_a', '10Hz_b', '10Hz_c', '10Hz_d')} | {'100Hz': (RF2O, 100.)}


def score(got, sent, reference):
    """got: stamp -> pose. sent: [(stamp, arrival ns)]. The first scan only starts RF2O, so it is not counted."""
    stamps = [s for s, _ in sent]
    missed = [i for i, s in enumerate(stamps) if s not in got]
    lost = [i for i in missed if i]
    after = {i: (sent[i+1][1]-sent[i][1])*1e-6 for i in lost if i+1 < len(sent)}
    ns = np.array(sorted(got))
    with np.load(reference/'inputs.npz') as f:
        _, i, j = np.intersect1d(ns, f['stamps'], return_indices=True)
        full = f['pose'][j]
    live = np.array([got[n] for n in ns])
    live[:, 2] = np.unwrap(live[:, 2])
    turn = np.degrees((live[i, 2]-live[i[0], 2])-(full[:, 2]-full[0, 2]))
    return dict(scans=len(sent)-1, lost=len(lost), lost_percent=100*len(lost)/(len(sent)-1),
                lost_next_within_15ms=sum(v < 15 for v in after.values()), lost_index=lost,
                longest_gap_ms=float(np.diff(ns).max()*1e-6), gaps_over_250ms=int((np.diff(ns) > 250e6).sum()),
                heading_difference_max_deg=np.abs(turn).max(), heading_difference_end_deg=turn[-1],
                offline_heading_span_deg=np.degrees(np.ptp(full[:, 2])))


def main(bag, out, reference, start, end, other=None):
    offline()
    copies = COPIES | ({k: (other, 10.) for k in ('other_a', 'other_b')} if other else {})
    out.mkdir(parents=True)
    isolate(out)
    records, _ = read_bag(bag)
    zero = records[IMU][0][0]
    scans = [(r, m) for r, m in records['/scan'] if start <= (r-zero)*1e-9 <= end]
    ns = '/sparx_loss_'+secrets.token_hex(4)
    rclpy.init(args=[], domain_id=71)
    node = rclpy.create_node('source', namespace=ns, enable_rosout=False, start_parameter_services=False)

    def pump(seconds):
        stop = time.monotonic()+seconds
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=max(0, stop-time.monotonic()))
    got, kids, log = {k: {} for k in copies}, [], (out/'rf2o.log').open('x')
    try:
        pump(1)
        if len(node.get_node_names()) != 1:
            raise RuntimeError('Other nodes on domain 71')
        static = node.create_publisher(TFMessage, ns+'/tf_static', QoSProfile(
            depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for _, m in records['/tf_static']:
            static.publish(m)
        pub = node.create_publisher(LaserScan, ns+'/scan', RELIABLE)
        for tag, (program, freq) in copies.items():
            def keep(m, t=tag):
                p, q = m.pose.pose.position, m.pose.pose.orientation
                got[t][stamp_ns(m.header)] = (p.x, p.y, 2*np.arctan2(q.z, q.w))
            node.create_subscription(Odometry, f'{ns}/odom_{tag}', keep, RELIABLE)
            kids.append(subprocess.Popen(
                [str(program), '--ros-args', '--log-level', 'error', '-r', '__node:=rf2o_'+tag, '-r', '/tf:='+ns+'/tf',
                 '-r', '/tf_static:='+ns+'/tf_static', '-p', 'laser_scan_topic:='+ns+'/scan',
                 '-p', f'odom_topic:={ns}/odom_{tag}', '-p', 'publish_tf:=true', '-p', 'base_frame_id:='+BASE,
                 '-p', 'odom_frame_id:=odom', '-p', 'init_pose_from_topic:=""', '-p', f'freq:={freq}'],
                stdout=log, stderr=subprocess.STDOUT))
            pump(.125)
        limit = time.monotonic()+15
        while pub.get_subscription_count() < len(copies):
            pump(.1)
            if time.monotonic() > limit:
                raise RuntimeError('RF2O did not start')
        pump(2)
        t0 = time.monotonic()
        for r, m in scans:
            pump(t0+(r-scans[0][0])*1e-9-time.monotonic())
            pub.publish(m)
        pump(1)
    finally:
        for k in kids:
            k.send_signal(signal.SIGINT)
        for k in kids:
            k.wait(10)
        log.close()
        node.destroy_node()
        rclpy.try_shutdown()
    if 'ERROR' in (out/'rf2o.log').read_text():
        raise RuntimeError('RF2O reported an error, see rf2o.log')
    sent = [(stamp_ns(m.header), r) for r, m in scans]
    gap = np.diff([r for _, r in sent])*1e-6
    result = dict(bag=str(bag), programs={k: dict(path=str(v[0]), freq=v[1], sha256=hashlib.sha256(
                      Path(v[0]).read_bytes()).hexdigest()) for k, v in copies.items()}, start_s=start, end_s=end, scans_arriving_within_15ms_of_last=int((gap < 15).sum()),
                  copies={k: score(v, sent, reference) for k, v in got.items()})
    save(out/'loss.json', result)
    print(json.dumps({k: v for k, v in result.items() if k not in ('copies', 'programs')}))
    for k, v in result['copies'].items():
        print(k, {a: round(b, 3) if isinstance(b, float) else b for a, b in v.items() if a != 'lost_index'})


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag', type=Path)
    p.add_argument('out', type=Path)
    p.add_argument('reference', type=Path, help='session folder from compare_sessions.py')
    p.add_argument('--start', type=float, default=0)
    p.add_argument('--end', type=float, default=1e4)
    p.add_argument('--other', type=Path, help='another rf2o_laser_odometry_node to run beside the installed one')
    a = p.parse_args()
    main(a.bag, a.out, a.reference, a.start, a.end, a.other)
