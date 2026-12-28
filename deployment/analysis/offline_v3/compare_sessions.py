"""Laser-only against fused odometry over saved recordings, and what IMU stalls do. Offline only.

compare  fresh RF2O replay of each bag, then the laser, original EKF and buffered gyro paths.
         'live' repeats the adaptive path with the recorded arrival times, so late samples count as lost.
stalls   delete IMU spans from the inputs saved by compare and measure the change from the intact path.
Failed acquisitions are replayed as diagnostics and keep their failed status. No accuracy is claimed,
because none of these recordings has an independent heading reference.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from bias import IMU_GAP
from buffered import query, run
from experiment import IMU, Time, baseline, read_bag, read_pose, replay, rotate, save, stamp_ns
from field import offline
from fusion import track

POLICIES = ('fixed', 'lock', 'adapt', 'strict')
WAIT_NS = 20_000_000  # reorder allowance used by lab_node.py
FIRST = (5, 9)        # settled windows from field.score


def gaps(ns, limit_ms):
    d = np.diff(ns)*1e-6
    return [dict(at_s=float((ns[i]-ns[0])*1e-9), ms=float(d[i])) for i in np.flatnonzero(d > limit_ms)]


def summary(t, yaw, modes=None):
    """Heading in degrees relative to the first settled window. Same windows as field.score."""
    h = np.degrees(yaw)
    a = (t >= FIRST[0]) & (t < FIRST[1])
    b = (t >= t[-1]-7) & (t < t[-1]-2)
    if min(a.sum(), b.sum()) < 25:
        raise ValueError('Insufficient settled samples')
    ok = np.isfinite(h)
    out = dict(invalid=int((~ok).sum()))
    if ok.all():
        change = h[b].mean()-h[a].mean()
        later = h[t >= FIRST[1]]-h[a].mean()
        out.update(change_deg=change, deg_per_min=change*60/(t[b].mean()-t[a].mean()),
                   span_deg=np.ptp(h[t > 5]), worst_deg=abs(later).max())
    if modes is not None:
        dt = np.r_[0, np.diff(t)]
        lost = modes == 'imu_gap'
        out.update(fallback=int(lost.sum()), fallback_s=dt[lost].sum(),
                   laser_gaps=int((modes == 'lidar_gap').sum()))
    return out


def blackout(u, start, length):
    return (u < start) | (u >= start+length)


def turning(t, yaw, start, length, margin=.3, limit=1.):
    """True if the reference turned over 1 degree in the stall, including the scans either side."""
    w = (t >= start-margin) & (t < start+length+margin)
    return bool(np.degrees(np.ptp(yaw[w])) > limit)


def restart(t, pose, u, gyro, accel, path):
    """Buffered paths stay invalid after a gap neither sensor covers. Begin again at the first lost pose."""
    i = int(np.flatnonzero(np.isnan(path[:, 2]))[0])
    if t[-1]-t[i] < 25:
        return dict(from_s=t[i], status='too little data left')
    keep = u >= t[i]-IMU_GAP
    again, modes, info = run(u[keep], gyro[keep], accel[keep], t[i:], pose[i:], 'adapt')
    rel = t[i:]-t[i]
    return dict(from_s=t[i], rf2o=summary(rel, pose[i:, 2]), header_adapt=summary(rel, again[:, 2], modes),
                lock_after_s=None if info['lock_s'] is None else info['lock_s']-t[i])


def sha(bag):
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(bag.glob('*.mcap'))}


def session(bag, out):
    out.mkdir()
    before = sha(bag)
    saved = bag.parent/'quality.json'
    quality = json.loads(saved.read_text()) if saved.exists() else None
    if quality and quality['hashes'] != before:
        raise ValueError('Bag differs from its saved hash')
    records, tf = read_bag(bag)
    imu, scans = records[IMU], records['/scan']
    ns, ls = (np.array([stamp_ns(m.header) for _, m in r]) for r in (imu, scans))
    if (np.diff(ns) <= 0).any() or (np.diff(ls) <= 0).any():
        raise ValueError('Non-increasing header stamps')
    rot = tf.lookup_transform('base_footprint', imu[0][1].header.frame_id, Time()).transform.rotation
    def mounted(key):
        vs = [getattr(m, key) for _, m in imu]
        return rotate(rot, np.array([(v.x, v.y, v.z) for v in vs]))
    gyro, accel = mounted('angular_velocity'), mounted('linear_acceleration')
    replay(scans, tf, out)
    stamps, t, pose = read_pose(out/'rf2o-odom.csv', scans, ns[0], ns[-1])
    u = (ns-ns[0])*1e-9
    sweep = {s: (len(m.ranges)-1)*m.time_increment for s, (_, m) in zip(ls, scans)}
    duration = np.array([sweep[s] for s in stamps])
    received = {s: r for s, (r, _) in zip(ls, scans)}
    arrival = (np.array([r for r, _ in imu]), np.array([received[s] for s in stamps])+WAIT_NS)
    np.savez_compressed(out/'inputs.npz', stamps=stamps, t=t, pose=pose, u=u, gyro=gyro, accel=accel,
                        duration=duration)
    d = dict(bag=str(bag), hashes=before, accepted=None if quality is None else quality['pass'],
             duration_s=u[-1], imu_gaps=gaps(ns, IMU_GAP*1000), scan_gaps=gaps(ls, 150),
             long_sweeps=int((duration > .120).sum()), methods={})
    paths = {}
    ref = baseline(t, pose, u, gyro[:, 2])
    for key in ('rf2o', 'ekf'):
        paths[key] = track(pose, ref[key])
        d['methods'][key] = summary(t, paths[key][:, 2])
    plans = [('header_'+k, t, k, None) for k in POLICIES]+[('live_adapt', t, 'adapt', arrival)]
    if d['long_sweeps']:
        d['midpoint'] = 'not supported, sweep over 120 ms'
    else:
        mid = np.array([query(a, b, True) for a, b in zip(t, duration)])
        plans.append(('mid_adapt', mid, 'adapt', None))
    for name, q, policy, arrive in plans:
        path, modes, info = run(u, gyro, accel, q, pose, policy, arrive)
        paths[name] = path
        d['methods'][name] = dict(summary(t, path[:, 2], modes), lock_s=info['lock_s'],
                                  late_samples=info['late'], updates=max(0, len(info['events'])-1))
    if np.isnan(paths['header_adapt']).any():
        d['restart'] = restart(t, pose, u, gyro, accel, paths['header_adapt'])
    np.savez_compressed(out/'paths.npz', t=t, **paths)
    if sha(bag) != before:
        raise RuntimeError('Recording changed during replay')
    save(out/'summary.json', d)
    return d


def compare(out, bags):
    out.mkdir(parents=True)
    rows = {}
    for bag in bags:
        sid = bag.parent.name if bag.name == 'bag' else bag.name
        try:
            rows[sid] = session(bag, out/sid)
        except Exception as exc:
            rows[sid] = dict(bag=str(bag), excluded=f'{type(exc).__name__}: {exc}')
        print(sid, rows[sid].get('excluded', 'ok'), flush=True)
    save(out/'comparison.json', rows)


def laser_gap(u, g, a, q, p):
    """A 0.3 s laser gap at three moments. Counts poses lost to an unobservable interval."""
    out = {}
    for label, at, imu_from in (('before_lock', 3., None), ('after_lock', 20., None),
                                ('inside_1s_imu_stall', 20.4, 20.)):
        scans = (q < at) | (q >= at+.21)
        keep = np.ones(len(u), bool) if imu_from is None else blackout(u, imu_from, 1)
        path, _, _ = run(u[keep], g[keep], a[keep], q[scans], p[scans], 'adapt')
        out[label] = dict(poses=len(path), lost=int(np.isnan(path[:, 2]).sum()))
    return out


def stalls(src, out, names, lengths, step, midpoint=False):
    result = {}
    for name in names:
        with np.load(src/name/'inputs.npz') as f:
            t, p, u, g, a = [f[k] for k in ('t', 'pose', 'u', 'gyro', 'accel')]
            if midpoint:
                t = np.array([query(x, d, True) for x, d in zip(t, f['duration'])])
        ref = run(u, g, a, t, p, 'adapt')[0]
        rows = []
        for length in lengths:
            for start in np.arange(12, t[-1]-length-3, step):
                keep = blackout(u, start, length)
                path, modes, _ = run(u[keep], g[keep], a[keep], t, p, 'adapt')
                err = np.degrees(path[:, 2]-ref[:, 2])
                rows.append(dict(length_s=length, start_s=start, moving=turning(t, ref[:, 2], start, length),
                                 fallback=int((modes == 'imu_gap').sum()),
                                 invalid=int(np.isnan(err).sum()),
                                 final_deg=err[-1], worst_deg=abs(err).max()))
        startup = {}
        for policy in POLICIES:
            keep = blackout(u, 3.5, 3)
            path, modes, info = run(u[keep], g[keep], a[keep], t, p, policy)
            startup[policy] = dict(lock_s=info['lock_s'], gyro_share=float((modes == 'gyro').mean()))
        table = []
        for length in lengths:
            for moving in (False, True):
                v = np.array([[abs(r['final_deg']), r['worst_deg']] for r in rows
                              if r['length_s'] == length and r['moving'] == moving])
                if len(v):
                    table.append(dict(length_s=length, moving=moving, n=len(v),
                                      median_final_deg=np.median(v[:, 0]), max_final_deg=v[:, 0].max(),
                                      max_anytime_deg=v[:, 1].max()))
        result[name] = dict(midpoint=midpoint, table=table, laser_gap=laser_gap(u, g, a, t, p), startup_stall_3s=startup, trials=rows)
        print(name, flush=True)
    save(out, result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('compare')
    c.add_argument('out', type=Path)
    c.add_argument('bags', type=Path, nargs='+')
    s = sub.add_parser('stalls')
    s.add_argument('src', type=Path)
    s.add_argument('out', type=Path)
    s.add_argument('names', nargs='+')
    s.add_argument('--lengths', type=float, nargs='+', default=[.5, 1, 5, 15])
    s.add_argument('--step', type=float, default=5)
    s.add_argument('--midpoint', action='store_true')
    args = parser.parse_args()
    offline()
    if args.cmd == 'compare':
        compare(args.out, args.bags)
    else:
        stalls(args.src, args.out, args.names, args.lengths, args.step, args.midpoint)
