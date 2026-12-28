"""Offline. Does the smear of laser sweeps taken while turning explain map error? Same recording, one change at a time.

plain     Sweeps as recorded.
forward   Move every beam to where it belongs at the sweep's start time, taking the first reading as the oldest.
reverse   The same, taking the last reading as the oldest. This is right for the RPLIDAR C1: its driver stores the
          readings against the direction of spin. Checked on Drive01 without SLAM and with it, 28 December 2026.
skip      Sweeps as recorded, leaving out those taken while turning faster than --rate.
Domain 71 loopback only, through replay_slam.py and its checks.
"""
import argparse
import copy
import json
from pathlib import Path
import sys

import numpy as np

import replay_slam


def unsmear(scans, poses, mount, order=1):
    q, m = mount.transform.rotation, mount.transform.translation
    turn = np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
    p, t = np.array([v[1:] for v in poses]), np.array([v[0] for v in poses])/1e9
    p[:, 2] = np.unwrap(p[:, 2])
    out = []
    for i, s in enumerate(scans):
        j = min(i, len(scans)-2)
        c, d = np.cos(p[i, 2]), np.sin(p[i, 2])
        speed = (p[j+1]-p[j])/(t[j+1]-t[j])
        vx, vy, w = c*speed[0]+d*speed[1], -d*speed[0]+c*speed[1], speed[2]
        r = np.array(s.ranges, float)
        k = np.arange(len(r))
        after = (k if order == 1 else len(r)-1-k)*s.time_increment
        ok = np.isfinite(r) & (r > 0)
        r = np.where(ok, r, 0)
        a = s.angle_min+k*s.angle_increment+turn
        x, y = r*np.cos(a)+m.x, r*np.sin(a)+m.y
        c, d = np.cos(w*after), np.sin(w*after)
        x, y = c*x-d*y+vx*after-m.x, d*x+c*y+vy*after-m.y
        bins = np.round(((np.arctan2(y, x)-turn-s.angle_min) % (2*np.pi))/s.angle_increment)
        new = np.full(len(r), np.inf)
        keep = ok & np.isfinite(bins)
        np.minimum.at(new, bins[keep].astype(int) % len(r), np.hypot(x, y)[keep])
        n = copy.deepcopy(s)
        n.ranges = [float(v) for v in new]
        out.append(n)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('how', choices=['plain', 'forward', 'reverse', 'skip'])
    p.add_argument('bag')
    p.add_argument('odometry')
    p.add_argument('out')
    p.add_argument('--config', required=True)
    p.add_argument('--speed', default='8')
    p.add_argument('--rate', type=float, default=20., help='deg/s, for skip')
    a = p.parse_args()
    read = replay_slam.inputs

    def changed(bag, odometry):
        scans, poses, mount, count = read(bag, odometry)
        if a.how in ('forward', 'reverse'):
            scans = unsmear(scans, poses, mount, 1 if a.how == 'forward' else -1)
        if a.how == 'skip':
            y, t = np.unwrap([v[3] for v in poses]), np.array([v[0] for v in poses])/1e9
            keep = np.abs(np.degrees(np.gradient(y, t))) < a.rate
            scans, poses = ([v for v, k in zip(x, keep) if k] for x in (scans, poses))
        print(a.how, len(scans), 'of', count, 'sweeps used', flush=True)
        return scans, poses, mount, count
    replay_slam.inputs = changed
    sys.argv = ['replay_slam.py', a.bag, a.odometry, a.out, '--config', a.config, '--speed', a.speed]
    replay_slam.main()


if __name__ == '__main__':
    main()
