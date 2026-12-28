"""Offline. True start-to-end offset of a parked loop, from laser views alone, against each odometry path.

Matches the still view at the end to the still view at the start. Uses no odometry, so it does not favour a method.
Only valid when both views see mostly the same fixed surroundings.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

from map_run import METHODS, ends
from replay_slam import Time, inputs


def view(scans, mount, picks):
    """Median range per beam over still sweeps, as points in base_footprint."""
    r = np.array([scans[i].ranges for i in picks], float)
    r[~np.isfinite(r) | (r < .15) | (r > 10)] = np.nan
    ok = np.isfinite(r).mean(axis=0) > .6
    s = scans[picks[0]]
    a, d = s.angle_min+np.arange(r.shape[1])*s.angle_increment, np.nanmedian(np.where(ok, r, 0), axis=0)
    q, t = mount.transform.rotation, mount.transform.translation
    R = np.array([[1-2*(q.y**2+q.z**2), 2*(q.x*q.y-q.z*q.w)], [2*(q.x*q.y+q.z*q.w), 1-2*(q.x**2+q.z**2)]])
    return (np.c_[d*np.cos(a), d*np.sin(a)][ok]) @ R.T+[t.x, t.y]


def move(p, v):
    c, s = np.cos(v[2]), np.sin(v[2])
    return p @ np.array([[c, s], [-s, c]])+v[:2]


def match(start, end):
    """Pose of the end view in the start frame. Tries many starting guesses, so a bad guess cannot decide it."""
    tree, best = cKDTree(start), None
    for x in (-.3, 0, .3):
        for y in (-.3, 0, .3):
            for deg in range(-30, 31, 10):
                v = np.array([x, y, np.radians(deg)])
                for reach in (.5, .2, .1, .1, .06, .06, .06):
                    d, j = tree.query(move(end, v))
                    k = d < reach
                    if k.sum() < 60:
                        break
                    v = least_squares(lambda u: (move(end[k], u)-start[j[k]]).ravel(), v, loss='soft_l1', f_scale=.02).x
                d = tree.query(move(end, v))[0]
                score = (d < .04).mean()
                if best is None or score > best[0]:
                    best = score, v, float(np.median(d[d < .04])*1000) if score else np.inf
    return best


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag', type=Path)
    p.add_argument('maps', type=Path, help='Folder from map_run.py')
    args = p.parse_args()
    scans, poses, mount, _ = inputs(args.bag, args.maps/'rf2o.csv')
    t = np.array([q[0] for q in poses])/1e9
    first, last = np.where((t >= t[0]+4) & (t < t[0]+9))[0], np.where((t >= t[-1]-7) & (t < t[-1]-2))[0]
    a = view(scans, mount, first)
    score, v, mm = match(a, view(scans, mount, last))
    # The same match on two halves of the still start must give about zero, or the tool is not trusted.
    zero = match(view(scans, mount, first[:len(first)//2]), view(scans, mount, first[len(first)//2:]))[1]
    out = dict(true=dict(x_cm=100*v[0], y_cm=100*v[1], heading_deg=np.degrees(v[2]), matched=score, fit_mm=mm),
               still_check=dict(cm=100*np.hypot(*zero[:2]), deg=np.degrees(zero[2])), methods={})
    for key in METHODS:
        q = np.loadtxt(args.maps/(key+'.csv'), delimiter=',', skiprows=1)[:, 1:]
        A, B = q[first].mean(axis=0), q[last].mean(axis=0)
        c, s = np.cos(A[2]), np.sin(A[2])
        d = np.array([[c, s], [-s, c]]) @ (B[:2]-A[:2])
        h = np.degrees(B[2]-A[2]-v[2])
        out['methods'][key] = dict(x_cm=100*d[0], y_cm=100*d[1], heading_deg=np.degrees(np.angle(np.exp(1j*(B[2]-A[2])))),
                                   position_error_cm=100*np.hypot(*(d-v[:2])), heading_error_deg=(h+180) % 360-180,
                                   turned_total_deg=float(np.degrees(np.abs(np.diff(q[::5, 2])).sum())))
    print(json.dumps(json.loads(json.dumps(out, default=float), parse_float=lambda x: round(float(x), 2)), indent=1))


if __name__ == '__main__':
    main()
