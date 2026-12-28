"""Offline. Build one map with laser-only odometry and one with fused heading from the same recording.

Sweeps taken while turning faster than --max-turn are left out of the maps, because they smear. 0 keeps them all.
Replays on domain 71 loopback only. Position still comes from the laser in both. Neither map is ground truth.
"""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

import guide

HERE = Path(__file__).resolve().parent
CONFIG = guide.DATA/'analysis/v3-slam/precision.yaml'
METHODS = {'rf2o': 'Laser only', 'header_adapt': 'Laser and gyro fused'}


def export(path, stamps, poses):
    if not np.isfinite(poses).all():
        raise ValueError('The path has a gap, so it cannot be mapped')
    with path.open('x', newline='') as f:
        w = csv.writer(f)
        w.writerow(['stamp_ns', 'x', 'y', 'yaw'])
        w.writerows((int(s), *p) for s, p in zip(stamps, poses, strict=True))


def ends(t, p, hold=9.):
    """Straight-line and heading difference between the still start and still end, and distance travelled."""
    a, b = p[(t >= t[0]+4) & (t < t[0]+hold)], p[(t >= t[-1]-7) & (t < t[-1]-2)]
    if min(len(a), len(b)) < 10:
        raise ValueError('Recording is too short')
    d = b.mean(axis=0)-a.mean(axis=0)
    turn = np.degrees(np.arctan2(np.sin(d[2]), np.cos(d[2])))
    # Half-second steps keep laser jitter out of the travelled distance.
    step = p[::5, :2]
    return dict(gap_m=float(np.hypot(*d[:2])), heading_gap_deg=float(turn),
                travelled_m=float(np.linalg.norm(np.diff(step, axis=0), axis=1).sum()))


def parked(folder, pose):
    """Final pose on the map. SLAM stores its last pose before the robot stops, so add its last correction to the odometry."""
    x, y, a = np.loadtxt(folder/'map_to_odom.csv', delimiter=',', skiprows=1, ndmin=2)[-1, 1:]
    q = pose[-20:].mean(axis=0)
    return x+np.cos(a)*q[0]-np.sin(a)*q[1], y+np.sin(a)*q[0]+np.cos(a)*q[1], a+q[2]


def picture(out, folders, odom, file):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(folders), figsize=(7*len(folders), 7), sharex=True, sharey=True)
    for ax, (key, folder) in zip(axes, folders.items()):
        with np.load(folder/'map.npz') as m:
            grid, res, origin = m['grid'], float(m['resolution']), m['origin']
        shade = np.where(grid < 0, .8, 1-grid/100.)
        ax.imshow(shade, cmap='gray', vmin=0, vmax=1, origin='lower', interpolation='nearest',
                  extent=[origin[0], origin[0]+res*grid.shape[1], origin[1], origin[1]+res*grid.shape[0]])
        path = np.loadtxt(folder/'pose.csv', delimiter=',', skiprows=1, ndmin=2)
        ax.plot(path[:, 1], path[:, 2], color='#185FA5', lw=1.5)
        ax.plot(*path[0, 1:3], 'o', color='#3B6D11', label='Start')
        ax.plot(*parked(folder, odom[key])[:2], 's', color='#993C1D', label='End')
        ax.set(title=METHODS[key], xlabel='m', ylabel='m', aspect='equal')
        ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(file, dpi=110)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag', type=Path)
    p.add_argument('out', type=Path)
    p.add_argument('--speed', type=float, default=8.)
    p.add_argument('--max-turn', type=float, default=20., help='deg/s')
    args = p.parse_args()
    from field import offline
    offline()
    args.out.mkdir(parents=True)
    bag = args.bag.resolve()
    subprocess.run([sys.executable, '-B', 'compare_sessions.py', 'compare', args.out/'odometry', bag], cwd=HERE,
                   check=True, stdout=subprocess.DEVNULL)
    sid = bag.parent.name if bag.name == 'bag' else bag.name
    session = guide.read(args.out/'odometry/comparison.json')[sid]
    if 'excluded' in session:
        raise RuntimeError(session['excluded'])
    with np.load(args.out/'odometry'/sid/'inputs.npz') as f:
        stamps, t = f['stamps'], f['t']
    result, folders = dict(bag=str(bag), max_turn_deg_s=args.max_turn, hashes=session['hashes'], methods={}), {}
    with np.load(args.out/'odometry'/sid/'paths.npz') as paths:
        odom = {k: paths[k] for k in METHODS}
    for key, pose in odom.items():
        export(args.out/(key+'.csv'), stamps, pose)
        folders[key] = args.out/key
        with (args.out/(key+'.log')).open('x') as log:
            # One at a time: the replay refuses to run beside another node.
            how = ['map_spin.py', 'skip'] if args.max_turn else ['replay_slam.py']
            rate = ['--rate', str(args.max_turn)] if args.max_turn else []
            done = subprocess.run([sys.executable, '-B', *how, bag, args.out/(key+'.csv'), folders[key],
                                   '--config', CONFIG, '--speed', str(args.speed), *rate], cwd=HERE, stdout=log,
                                  stderr=subprocess.STDOUT)
        if done.returncode:
            raise RuntimeError(f'Map failed. See {args.out/(key+".log")}')
        info = guide.read(folders[key]/'diagnostics.json')
        result['methods'][key] = dict(odometry=ends(t, pose), occupied_cells=info['occupied'],
                                      free_cells=info['free'], slam_poses=info['slam_pose_count'])
    from metrics import map_scores
    result['overlap'] = map_scores(*folders.values())['overlap']
    picture(args.out, folders, odom, args.out/'maps.png')
    guide.write(args.out/'result.json', result)
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main()
