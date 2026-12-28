"""Compare nominal scan stamps with the midpoint hypothesis, without changing bags."""
from pathlib import Path
import argparse
import numpy as np
from experiment import read_bag, stamp_ns, IMU, save


def measure(folder, bag):
    a = np.load(folder / 'tracks/inputs.npz')
    u, t, z, yaw = a['u'], a['t'], a['gyro'][:,2], a['pose'][:,2]
    records, _ = read_bag(bag)
    scans = {stamp_ns(m.header): m for _, m in records['/scan']}
    start = stamp_ns(records[IMU][0][1].header)
    duration = np.array([(len(scans[s].ranges)-1)*scans[s].time_increment for s in a['stamps']])
    np.testing.assert_allclose((a['stamps']-start)*1e-9, t)
    rate = z - z[u<=5].mean()
    heading = np.r_[0., np.cumsum(np.diff(u)*(rate[:-1]+rate[1:])/2)]
    def changes(query):
        return np.diff(np.interp(query,u,heading))
    sel = (np.abs(changes(t)/np.diff(t)) > np.deg2rad(5))
    sel &= (t[1:] < u[-1]-.15) & (t[:-1] > .15)
    result = dict(median_scan_ms=np.median(duration)*1000, n=int(sel.sum()))
    for label, query in [('start',t), ('center',t+duration/2), ('end',t+duration)]:
        mismatch = np.degrees((changes(query)-np.diff(yaw))[sel])
        result[label] = float(np.sqrt(np.mean(mismatch**2)))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bags', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    save(args.out/'timing.json', {k:measure(args.out/k,next(args.bags.glob('*-'+k)))
                                  for k in ['135332','130525']})
