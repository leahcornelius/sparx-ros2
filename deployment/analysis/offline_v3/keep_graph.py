"""Offline. Rebuild a live map that was saved without the file needed to continue it, from its recording.

Uses the fused path and the sweeps the live run used. Writes a new folder. Domain 71 loopback only, eight times real speed.
Also checks the parked start and end views against each other, as loop_check.py does.
"""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

import replay_slam as rs


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag', type=Path)
    p.add_argument('live', type=Path, help='The live map folder, with node/poses.csv')
    p.add_argument('out', type=Path)
    p.add_argument('--hide', type=float, nargs=4, metavar=('X0', 'Y0', 'X1', 'Y1'), help='ignore laser hits in this box on the '
                   'map, such as a door that was closed. Needs --fix')
    p.add_argument('--fix', type=Path, help='map_to_odom.csv from an earlier rebuild of the same drive')
    a = p.parse_args()
    if bool(a.hide) != bool(a.fix):
        p.error('--hide and --fix go together')
    from live_map import MAX_TURN, keep
    from locate import points
    from loop_check import match
    from slam_toolbox.srv import SerializePoseGraph
    a.out.mkdir(parents=True)
    rows = {int(r['stamp_ns']): r for r in csv.DictReader((a.live/'node/poses.csv').open())}
    # inputs() wants a pose for every sweep, so give it a dummy path, then keep the sweeps that have a real one.
    reader = rs.rb.SequentialReader()
    reader.open(rs.rb.StorageOptions(uri=str(a.bag), storage_id='mcap'), rs.rb.ConverterOptions('', ''))
    reader.set_filter(rs.rb.StorageFilter(topics=['/scan']))
    dummy = a.out/'all.csv'
    with dummy.open('x') as f:
        f.write('stamp_ns,x,y,yaw\n')
        while reader.has_next():
            f.write(f"{rs.ns(rs.deserialize_message(reader.read_next()[1], rs.LaserScan).header.stamp)},0,0,0\n")
    scans, poses, mount, count = rs.inputs(a.bag, dummy)
    both = [(s, rows[q[0]]) for s, q in zip(scans, poses) if q[0] in rows]
    scans = [s for s, _ in both]
    path = {k: np.array([[float(r[n]) for n in names] for _, r in both]) for k, names in
            (('fused', ('x', 'y', 'yaw')), ('laser_only', ('rf_x', 'rf_y', 'rf_yaw')))}
    t = np.array([int(r['stamp_ns']) for _, r in both])
    s = (t-t[0])/1e9
    first, last = np.where((s >= 2) & (s < 7))[0], np.where((s >= s[-1]-6) & (s < s[-1]-1))[0]
    A = points([scans[i] for i in first], mount)
    score, v, mm = match(A, points([scans[i] for i in last], mount))
    report = dict(true=dict(x_cm=100*v[0], y_cm=100*v[1], heading_deg=np.degrees(v[2]), matched=score, fit_mm=mm))

    def error(q):
        b, e = q[first].mean(axis=0), q[last].mean(axis=0)
        c, d = np.cos(b[2]), np.sin(b[2])
        g = np.array([[c, d], [-d, c]]) @ (e[:2]-b[:2])
        return dict(cm=100*np.hypot(*(g-v[:2])), deg=(np.degrees(e[2]-b[2]-v[2])+180) % 360-180)
    report.update({k: error(np.c_[q[:, :2], np.unwrap(q[:, 2])]) for k, q in path.items()})
    fused = path['fused'].copy()
    fused[:, 2] = np.unwrap(fused[:, 2])
    calm = np.abs(np.degrees(np.gradient(fused[:, 2], t/1e9))) < MAX_TURN
    if a.hide:
        fix = np.loadtxt(a.fix, delimiter=',', skiprows=1)
        q, m, hidden = mount.transform.rotation, mount.transform.translation, 0
        turn = np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
        for i, scan in enumerate(scans):
            r = np.array(scan.ranges, float)
            b = scan.angle_min+np.arange(len(r))*scan.angle_increment+turn
            d = np.where(np.isfinite(r), r, 0)
            x, y = d*np.cos(b)+m.x, d*np.sin(b)+m.y
            for px, py, h in (fused[i], fix[min(np.searchsorted(fix[:, 0], t[i]), len(fix)-1), 1:]):
                x, y = px+np.cos(h)*x-np.sin(h)*y, py+np.sin(h)*x+np.cos(h)*y
            k = (d > 0) & (x > a.hide[0]) & (x < a.hide[2]) & (y > a.hide[1]) & (y < a.hide[3])
            r[k] = np.inf
            hidden += int(k.sum())
            scan.ranges = [float(v) for v in r]
        report['hidden'] = dict(box=a.hide, hits=hidden, share=hidden/sum(len(v.ranges) for v in scans))
    out = a.out/'node'
    chosen = [x for x, k in zip(scans, calm) if k], [(int(n), *map(float, q)) for n, q, k in zip(t, fused, calm) if k], mount, count
    rs.inputs = lambda *_: chosen
    run = rs.Replay.run

    def run_and_store(self, *args):
        n = run(self, *args)
        c = self.node.create_client(SerializePoseGraph, 'slam_toolbox/serialize_map')
        self.spin(5, c.service_is_ready)
        f = c.call_async(SerializePoseGraph.Request(filename=str(out/'map')))
        self.spin(15, f.done)
        if f.result().result != 0 or not (out/'map.posegraph').stat().st_size:
            raise RuntimeError('Graph not saved')
        x, y, th = self.transforms[-1][1:]
        q = fused[last].mean(axis=0)
        end = [x+np.cos(th)*q[0]-np.sin(th)*q[1], y+np.sin(th)*q[0]+np.cos(th)*q[1], np.degrees(th+q[2])]
        b = fused[first].mean(axis=0)
        report['map'] = dict(end=end, cm=100*np.hypot(end[0]-b[0]-v[0], end[1]-b[1]-v[1]),
                             deg=(end[2]-np.degrees(b[2]+v[2])+180) % 360-180)
        keep(self.grid, end, out)
        return n
    rs.Replay.run = run_and_store
    from live_map import CONFIG
    sys.argv = ['replay_slam.py', str(a.bag), str(dummy), str(out), '--config', str(CONFIG), '--speed', '8']
    rs.main()
    with np.load(a.live/'node/map.npz') as m, np.load(out/'map.npz') as n:
        report['live_wall_cells'], report['wall_cells'] = int((m['grid'] >= 65).sum()), int((n['grid'] >= 65).sum())
    end = json.loads((a.live/'node/map.json').read_text())['end_on_map_m_deg']
    b = fused[first].mean(axis=0)
    report['live_map'] = dict(cm=100*np.hypot(end[0]-b[0]-v[0], end[1]-b[1]-v[1]), deg=(end[2]-np.degrees(b[2]+v[2])+180) % 360-180)
    (a.out/'report.json').write_text(json.dumps(report, indent=1, default=float))
    print(json.dumps(json.loads(json.dumps(report, default=float), parse_float=lambda x: round(float(x), 2)), indent=1))


if __name__ == '__main__':
    main()
