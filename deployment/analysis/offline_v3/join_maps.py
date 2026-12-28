"""Offline. Join a second drive onto a saved map, as a new map that can be continued. Neither original changes.

Loads the first map into the map builder, puts SparX at the known starting pose of the second drive, and replays that
drive's sweeps. The pose must come from a checked overlap between the two maps. This tool does not find it.
Domain 71 loopback only, eight times real speed. The report says how far the join moved the second drive's path.
"""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
import yaml

import replay_slam as rs

# The starting pose is good to about 2 cm, and the path comes from the second map after its own corrections. With the usual search of 25 cm and 20 deg each
# way, the first view, which sees little of the first map, was matched 20 deg wrong and bent the whole join.
TIGHT = dict(correlation_search_space_dimension=.06, coarse_search_angle_offset=.0175, coarse_angle_resolution=.00873,
             do_loop_closing=False)


def place(p, v):
    c, s = np.cos(v[2]), np.sin(v[2])
    return np.c_[p[:, :2] @ np.array([[c, s], [-s, c]])+v[:2], p[:, 2]+v[2]]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('first', type=Path, help='node folder of the map to join onto')
    p.add_argument('second', type=Path, help='live map folder of the drive to add')
    p.add_argument('bag', type=Path, help="the second drive's recording")
    p.add_argument('path', type=Path, help="the second drive's own map path, pose.csv from keep_graph.py, beside its map_to_odom.csv")
    p.add_argument('out', type=Path)
    p.add_argument('--pose', type=float, nargs=3, required=True, metavar=('X', 'Y', 'DEG'), help='second map origin on the first map')
    a = p.parse_args()
    from live_map import CONFIG, MAX_TURN, keep
    from slam_toolbox.srv import SerializePoseGraph
    a.out.mkdir(parents=True)
    at = np.array([*a.pose[:2], np.radians(a.pose[2])])
    rows = {int(r['stamp_ns']): r for r in csv.DictReader((a.second/'node/poses.csv').open())}
    reader = rs.rb.SequentialReader()
    reader.open(rs.rb.StorageOptions(uri=str(a.bag), storage_id='mcap'), rs.rb.ConverterOptions('', ''))
    reader.set_filter(rs.rb.StorageFilter(topics=['/scan']))
    dummy = a.out/'all.csv'
    with dummy.open('x') as f:
        f.write('stamp_ns,x,y,yaw\n')
        while reader.has_next():
            f.write(f"{rs.ns(rs.deserialize_message(reader.read_next()[1], rs.LaserScan).header.stamp)},0,0,0\n")
    scans, poses, mount, count = rs.inputs(a.bag, dummy)
    both = [(s, q[0], [float(rows[q[0]][k]) for k in ('x', 'y', 'yaw')]) for s, q in zip(scans, poses) if q[0] in rows]
    t, fused = np.array([b[1] for b in both]), np.array([b[2] for b in both])
    fused[:, 2] = np.unwrap(fused[:, 2])
    fix = np.loadtxt(a.path.with_name('map_to_odom.csv'), delimiter=',', skiprows=1)
    fix = fix[np.minimum(np.searchsorted(fix[:, 0], t), len(fix)-1), 1:]
    calm = np.abs(np.degrees(np.gradient(fused[:, 2], t/1e9))) < MAX_TURN
    c, d = np.cos(fix[:, 2]), np.sin(fix[:, 2])
    fused = np.c_[fix[:, 0]+c*fused[:, 0]-d*fused[:, 1], fix[:, 1]+d*fused[:, 0]+c*fused[:, 1], fused[:, 2]+fix[:, 2]]
    chosen = [b[0] for b, k in zip(both, calm) if k], [(int(n), *map(float, q)) for n, q, k in zip(t, fused, calm) if k], mount, count
    rs.inputs = lambda *_: chosen
    setup, run, out, report = rs.setup_config, rs.Replay.run, a.out/'node', dict(first=str(a.first), second=str(a.second), pose=a.pose)

    def with_map(path, folder, namespace):
        args = setup(path, folder, namespace)
        f = folder/'slam.yaml'
        d = yaml.safe_load(f.read_text())
        d['/**']['ros__parameters'].update(map_file_name=str(a.first/'map'), map_start_pose=[float(v) for v in at],
                                                **TIGHT)
        f.write_text(yaml.safe_dump(d))
        return args

    def run_and_store(self, *args):
        n = run(self, *args)
        c = self.node.create_client(SerializePoseGraph, 'slam_toolbox/serialize_map')
        self.spin(5, c.service_is_ready)
        f = c.call_async(SerializePoseGraph.Request(filename=str(out/'map')))
        self.spin(20, f.done)
        if f.result().result != 0 or not (out/'map.posegraph').stat().st_size:
            raise RuntimeError('Joined map not saved')
        own = {int(r[0]): r[1:] for r in ([float(x) if i else int(x) for i, x in enumerate(q)] for q in list(csv.reader(a.path.open()))[1:])}
        both = [(own[q[0]], q[1:]) for q in self.poses if q[0] in own]
        want, got = place(np.array([b[0] for b in both]), at), np.array([b[1] for b in both])
        d = 100*np.hypot(*(want-got)[:, :2].T)
        h = np.degrees(np.abs(np.angle(np.exp(1j*(want-got)[:, 2]))))
        report.update(compared=len(both), moved_cm_median_max=[float(np.median(d)), float(d.max())], turned_deg_median_max=[float(np.median(h)), float(h.max())])
        keep(self.grid, None, out, at)
        return n
    rs.setup_config, rs.Replay.run = with_map, run_and_store
    sys.argv = ['replay_slam.py', str(a.bag), str(dummy), str(out), '--config', str(CONFIG), '--speed', '8']
    rs.main()
    (a.out/'report.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
