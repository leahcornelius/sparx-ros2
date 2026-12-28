"""Evaluate recorded trajectories and occupancy maps. Reads files only, no ROS graph."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import convolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def transform(xy, pose, inverse=False):
    """SE(2) transform of row vectors, including inverse for common-anchor scoring."""
    c, s = np.cos(pose[2]), np.sin(pose[2])
    rot = np.array([[c, -s], [s, c]])
    if inverse:
        return (xy - pose[:2]) @ rot
    return xy @ rot.T + pose[:2]


def read_csv(path):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'No poses in {path}')
    t = np.array([int(row['stamp_ns']) for row in rows], dtype=np.int64)
    pose = np.array([[float(row[key]) for key in ('x', 'y', 'yaw' if 'yaw' in row else 'yaw_rad')]
                     for row in rows])
    if not np.isfinite(pose).all() or (np.diff(t) <= 0).any():
        raise ValueError(f'Invalid pose data or non-monotonic timestamps in {path}')
    pose[:, 2] = np.unwrap(pose[:, 2])
    return t, pose


def sample_track(stamps, pose, query, held_out):
    """Return NaNs for unsupported queries, never extrapolate or bridge long gaps."""
    right = np.searchsorted(stamps, query)
    valid = right < len(stamps)
    right = right.clip(max=len(stamps) - 1)
    result = np.full((len(query), 3), np.nan)
    exact = stamps[right] == query
    if not held_out:
        result[exact] = pose[right[exact]]
    else:
        if exact.any():
            raise ValueError('Held-out timestamp present in pose track')
        left = (right - 1).clip(min=0)
        dt = stamps[right] - stamps[left]
        valid &= (right > 0) & (dt <= 300_000_000)
        f = ((query[valid] - stamps[left[valid]]) / dt[valid])[:, None]
        result[valid] = (1 - f) * pose[left[valid]] + f * pose[right[valid]]
    return result


def read_laser(bag):
    # Reuse the pinned MCAP reader and static TF chain without rclpy.init().
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from compare_gemini_rf2o import IMU, read_bag, stamp_ns, Time
    records, tf = read_bag(bag)
    scans = [s for _, s in records['/scan']]
    frames = {s.header.frame_id for s in scans}
    if len(frames) != 1 or not records[IMU]:
        raise ValueError('Need one laser frame and an IMU time origin')
    mount = tf.lookup_transform('base_footprint', frames.pop(), Time()).transform
    p, q = mount.translation, mount.rotation
    rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    times = np.array([stamp_ns(s.header) for s in scans], dtype=np.int64)
    if (np.diff(times) <= 0).any():
        raise ValueError('Non-monotonic scan time')
    clouds = []
    for scan in scans:
        r = np.asarray(scan.ranges, dtype=float)
        ok = np.isfinite(r) & (r >= scan.range_min) & (r < scan.range_max)
        a = scan.angle_min + np.flatnonzero(ok) * scan.angle_increment
        xy = r[ok, None] * np.column_stack([np.cos(a), np.sin(a)])
        clouds.append(xy @ rot[:2, :2].T + [p.x, p.y])
    return times, stamp_ns(records[IMU][0][1].header), clouds, np.array([p.x, p.y])


def relative_endpoints(cloud, pose, anchor):
    return transform(transform(cloud, pose), anchor, inverse=True)


def distance_summary(distances):
    distances = np.concatenate(distances)
    return dict(points=len(distances),
                p50_mm=float(np.median(distances) * 1000),
                p90_mm=float(np.percentile(distances, 90) * 1000),
                within_50mm=float(np.mean(distances <= 0.05)),
                rms_capped_100mm=float(np.sqrt(np.mean(np.minimum(distances, .1)**2)) * 1000))


def score_windows(t, stamps, clouds, pose, ref_start, windows):
    # Pick by time alone, then freeze. Do not fit any scan poses or map alignment.
    anchor = np.flatnonzero((t >= ref_start) & (t < ref_start + 1))
    if not len(anchor):
        raise ValueError(f'No usable reference scan near {ref_start} s')
    i = anchor[0]
    tree = cKDTree(clouds[i])
    result = dict(anchor_stamp_ns=int(stamps[i]), anchor_s=float(t[i]),
                  anchor_points=len(clouds[i]), windows={})
    for label, start, stop in windows:
        idx = np.flatnonzero((t >= start) & (t < stop))
        if not len(idx) or idx[0] <= i:
            raise ValueError(f'Missing or overlapping evaluation window {label}')
        distances = [tree.query(relative_endpoints(clouds[j], pose[j], pose[i]))[0] for j in idx]
        result['windows'][label] = dict(start_s=start, stop_s=stop, scans=len(idx),
                                        **distance_summary(distances))
    return result


def anchor_sensitivity(t, stamps, clouds, pose, w1, w2):
    # Freeze five references chosen only by time. Keep environmental changes visible.
    anchors = np.flatnonzero((t >= w1[0]) & (t < w1[1]))
    anchors = anchors[np.unique(np.linspace(0, len(anchors) - 1, 5).round().astype(int))]
    probes = np.flatnonzero((t >= w2[0]) & (t < w2[1]))
    records = []
    for i in anchors:
        tree = cKDTree(clouds[i])
        distances = [tree.query(relative_endpoints(clouds[j], pose[j], pose[i]))[0]
                     for j in probes]
        records.append(dict(anchor_stamp_ns=int(stamps[i]), anchor_s=float(t[i]),
                            **distance_summary(distances)))
    mm = [r['p50_mm'] for r in records]
    return dict(median_p50_mm=float(np.median(mm)), min_p50_mm=min(mm), max_p50_mm=max(mm),
                references=records)


def pose_summary(t, pose, w1, w2):
    def mean_pose(w):
        mask = (t >= w[0]) & (t < w[1])
        if not mask.any():
            raise ValueError('No common support in pose window')
        return np.mean(pose[mask], axis=0)

    delta = mean_pose(w2) - mean_pose(w1)
    path = np.sum(np.linalg.norm(np.diff(pose[:, :2], axis=0), axis=1))
    return dict(path_m=float(path), net_m=float(np.linalg.norm(pose[-1, :2] - pose[0, :2])),
                net_deg=float(np.rad2deg(pose[-1, 2] - pose[0, 2])),
                shift_windows_s=[w1, w2], shift_m=float(np.linalg.norm(delta[:2])),
                shift_deg=float(np.rad2deg(delta[2])))


def scan_scores(bag, tracks, every):
    stamps, origin, clouds, _ = read_laser(bag)
    if every < 0 or every == 1:
        raise ValueError('Use zero or a holdout period of at least two')
    idx = np.arange(every - 1, len(stamps), every) if every else np.arange(len(stamps))
    stamps = stamps[idx]
    valid = np.array([len(clouds[i]) >= 30 for i in idx])
    poses = {}
    for path in tracks:
        if path.stem in poses:
            raise ValueError('Track filename stems must be unique')
        poses[path.stem] = sample_track(*read_csv(path), stamps, every > 0)
        valid &= np.isfinite(poses[path.stem]).all(axis=1)
    clouds = [clouds[i] for i in idx[valid]]
    stamps = stamps[valid]
    t = (stamps - origin) / 1e9
    if len(t) < 10 or t[-1] < 12:
        raise ValueError('Need at least ten common poses spanning 12 s')
    windows = [('all_after_3s', 3, float(t[-1] + 1e-6))]
    if bag.name == 'gemini-known-angle-20261220-135332':
        windows.extend([('initial', 10, 16), ('turn_interval', 16, 96), ('settled_1', 33, 39),
                        ('settled_2', 53, 60), ('settled_3', 76, 83)])
        w1, w2 = (96, 108), (155, 165)
    elif bag.name == 'smoke-20261221-101259':
        w1, w2 = (3, 7), (32, 37)
    else:
        w1, w2 = (3, 7), (float(t[-1] - 5), float(t[-1] + 1e-6))
    windows.extend([('window_a', *w1), ('window_b', *w2)])
    result = dict(bag=str(bag), tracks=[str(p) for p in tracks],
                  held_out_every=every, selected=len(idx), usable=len(t),
                  first_s=float(t[0]), last_s=float(t[-1]), scores={})
    for name, trajectory in poses.items():
        pose = trajectory[valid]
        result['scores'][name] = dict(
            trajectory=pose_summary(t, pose, w1, w2),
            from_early=score_windows(t, stamps, clouds, pose, 1, windows),
            window_pair=anchor_sensitivity(t, stamps, clouds, pose, w1, w2))
    result['identity_control'] = anchor_sensitivity(
        t, stamps, clouds, np.zeros((len(t), 3)), w1, w2)
    return result


def raster_scan(shape, origin, endpoints):
    """One hit or one free observation per cell per scan. Hits take precedence."""
    import cv2
    observed = np.zeros(shape, dtype=np.uint8)
    rays = np.empty((len(endpoints), 2, 2), dtype=np.int32)
    rays[:, 0] = origin
    rays[:, 1] = endpoints
    cv2.polylines(observed, rays, False, 1, lineType=cv2.LINE_8)
    observed[endpoints[:, 1], endpoints[:, 0]] = 2
    return observed


def predict_cells(hits, seen, test_hits, test_seen):
    """Use Laplace smoothing. An unvisited cell has a neutral 0.5 hit frequency."""
    p = (hits + 1.) / (seen + 2.)
    test_free = test_seen - test_hits
    if not test_hits.sum() or not test_free.sum():
        raise ValueError('Need test rays with both hits and free space')
    hit_error = np.average((1 - p)**2, weights=test_hits)
    free_error = np.average(p**2, weights=test_free)
    return dict(test_hits=int(test_hits.sum()), test_free=int(test_free.sum()),
                hit_coverage=float(np.average(seen > 0, weights=test_hits)),
                free_coverage=float(np.average(seen > 0, weights=test_free)),
                hit_mse=float(hit_error), free_mse=float(free_error),
                balanced_mse=float((hit_error + free_error) / 2))


def occupancy_diagnostic(world_scans, test, first_half, resolution=.05):
    # world_scans contain the laser origin followed by its valid measured hits.
    bounds = np.concatenate(world_scans) / resolution
    low = np.floor(bounds.min(axis=0)).astype(int)
    high = np.ceil(bounds.max(axis=0)).astype(int) + 1
    shape = tuple((high - low)[::-1])
    if np.prod(shape) > 5_000_000:
        raise ValueError('Unreasonable occupancy extent')
    phases = []
    for offset in ((0., 0.), (.5, 0.), (0., .5), (.5, .5)):
        # Accumulate first/second half and train/test in disjoint layers.
        hits = np.zeros((2, 2, *shape), dtype=np.int32)
        seen = np.zeros_like(hits)
        for cloud, is_test, early in zip(world_scans, test, first_half, strict=True):
            points = np.floor(cloud / resolution + offset).astype(int) - low
            obs = raster_scan(shape, points[0], points[1:])
            k = int(not early), int(is_test)
            seen[k] += obs > 0
            hits[k] += obs == 2
        phases.append(dict(
            offset_cells=offset,
            interleaved=predict_cells(hits[:, 0].sum(axis=0), seen[:, 0].sum(axis=0),
                                      hits[:, 1].sum(axis=0), seen[:, 1].sum(axis=0)),
            forward=predict_cells(hits[0, 0], seen[0, 0], hits[1, 1], seen[1, 1])))
    return dict(resolution_m=resolution, phases=phases, **{
        name: float(np.mean([item[name]['balanced_mse'] for item in phases]))
        for name in ('interleaved', 'forward')})


def held_maps(bag, tracks, every):
    if every < 2:
        raise ValueError('Need an actual holdout period')
    stamps, _, clouds, laser_xy = read_laser(bag)
    test = (np.arange(len(stamps)) + 1) % every == 0
    good = np.array([len(c) >= 30 for c in clouds])
    poses = {}
    for path in tracks:
        if path.stem in poses:
            raise ValueError('Track filename stems must be unique')
        t, p = read_csv(path)
        poses[path.stem] = sample_track(t, p, stamps, False)
        poses[path.stem][test] = sample_track(t, p, stamps[test], True)
        good &= np.isfinite(poses[path.stem]).all(axis=1)
    early = stamps - stamps[0] < (stamps[-1] - stamps[0]) // 2
    mask, first = test[good], early[good]
    result = dict(bag=str(bag), tracks=[str(p) for p in tracks], held_out_every=every,
                  train=int((~mask).sum()), test=int(mask.sum()),
                  forward_train=int((first & ~mask).sum()), forward_test=int((~first & mask).sum()),
                  scores={})
    for name, pose in poses.items():
        anchor = pose[np.flatnonzero(good & ~test)[0]]
        world = [relative_endpoints(np.vstack([laser_xy, clouds[i]]), pose[i], anchor)
                 for i in np.flatnonzero(good)]
        result['scores'][name] = occupancy_diagnostic(world, mask, first)
    return result


class Occupancy:
    """Transform map cells through the recorded map pose of the same initial base."""
    def __init__(self, grid, resolution, origin, anchor):
        self.grid, self.res, self.origin, self.anchor = grid, float(resolution), origin, anchor
        if (grid.ndim != 2 or not grid.size or not np.isin(grid, [-1, 0, 100]).all()
                or np.shape(origin) != (3,) or np.shape(anchor) != (3,)
                or not np.isfinite([*origin, *anchor, self.res]).all() or self.res <= 0):
            raise ValueError('Expected binary OccupancyGrid with -1 unknown and finite poses')

    def world(self, cell_xy):
        return transform(transform(cell_xy * self.res, self.origin), self.anchor, inverse=True)

    def sample(self, xy):
        local = transform(transform(xy, self.anchor), self.origin, inverse=True)
        x, y = np.floor(local / self.res).astype(int).T
        h, w = self.grid.shape
        inside = (0 <= x) & (x < w) & (0 <= y) & (y < h)
        values = np.full(len(x), -1, dtype=np.int8)
        values[inside] = self.grid[y[inside], x[inside]]
        return values

    def corners(self):
        h, w = self.grid.shape
        return self.world(np.array([[0, 0], [0, h], [w, h], [w, 0]]))

    def occupied(self):
        return self.world(np.argwhere(self.grid == 100)[:, ::-1] + .5)

    def summary(self):
        occ = self.grid == 100
        padded = np.pad(occ, 1)
        edges = sum(np.count_nonzero(np.diff(padded, axis=i)) for i in range(2))
        neighbors = convolve(occ.astype(int), np.ones((3, 3)), mode='constant') - occ
        return dict(shape=list(occ.shape), resolution_m=self.res, origin=self.origin.tolist(),
                    anchor_pose=self.anchor.tolist(), known_m2=float((self.grid >= 0).sum() * self.res**2),
                    occupied_m2=float(occ.sum() * self.res**2), occupied_cells=int(occ.sum()),
                    isolated_fraction=float(np.mean(neighbors[occ] == 0)) if occ.any() else None,
                    solid_core_fraction=float(np.mean(neighbors[occ] == 8)) if occ.any() else None,
                    width_proxy_mm=float(2000 * self.res * occ.sum() / edges) if edges else None)


def overlap(a, b):
    """Supersample occupancy on a common, world-aligned lattice, outside = unknown."""
    corners = np.vstack([a.corners(), b.corners()])
    step = min(a.res, b.res) / 5
    lo = np.floor(corners.min(axis=0) / step).astype(int)
    hi = np.ceil(corners.max(axis=0) / step).astype(int)
    if np.prod(hi - lo) > 50_000_000:
        raise ValueError('Unreasonable common extent for this room-scale comparison')
    counts = np.zeros(6, dtype=np.int64)
    x = (np.arange(lo[0], hi[0]) + .5) * step
    for start in range(lo[1], hi[1], 64):
        y = (np.arange(start, min(start + 64, hi[1])) + .5) * step
        xy = np.column_stack([v.ravel() for v in np.meshgrid(x, y)])
        first, second = a.sample(xy), b.sample(xy)
        known = (first >= 0) & (second >= 0)
        union = (first == 100) | (second == 100)
        counts += [known.sum(), ((first >= 0) | (second >= 0)).sum(),
                   ((first == 100) & (second == 100)).sum(), union.sum(),
                   (known & union).sum(), (known & (first != second)).sum()]
    both, either, hits, union, supported, conflict = counts
    def ratio(n, d):
        return float(n / d) if d else None

    result = dict(lattice_m=step, common_known_m2=float(both * step**2),
                  known_iou=ratio(both, either), occupied_iou=ratio(hits, union),
                  occupied_iou_common_known=ratio(hits, supported),
                  conflict_in_common_known=ratio(conflict, both))
    left, right = a.occupied(), b.occupied()
    if len(left) and len(right):
        d = cKDTree(left).query(right)[0]
        e = cKDTree(right).query(left)[0]
        result.update(chamfer_mm=float(500 * (d.mean() + e.mean())),
                      worst_direction_p95_mm=float(1000 * max(np.percentile(v, 95) for v in [d, e])))
    return result


def map_scores(left, right):
    result = {}
    times = []
    grids = []
    for label, folder in [('reference', left), ('comparison', right)]:
        t, pose = read_csv(folder / 'pose.csv')
        times.append(t)
        with np.load(folder / 'map.npz', allow_pickle=False) as data:
            grid = Occupancy(data['grid'], data['resolution'], data['origin'], pose[0])
        result[label] = dict(folder=str(folder), first_pose_ns=int(t[0]), poses=len(t),
                             **grid.summary())
        grids.append(grid)
    if times[0][0] != times[1][0]:
        raise ValueError('No shared first SLAM pose timestamp, cannot anchor maps safely')
    result['common_pose_count'] = int(len(np.intersect1d(*times)))
    result['overlap'] = overlap(*grids)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    laser = sub.add_parser('scans')
    held = sub.add_parser('held-maps')
    for command in (laser, held):
        command.add_argument('bag', type=Path)
        command.add_argument('tracks', nargs='+', type=Path)
        command.add_argument('--held-out-every', type=int, default=0)
    maps = sub.add_parser('maps')
    maps.add_argument('reference', type=Path)
    maps.add_argument('comparison', type=Path)
    for command in (laser, held, maps):
        command.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.mode == 'scans':
        report = scan_scores(args.bag, args.tracks, args.held_out_every)
    elif args.mode == 'held-maps':
        report = held_maps(args.bag, args.tracks, args.held_out_every)
    else:
        report = map_scores(args.reference, args.comparison)
    content = json.dumps(report, indent=2, allow_nan=False)
    with args.output.open('x') as f:
        f.write(content + '\n')
    print(args.output)


if __name__ == '__main__':
    main()

