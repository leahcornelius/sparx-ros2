"""Synthetic tests for the offline SparX geometry and support rules."""
import csv
import numpy as np
import pytest
from metrics import (Occupancy, anchor_sensitivity, map_scores, overlap, read_csv,
                     relative_endpoints, sample_track, score_windows, transform)


def test_pose_wrap_and_integer_timing(tmp_path):
    p = tmp_path / 'pose.csv'
    start = 1_797_000_000_000_000_000
    with p.open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['stamp_ns', 'x', 'y', 'yaw_rad'])
        writer.writerow([start, 0, 0, np.deg2rad(179)])
        writer.writerow([start + 200_000_000, .04, 0, np.deg2rad(-179)])
    t, pose = read_csv(p)
    query = np.array([start - 1, start + 100_000_000, t[-1] + 1])
    result = sample_track(t, pose, query, True)
    assert np.isnan(result[[0, 2]]).all()
    assert np.allclose(result[1], [.02, 0, np.pi])
    assert np.isnan(sample_track(t, pose, query, False)).all()
    with pytest.raises(ValueError, match='Held-out'):
        sample_track(t, pose, t, True)
    assert np.isnan(sample_track(t + [0, 110_000_000], pose, query, True)).all()


def test_cross_scan_common_frame():
    world = np.array([[1, 2], [3, 2], [-1, -2]], dtype=float)
    anchor = np.array([.5, .3, .7])
    pose = np.array([-.5, 1.1, np.pi / 2])
    a, b = [transform(world, p, inverse=True) for p in [anchor, pose]]
    assert np.allclose(relative_endpoints(b, pose, anchor), a)
    t = np.array([1., 2., 3.])
    args = t, (t * 1e9).astype(int), [a, a, b]
    perfect = score_windows(*args, [anchor, anchor, pose], 1, [('later', 3, 4)])
    assert perfect['windows']['later']['p90_mm'] < 1e-9
    offset = anchor_sensitivity(*args, [anchor, anchor, pose + [.08, 0, 0]], (1, 3), (3, 4))
    assert offset['median_p50_mm'] == pytest.approx(80)
    assert offset['references'][0]['within_50mm'] == 0
    with pytest.raises(ValueError, match='overlap'):
        score_windows(*args, [anchor, anchor, pose], 1, [('bad', 1, 2)])


def occ(grid, origin=(0, 0, 0), anchor=(0, 0, 0)):
    return Occupancy(np.array(grid), .1, np.array(origin), np.array(anchor))


def test_map_alignment_unknown_and_width():
    a = occ([[0, 100, 0], [0, 100, 0]])
    padded = occ([[-1, 0, 100, 0], [-1, 0, 100, 0]], (-.1, 0, 0))
    rotated = occ(a.grid, (1, 0, np.pi / 2), (1, 0, np.pi / 2))
    for duplicate in [a, padded, rotated]:
        stats = overlap(a, duplicate)
        assert stats['occupied_iou'] == stats['known_iou'] == 1.
        assert stats['chamfer_mm'] == pytest.approx(0)
        assert stats['conflict_in_common_known'] == 0
    shifted = occ(a.grid, (.1, 0, 0))
    assert overlap(a, shifted)['occupied_iou'] == 0
    assert overlap(a, shifted)['chamfer_mm'] == pytest.approx(100)
    partial = overlap(a, occ([[-1, 100, 0], [-1, -1, 0]]))
    assert partial['occupied_iou_common_known'] == 1
    assert partial['occupied_iou'] == .5
    assert partial['known_iou'] == .5
    assert overlap(a, occ([[-1]]))['occupied_iou_common_known'] is None
    assert occ([[100] * 3] * 3).summary()['width_proxy_mm'] > a.summary()['width_proxy_mm']
    with pytest.raises(ValueError):
        occ([[50]])


def test_map_timestamp_guard(tmp_path):
    for i in (1, 2):
        d = tmp_path / str(i)
        d.mkdir()
        (d / 'pose.csv').write_text(f'stamp_ns,x,y,yaw\n{i},0,0,0\n')
        np.savez(d / 'map.npz', grid=[[100, 0]], resolution=.1, origin=[0., 0., 0.])
    with pytest.raises(ValueError, match='anchor'):
        map_scores(tmp_path / '1', tmp_path / '2')

