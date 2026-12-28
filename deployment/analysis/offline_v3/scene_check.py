"""Offline scene changes in a stationary trial, measured from the laser origin."""
import sys
import warnings
from pathlib import Path
import numpy as np
from field import offline, save
from metrics import read_laser


def longest(mask):
    boundaries = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    return int(np.max(boundaries[1::2] - boundaries[::2], initial=0))


def compare(a, b):
    valid = np.isfinite(a) & np.isfinite(b)
    changes = valid & (np.abs(a-b) >= .10)
    return dict(comparable=int(valid.sum()), changed=int(changes.sum()),
                contiguous_deg=longest(changes))


def scene(bag):
    stamps, origin, clouds, laser = read_laser(bag)
    t = (stamps-origin)*1e-9
    bins = np.full((len(t), 360), np.nan)
    for row, points in zip(bins, clouds):
        xy = points-laser
        angle = np.floor(np.degrees(np.arctan2(xy[:,1], xy[:,0]))).astype(int)
        np.fmin.at(row, (angle+180)%360, np.linalg.norm(xy,axis=1))
    def median(block):
        with warnings.catch_warnings():
            warnings.filterwarnings('ignore', 'All-NaN slice encountered')
            value = np.nanmedian(block, axis=0)
        value[np.isfinite(block).sum(axis=0) < len(block)*.6] = np.nan
        return value
    baseline = median(bins[(t>=0)&(t<5)])
    previous = None
    data = []
    for s in range(int(t[-1])):
        block = bins[(t>=s)&(t<s+1)]
        if len(block)<8:
            previous = None
            continue
        current = median(block)
        if previous is not None:
            item = dict(second=s)
            for key, sector in [('front',slice(120,240)),('all',slice(None))]:
                item[key] = compare(current[sector],previous[sector])
                item[key+'_vs_start'] = compare(current[sector],baseline[sector])
            data.append(item)
        previous = current
    out = dict(bag=str(bag),seconds=data)
    for key in ('front','front_vs_start','all','all_vs_start'):
        rows = [d[key] for d in data]
        out[key] = dict(n=len(rows),median_bins=float(np.median([v['comparable'] for v in rows])),
                        peak_contiguous_deg=max(v['contiguous_deg'] for v in rows),
                        flagged_seconds=[d['second'] for d in data if d[key]['contiguous_deg']>=5])
        print(key, len(out[key]['flagged_seconds']), str(out[key])[:140])
    return out


if __name__=='__main__':
    offline()
    save(Path(sys.argv[2]),scene(Path(sys.argv[1])))
