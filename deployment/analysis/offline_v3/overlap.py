"""How does one saved map sit on another? From the two drawings alone, with no starting guess. Reads only.

Slides and turns the second map over the first. Walls landing on walls count for a position. Walls landing on open floor
count against it, both ways round. Then it sharpens the best few. It is only sure when the maps share plenty of floor and nothing
else fits half as well. Maps that share just a doorway never are: on 28 December 2026 looser limits were sure of two false matches.
Then the best few are drawn, best first, for a person to choose from.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.optimize import least_squares
from scipy.signal import fftconvolve

FLOOR = .8      # m2 of open floor both maps must share to be a candidate
PLENTY = 3.     # m2 they must share to be sure
WALLS = 120     # wall cells of the second map that must fall where the first map has seen
AGREE = .60     # least share of those that must lie on a wall
LEAD = 2.        # the best must score this many times the best different position
APART = .30, 8. # m and degrees that make it a different position


def turn(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


class Drawing:
    def __init__(self, grid, res, origin):
        g = np.pad(np.asarray(grid), 4, constant_values=-1)
        self.res, self.o = float(res), np.array(origin[:2], float)-4*res
        wall, free = g >= 65, (g >= 0) & (g <= 25)
        self.cells = distance_transform_edt(~wall)
        self.wall, self.near = wall.astype(float), np.clip(1-self.cells/2.5, 0, 1)
        self.free = (free & (self.cells > 2.5)).astype(float)
        self.known = distance_transform_edt(g < 0) < 1.5
        self.W, self.F = self.points(wall), self.points(self.free > 0)

    def points(self, mask):
        j, i = np.nonzero(mask)
        return np.c_[i+.5, j+.5]*self.res+self.o

    def at(self, layer, p, outside=0):
        i = np.floor((p-self.o)/self.res).astype(int)
        ok = (i >= 0).all(axis=1) & (i[:, 0] < layer.shape[1]) & (i[:, 1] < layer.shape[0])
        out = np.full(len(p), outside, float)
        out[ok] = layer[i[ok, 1], i[ok, 0]]
        return out

    def far(self, p):
        """Metres to the nearest wall, between cells as well as on them."""
        q = np.clip((p-self.o)/self.res-.5, 0, np.array(self.cells.shape)[::-1]-1.001)
        i = q.astype(int)
        f, x, y, d = q-i, i[:, 0], i[:, 1], self.cells*self.res
        return ((d[y, x]*(1-f[:, 0])+d[y, x+1]*f[:, 0])*(1-f[:, 1])
                + (d[y+1, x]*(1-f[:, 0])+d[y+1, x+1]*f[:, 0])*f[:, 1])


def load(folder):
    folder = Path(folder)
    with np.load((folder/'node' if (folder/'node').is_dir() else folder)/'map.npz') as m:
        return Drawing(m['grid'], m['resolution'], m['origin'])


def slide(job):
    """Every position at one heading, by correlation."""
    a, b, deg = job
    R, r = turn(deg), a.res
    w, f = b.W @ R.T, b.F @ R.T
    both = np.r_[w, f]
    lo = np.floor(both.min(axis=0)/r).astype(int)-1
    n = np.floor(both.max(axis=0)/r).astype(int)-lo+2

    def draw(p):
        g = np.zeros(n[::-1])
        i = np.floor(p/r).astype(int)-lo
        g[i[:, 1], i[:, 0]] = 1
        return g[::-1, ::-1]
    A, B = draw(w), draw(f)
    s = fftconvolve(a.near, A)-fftconvolve(a.free, A)-fftconvolve(a.wall, B)
    s[fftconvolve(a.free, B)*r*r < FLOOR] = -1e9
    out = []
    for _ in range(6):
        j, i = np.unravel_index(s.argmax(), s.shape)
        if s[j, i] < -1e8:
            break
        out.append((float(s[j, i]), *(np.array([i, j])-(n-1)-lo)*r+a.o, float(deg)))
        s[max(0, j-6):j+7, max(0, i-6):i+7] = -1e9
    return out


def judge(a, b, v):
    """Score, and the evidence behind it, for the second map placed at x, y, degrees on the first."""
    R, t = turn(v[2]), np.array(v[:2])
    w = b.W @ R.T+t
    seen = a.at(a.known.astype(float), w) > 0
    on = seen & (a.far(w) < 1.5*a.res)
    back = (a.W-t) @ R
    across = int((a.at(a.free, w) > 0).sum()), int((b.at(b.free, back) > 0).sum())
    floor = float((a.at(a.free, b.F @ R.T+t) > 0).sum()*a.res**2)
    return dict(pose=[float(v[0]), float(v[1]), float((v[2]+180) % 360-180)], score=float(a.at(a.near, w).sum()+b.at(b.near, back).sum()-2*sum(across))/2,
                walls_compared=int(seen.sum()), walls_agree=float(on.sum()/max(1, seen.sum())), walls_across_floor=list(across),
                shared_floor_m2=round(floor, 2))


def sharpen(a, b, v):
    v = np.array([v[0], v[1], np.radians(v[2])], float)
    for reach in (.20, .12, .08, .08):
        R = turn(np.degrees(v[2]))
        near = a.far(b.W @ R.T+v[:2]) < reach
        if near.sum() < 40:
            break
        p = b.W[near]
        v = least_squares(lambda u: a.far(p @ turn(np.degrees(u[2])).T+u[:2]), v, loss='soft_l1', f_scale=.03, diff_step=1e-4).x
    return [v[0], v[1], np.degrees(v[2])]


def different(u, v):
    return np.hypot(u[0]-v[0], u[1]-v[1]) > APART[0] or abs((u[2]-v[2]+180) % 360-180) > APART[1]


def find(a, b, step=1.5, workers=6):
    if abs(a.res-b.res) > 1e-6:
        raise ValueError('The maps have different cell sizes')
    with ProcessPoolExecutor(workers) as pool:
        rough = sorted(sum(pool.map(slide, [(a, b, d) for d in np.arange(-180, 180, step)], chunksize=8), []), reverse=True)
    kept = []
    for _, *v in rough:
        if all(different(v, u) for u in kept):
            kept.append(v)
            if len(kept) == 12:
                break
    places = sorted((judge(a, b, sharpen(a, b, v)) for v in kept), key=lambda q: -q['score'])
    if not places:
        return dict(sure=False, why='The maps share too little open floor')
    best = places[0]
    others = []
    for q in places[1:]:
        if all(different(q['pose'], k['pose']) for k in [best, *others]):
            others.append(q)
    rival = others[0] if others else None
    lead = best['score']/max(1., rival['score']) if rival else 99.
    why = ('' if best['shared_floor_m2'] >= PLENTY and best['walls_compared'] >= WALLS and best['walls_agree'] >= AGREE and lead >= LEAD else
           'The maps share too little floor to be sure' if best['shared_floor_m2'] < PLENTY else
           'Too few shared walls' if best['walls_compared'] < WALLS else
           'The walls do not agree well enough' if best['walls_agree'] < AGREE else
           'Another position fits about as well')
    return dict(best, sure=not why, why=why, lead=round(lead, 2), rival=rival, choices=[best, *others[:2]])


def picture(a, b, choices, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, len(choices), figsize=(7*len(choices), 7), squeeze=False)
    for k, (x, q) in enumerate(zip(ax[0], choices), 1):
        R, t = turn(q['pose'][2]), np.array(q['pose'][:2])
        x.scatter(*a.F.T, s=4, c='#fbe3c0')
        x.scatter(*(b.F @ R.T+t).T, s=4, c='#cfe3f7', alpha=.5)
        x.scatter(*a.W.T, s=4, c='#C0392B', label='First map')
        x.scatter(*(b.W @ R.T+t).T, s=4, c='#185FA5', label='Second map')
        x.set_aspect('equal')
        x.set_title(f"Choice {k}: {100*q['walls_agree']:.0f}% of shared walls agree")
        x.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(path, dpi=70)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('first', type=Path)
    p.add_argument('second', type=Path)
    p.add_argument('--picture', type=Path)
    a = p.parse_args()
    first, second = load(a.first), load(a.second)
    found = find(first, second)
    if a.picture and found.get('choices'):
        picture(first, second, found['choices'], a.picture)
    print(json.dumps(found, indent=1))


if __name__ == '__main__':
    main()
