"""Where is SparX on a saved map? One laser view against the map, with no starting guess. Reads only, moves nothing.

Tries every free spot and heading, then sharpens the best ones. It gives no answer when the view fits badly, or when
two different places fit about equally well. Good to about 6 cm on a 5 cm grid. The map builder then settles it.
"""
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.optimize import least_squares

NEAR = .06      # m. A beam this close to a wall on the map agrees with it
FIT = .60       # least share of beams that must agree
MARGIN = .08    # least lead over the best different place
APART = .30, 20.  # m and degrees that make it a different place


def points(scans, mount):
    """Median range per beam over still sweeps, as points in base_footprint."""
    r = np.array([s.ranges for s in scans], float)
    r[~np.isfinite(r) | (r < .15) | (r > 10)] = np.nan
    ok = np.isfinite(r).mean(axis=0) > .6
    d = np.nanmedian(np.where(ok, r, 0), axis=0)
    a = scans[0].angle_min+np.arange(r.shape[1])*scans[0].angle_increment
    q, t = mount.transform.rotation, mount.transform.translation
    R = np.array([[1-2*(q.y**2+q.z**2), 2*(q.x*q.y-q.z*q.w)], [2*(q.x*q.y+q.z*q.w), 1-2*(q.x**2+q.z**2)]])
    return (np.c_[d*np.cos(a), d*np.sin(a)][ok]) @ R.T+[t.x, t.y]


def move(p, v):
    c, s = np.cos(v[2]), np.sin(v[2])
    return p @ np.array([[c, s], [-s, c]])+v[:2]


class Finder:
    def __init__(self, grid, res, origin):
        pad = 20
        g = np.pad(np.asarray(grid), pad, constant_values=-1)
        self.res, self.o = res, np.array(origin[:2], float)-pad*res
        self.free = np.argwhere((g >= 0) & (g <= 25))[:, ::-1]
        self.dist = distance_transform_edt(g < 65)*res
        self.known = g >= 0

    def far(self, p):
        """Distance from each point to the nearest wall cell, between cells as well as on them."""
        q = np.clip((p-self.o)/self.res-.5, 0, np.array(self.dist.shape)[::-1]-1.001)
        i = q.astype(int)
        f, x, y = q-i, i[..., 0], i[..., 1]
        d = self.dist
        return ((d[y, x]*(1-f[..., 0])+d[y, x+1]*f[..., 0])*(1-f[..., 1])
                + (d[y+1, x]*(1-f[..., 0])+d[y+1, x+1]*f[..., 0])*f[..., 1])

    def find(self, p, step=4.):
        few = p[::max(1, len(p)//120)]
        spots = (self.free[(self.free % 2 == 0).all(axis=1)]+.5)*self.res+self.o
        rough = []
        for a in np.radians(np.arange(-180, 180, step)):
            turned = move(few, (0, 0, a))
            for k in range(0, len(spots), 2000):
                s = spots[k:k+2000]
                cost = np.minimum(self.far(turned[None]+s[:, None]), .3).mean(axis=1)
                j = np.argsort(cost)[:8]
                rough += [(cost[i], *s[i], a) for i in j]
        rough.sort()
        places = []
        # Different places only, or near-copies of the best one would hide a rival.
        kept = []
        for _, *v in rough:
            if all(np.hypot(v[0]-u[0], v[1]-u[1]) > .15 or abs(np.angle(np.exp(1j*(v[2]-u[2])))) > .2 for u in kept):
                kept.append(v)
                if len(kept) == 40:
                    break
        for v in kept:
            v = least_squares(lambda u: np.minimum(self.far(move(p, u)), .3), v, loss='soft_l1', f_scale=.05,
                              x_scale=[1, 1, .5], diff_step=1e-4).x
            fit = float((self.far(move(p, v)) < NEAR).mean())
            places.append((fit, v))
        places.sort(key=lambda q: -q[0])
        best, v = places[0]
        other = max((f for f, u in places if np.hypot(*(u-v)[:2]) > APART[0]
                     or abs((np.degrees(u[2]-v[2])+180) % 360-180) > APART[1]), default=0.)
        return dict(pose=[float(v[0]), float(v[1]), float((v[2]+np.pi) % (2*np.pi)-np.pi)], fit=best, next_best=other,
                    sure=bool(len(p) > 100 and best >= FIT and best-other >= MARGIN))


def load(folder):
    with np.load(folder/'map.npz') as m:
        return Finder(m['grid'], float(m['resolution']), m['origin'])
