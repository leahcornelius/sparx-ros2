import numpy as np
import pytest

import join
import overlap


def room(w=90, h=70, seed=3):
    """A made-up room with uneven furniture, on 5 cm cells."""
    g = np.full((h, w), -1, np.int8)
    g[5:h-5, 5:w-5] = 0
    g[5:h-5, [5, w-6]] = 100
    g[[5, h-6], 5:w-5] = 100
    r = np.random.default_rng(seed)
    for _ in range(7):
        x, y, a, b = r.integers(10, w-22), r.integers(10, h-18), *r.integers(3, 11, 2)
        g[y:y+b, x:x+a] = 100
    return g


def moved(d, pose):
    """The same drawing seen from a different start, as drawn cells."""
    R, t = overlap.turn(pose[2]), np.array(pose[:2])
    lo = ((np.r_[d.W, d.F]-t) @ R).min(axis=0)-.2
    shape = (((np.r_[d.W, d.F]-t) @ R).max(axis=0)-lo+.4)/.05
    j, i = np.mgrid[:int(shape[1]), :int(shape[0])]
    p = np.c_[i.ravel()+.5, j.ravel()+.5]*.05+lo
    q = p @ R.T+t
    g = np.where(d.at(d.wall, q) > 0, 100, np.where((d.at(d.known.astype(float), q) > 0), 0, -1)).reshape(j.shape)
    return overlap.Drawing(g, .05, lo)


@pytest.mark.parametrize('pose', [(.6, -.4, 0.), (-.8, .5, 37.), (1.1, .2, -142.)])
def test_same_room_is_found(pose):
    a = overlap.Drawing(room(), .05, (-1, -1))
    f = overlap.find(a, moved(a, pose), step=3., workers=2)
    assert f['sure'], f['why']
    assert np.hypot(f['pose'][0]-pose[0], f['pose'][1]-pose[1]) < .04  # cells are 5 cm, so half a cell each way is 3.5 cm
    assert abs((f['pose'][2]-pose[2]+180) % 360-180) < 1


def test_different_rooms_are_not_sure():
    a, b = overlap.Drawing(room(), .05, (0, 0)), overlap.Drawing(room(110, 50, 8), .05, (0, 0))
    assert not overlap.find(a, b, step=3., workers=2)['sure']


def test_empty_square_room_is_not_sure():
    g = np.full((80, 80), -1, np.int8)
    g[5:75, 5:75] = 100
    g[6:74, 6:74] = 0
    a = overlap.Drawing(g, .05, (0, 0))
    f = overlap.find(a, a, step=3., workers=2)
    assert not f['sure'] and f['why'] == 'Another position fits about as well'


def test_a_bent_join_is_refused():
    assert join.steady(dict(moved_cm_median_max=[3.5, 4.8], turned_deg_median_max=[.6, 1.3]))
    assert not join.steady(dict(moved_cm_median_max=[35., 83.], turned_deg_median_max=[18., 20.]))
