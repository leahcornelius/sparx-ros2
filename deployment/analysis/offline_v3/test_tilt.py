import numpy as np
import pytest

from locate import Finder, move
from tilt import G, LEAN, LIFTED, Tilt, agrees, join, onto

STEP = 5_000_000


def feed(t, ns, seconds, rate=(0, 0, 0), start=0., push=(0, 0, 0), bias=(0, 0, 0)):
    """Lean about the y axis at a set rate from a starting angle. Returns the end time and angle."""
    angle = start
    for _ in range(int(seconds*1e9/STEP)):
        ns += STEP
        angle += rate[1]*STEP*1e-9
        t.imu(ns, np.add(rate, bias), np.add([-G*np.sin(angle), 0, G*np.cos(angle)], push))
    return ns, angle


def test_bump_and_pick_up_are_told_apart():
    t = Tilt()
    ns, a = feed(t, 0, 3, bias=(.01, .02, 0))
    assert t.worst(ns) < .5
    ns, a = feed(t, ns, .5, (0, np.radians(12), 0), a, bias=(.01, .02, 0))
    assert LEAN < t.worst(ns) < LIFTED
    ns, a = feed(t, ns, .5, (0, np.radians(-12), 0), a, bias=(.01, .02, 0))
    ns, a = feed(t, ns, .5, start=a, bias=(.01, .02, 0))
    assert t.worst(ns) < 1
    ns, a = feed(t, ns, .5, (0, np.radians(40), 0), a)
    assert t.worst(ns) > LIFTED


def test_braking_and_turning_are_not_leaning():
    t = Tilt()
    ns, _ = feed(t, 0, 3)
    ns, _ = feed(t, ns, 1.5, push=(1.5, 0, 0))
    assert t.worst(ns) < LEAN
    ns, _ = feed(t, ns, 5, (0, 0, 1.))
    assert t.worst(ns) < LEAN


def test_a_pause_in_the_imu_and_bad_samples():
    t = Tilt()
    ns, _ = feed(t, 0, 3)
    assert t.worst(ns+2_000_000_000) is None
    t.imu(ns+STEP, [np.nan]*3, [0, 0, G])
    t.imu(ns, [0, 0, 0], [0, 0, G])
    ns, _ = feed(t, ns+1_000_000_000, .1, start=np.radians(18))
    assert t.worst(ns) > LIFTED


def test_starting_tilted_does_not_become_level():
    t = Tilt()
    ns, _ = feed(t, 0, 3, start=np.radians(15))
    assert t.level is None and t.worst(ns) > LIFTED


def room():
    g = np.zeros((100, 160), np.int8)
    g[0] = g[-1] = g[:, 0] = g[:, -1] = 100
    g[40:43, :60] = 100
    return Finder(g, .05, (-1., -2.))


def test_the_map_judges_a_place():
    f = room()
    walls = (np.argwhere(f.dist == 0)[:, ::-1]+.5)*f.res+f.o
    pose = np.array([3., 1., .4])
    seen = move(walls-pose[:2], (0, 0, -pose[2]))
    assert agrees(f, seen, pose) is True
    assert agrees(f, seen, pose+[.6, .4, .5]) is False
    assert agrees(f, seen, pose+[90, 0, 0]) is None


def test_being_put_down_elsewhere_moves_odometry_not_the_map():
    correction, odom, pose = (.3, -.2, .1), (2., 1., -2.), (4., 3., 1.5)
    x = join(correction, join(onto(correction, odom, pose), odom))
    assert x[:2] == pytest.approx(pose[:2]) and np.cos(x[2]-pose[2]) == pytest.approx(1)
