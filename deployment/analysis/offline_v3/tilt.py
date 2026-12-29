"""How far SparX leans, from the camera's IMU, and whether they are still where the map says. No ROS.

A leaning laser sees the floor or passes over things, so its sweeps would leave marks on the map that never go.
The gyro gives quick changes and gravity holds it steady. TAU is long, because braking and the wobble of the head
look like leaning to an accelerometer: with 1 s one normal drive had 8 false leans, with 8 s none.
"""
from collections import deque

import numpy as np

G = 9.81
TAU = 8.  # s
LEAN = 4.  # degrees. Normal driving stayed under 3, a door bump reached 6 and being picked up 18
LIFTED = 12.  # degrees. No bump does this, so SparX was picked up or is falling
BEFORE, AFTER = .3, .1  # s around the start of a sweep that must be upright. The body still rocks after a bump
STILL = np.radians(2.)  # rad/s
NEAR, AGREE, KNOWN = .15, .6, 40  # m to a wall, share of beams that must agree, and beams needed to judge


class Tilt:
    def __init__(self):
        self.level = self.up = self.last = self.quiet = None
        self.bias, self.calm = np.zeros(3), []
        self.angles = deque(maxlen=400)  # (ns, degrees)

    def imu(self, ns, g, a):
        """One sample in base_footprint: rad/s and m/s2."""
        g, a = np.asarray(g, float), np.asarray(a, float)
        n = np.linalg.norm(a)
        if not np.isfinite([*g, *a]).all() or n < 1:
            return
        self.rest(ns, g, a)
        dt = 0. if self.last is None else (ns-self.last)*1e-9
        if self.last is not None and dt <= 0:
            return
        if self.up is None or dt > .1:  # The first sample, or the IMU paused. Gravity is all there is.
            if abs(n-G) < .5 or self.up is None:
                self.up = a/n
        else:
            self.up = self.up-np.cross(g-self.bias, self.up)*dt
            if abs(n-G) < .5:
                self.up = self.up+(a/n-self.up)*dt/TAU
            self.up /= np.linalg.norm(self.up)
        self.last = ns
        level = np.array([0., 0., 1.]) if self.level is None else self.level
        self.angles.append((ns, float(np.degrees(np.arccos(np.clip(self.up @ level, -1, 1))))))

    def rest(self, ns, g, a):
        """Standing still for a second gives the gyro's error, and the first time also which way is up."""
        if np.linalg.norm(g-self.bias) > STILL:
            self.calm, self.quiet = [], None
            return
        self.quiet = self.quiet or ns
        self.calm.append((g, a))
        if len(self.calm) < 200:
            return
        g, a = np.median(self.calm, axis=0)
        self.calm, self.bias = [], g
        up = a/np.linalg.norm(a)
        # The camera sits up to a few degrees off. More than that is a robot that is not standing on its tracks.
        if self.level is None and up[2] > np.cos(np.radians(5)):
            self.level = self.up = up

    def still(self, ns):
        """Seconds without turning."""
        return (ns-self.quiet)*1e-9 if self.quiet else 0.

    def worst(self, ns):
        """The largest lean around a sweep, or None without samples."""
        near = [d for t, d in self.angles if ns-BEFORE*1e9 <= t <= ns+AFTER*1e9]
        return max(near) if near else None


def agrees(finder, points, pose):
    """Whether a laser view fits the map at this pose. None where too little of it is mapped to tell."""
    from locate import move
    p = move(points, pose)
    cell = np.floor((p-finder.o)/finder.res).astype(int)
    size = np.array(finder.known.shape)[::-1]
    inside = ((cell >= 0) & (cell < size)).all(axis=1)
    known = np.zeros(len(p), bool)
    known[inside] = finder.known[cell[inside, 1], cell[inside, 0]]
    if known.sum() < KNOWN:
        return None
    return bool((finder.far(p[known]) < NEAR).mean() >= AGREE)


def join(a, b):
    """Pose b, given from pose a."""
    c, s = np.cos(a[2]), np.sin(a[2])
    return a[0]+c*b[0]-s*b[1], a[1]+s*b[0]+c*b[1], a[2]+b[2]


def onto(correction, odom, pose):
    """The change to odometry that puts SparX at this pose on the map, with the map itself left where it is."""
    def back(a):
        c, s = np.cos(a[2]), np.sin(a[2])
        return -c*a[0]-s*a[1], s*a[0]-c*a[1], -a[2]
    return join(join(back(correction), pose), back(odom))
