"""Streaming laser and gyro heading fusion for the shadow node. No ROS. See FUSION_TEST_PLAN.md step 5.

Uses buffered.Filter with adaptive bias and mid-sweep laser timing. Differences from the offline runs:
an interval that neither sensor covers starts a new epoch instead of ending the run, and sweeps over
120 ms are skipped. A new epoch keeps the calibration, but heading since the first epoch is then a guess.
"""
from collections import OrderedDict, deque, namedtuple

import numpy as np

from buffered import Filter, query

Out = namedtuple('Out', 'stamp q pose source epoch calibrated yaw_var xy_var')
SOURCE = {'init': 'laser', 'warmup': 'laser', 'imu_gap': 'laser', 'gyro': 'gyro', 'lidar_gap': 'gyro',
          'unobservable': 'restart'}
# Worst growth over the nine parked recordings of 28 and 21 December, rounded up. Parked only.
LASER_YAW, GYRO_YAW, XY = np.radians(1)**2*8e-2, np.radians(1)**2*4e-4, 1.1e-5  # rad2/s, m2/s


class Pacer:
    """Hand scans to RF2O one at a time. It keeps only the newest, so scans that arrive bunched would be lost."""
    def __init__(self, wait=.06, limit=100):
        self.wait, self.limit = wait, limit
        self.queue, self.busy, self.sent_at, self.dropped = deque(), None, None, 0

    def add(self, ns, scan):
        self.queue.append((ns, scan))
        if len(self.queue) > self.limit:
            self.queue.popleft()
            self.dropped += 1

    def answered(self, ns):
        if ns == self.busy:
            self.busy = None

    def next(self, now):
        """The next (stamp, scan), or None while RF2O is working. Its first scan never gets an answer."""
        if not self.queue or (self.busy is not None and now-self.sent_at < self.wait):
            return None
        ns, scan = self.queue.popleft()
        self.busy, self.sent_at = ns, now
        return ns, scan


class Core:
    def __init__(self, wait=.02):
        self.f = Filter('adapt')
        self.wait = wait
        self.origin = self.yaw = self.last_stamp = None
        self.queue, self.pending, self.sweeps = deque(), deque(), OrderedDict()
        self.closed = -np.inf
        self.epoch = 0
        self.yaw_var = self.xy_var = 0.
        self.count = dict.fromkeys(('imu', 'imu_late', 'imu_bad', 'imu_overflow', 'scan', 'scan_old',
                                    'long_sweep', 'laser', 'laser_unmatched', 'laser_bad'), 0)
        self.late = []  # header stamps of discarded IMU samples

    def imu(self, ns, g, a):
        self.count['imu'] += 1
        if self.origin is None:
            self.origin = ns
        t = (ns-self.origin)*1e-9
        if not np.isfinite([*g, *a]).all():
            self.count['imu_bad'] += 1
        elif t <= self.closed or (self.queue and t <= self.queue[-1][0]):
            self.count['imu_late'] += 1
            self.late.append(ns)
        else:
            self.queue.append((t, g, a))
            if len(self.queue) > 1600:
                self.queue.popleft()
                self.count['imu_overflow'] += 1

    def scan(self, ns, duration, now):
        """Return True if the sweep is new and usable, so it may be sent to RF2O."""
        self.count['scan'] += 1
        if self.last_stamp is not None and ns <= self.last_stamp:
            self.count['scan_old'] += 1
            return False
        self.last_stamp = ns
        if not (np.isfinite(duration) and 0 < duration <= .120):
            self.count['long_sweep'] += 1
            return False
        self.sweeps[ns] = (duration, now)
        while len(self.sweeps) > 200:
            self.sweeps.popitem(last=False)
        return True

    def laser(self, ns, pose):
        """RF2O pose x, y, yaw for the scan with this stamp."""
        self.count['laser'] += 1
        sweep = self.sweeps.pop(ns, None)
        if not np.isfinite(pose).all():
            self.count['laser_bad'] += 1
            return
        if sweep is None or self.origin is None:
            self.count['laser_unmatched'] += 1
            return
        q = query((ns-self.origin)*1e-9, sweep[0], True)
        if q <= (self.pending[-1][0] if self.pending else self.closed):
            self.count['laser_unmatched'] += 1
            return
        yaw = pose[2] if self.yaw is None else self.yaw+(pose[2]-self.yaw+np.pi) % (2*np.pi)-np.pi
        self.yaw = yaw
        self.pending.append((q, ns, np.array([pose[0], pose[1], yaw]), sweep[1]+self.wait))

    def poll(self, now):
        """Finish every pose whose IMU data has arrived, or whose wait has run out."""
        out = []
        while self.pending and ((self.queue and self.queue[-1][0] >= self.pending[0][0]) or
                                now >= self.pending[0][3]):
            q, ns, pose, _ = self.pending.popleft()
            while self.queue and self.queue[0][0] <= q:
                self.f.imu(*self.queue.popleft())
            dt = 0. if self.f.prev is None else q-self.f.prev[0]
            self.closed = q
            _, mode = self.f.scan(q, pose)
            if mode == 'unobservable':
                # Carry the laser's own estimate across the gap, flagged by the epoch number.
                self.f.broken = False
                self.epoch += 1
                self.yaw_var = self.xy_var = 0.
            else:
                self.yaw_var += dt*(GYRO_YAW if SOURCE[mode] == 'gyro' else LASER_YAW)
                self.xy_var += dt*XY
            out.append(Out(ns, q, self.f.path.copy(), SOURCE[mode], self.epoch,
                           self.f.bias is not None, self.yaw_var, self.xy_var))
        return out
