"""Scan-driven offline estimator. All times are relative seconds in one frame."""
from collections import deque
import numpy as np
from bias import _candidate, IMU_GAP, WINDOW, MAX_UPDATE

def query(stamp, duration, midpoint):
    if not np.isfinite([stamp,duration]).all() or not 0 < duration <= .120:
        raise ValueError('Invalid scan duration or time')
    return stamp + (.5*duration if midpoint else 0.)

class Filter:
    def __init__(self, policy='strict'):
        if policy not in ('fixed','lock','adapt','strict','strict_lock'):
            raise ValueError(policy)
        self.policy = policy
        self.samples, self.scans = deque(), deque()
        self.bias = self.prev = self.path = self.updated = self.start = None
        self.events = []
        self.broken = False

    def imu(self,t,g,a):
        if not np.isfinite([t,*g,*a]).all() or (self.samples and t <= self.samples[-1][0]):
            raise ValueError('Invalid IMU')
        if self.start is None:
            self.start = t
        self.samples.append((t,g,a))
        while self.samples[0][0] < t-6:
            self.samples.popleft()

    def calibrate(self,q):
        if not self.samples or q-self.samples[-1][0] > IMU_GAP:
            return
        if self.updated is not None and (self.policy.endswith('lock') or
                self.policy=='fixed' or q-self.updated < WINDOW):
            return
        u,g,a = map(np.asarray,zip(*self.samples))
        if self.policy=='fixed':
            if q-self.start < WINDOW or u[0]!=self.start:
                return
            target = g[u<=self.start+WINDOW,2].mean()
        else:
            j = u.searchsorted(q-WINDOW)
            u,g,a = u[j:],g[j:],a[j:]
            t,p = map(np.asarray,zip(*self.scans))
            if (q-self.start < WINDOW or q-u[0] > WINDOW+IMU_GAP or
                (np.linalg.norm(g,axis=1)>.035).any() or (a[:,2]<9).any() or
                (abs(np.linalg.norm(a,axis=1)-9.80665)>.35).any() or
                (self.bias is not None and (abs(g[:,2]-self.bias)>.004).any())):
                return
            veto,info = _candidate(u,g,a,t,p,self.bias if self.bias is not None else np.nan)
            if veto or (self.policy.startswith('strict') and abs(info['yaw_slope_deg_s'])>.03):
                return
            target = info['candidate_rad_s']
        self.bias = target if self.bias is None else self.bias+np.clip(.35*(target-self.bias),-MAX_UPDATE,MAX_UPDATE)
        self.updated = q
        self.events.append((q,self.bias))

    def scan(self,q,p):
        p = np.asarray(p,float)
        if not np.isfinite([q,*p]).all() or (self.prev and q<=self.prev[0]) or (self.samples and self.samples[-1][0]>q):
            raise ValueError('Out of order or future input')
        self.scans.append((q,p))
        while self.scans[0][0] < q-WINDOW:
            self.scans.popleft()
        mode = 'init'
        if self.prev is None:
            self.path = p.copy()
        else:
            last,old = self.prev
            delta = p[2]-old[2]
            mode = 'warmup' if self.bias is None else 'imu_gap'
            if self.bias is not None:
                rows = []
                for row in reversed(self.samples):
                    rows.append(row)
                    if row[0]<=last:
                        break
                if rows and rows[-1][0]<=last:
                    rows.reverse()
                    times = np.array([r[0] for r in rows]+[q])
                    if np.diff(times).max() <= IMU_GAP:
                        times[0] = last
                        delta = np.diff(times) @ (np.array([r[1][2] for r in rows])-self.bias)
                        mode = 'gyro'
            if q-last>.25:
                if mode!='gyro':
                    self.broken = True
                    mode = 'unobservable'
                else:
                    mode = 'lidar_gap'
            theta = self.path[2]-old[2]
            c,s = np.cos(theta),np.sin(theta)
            self.path[:2] += np.array([[c,-s],[s,c]]) @ (p-old)[:2]
            self.path[2] += delta
        self.prev = q,p
        self.calibrate(q)
        return (None if self.broken else self.path.copy()),mode

def run(u,gyro,accel,t,pose,policy='strict',arrival=None):
    f = Filter(policy)
    i = late = 0
    paths,modes = [],[]
    for n,(q,p) in enumerate(zip(t,pose,strict=True)):
        while i<len(u) and u[i]<=q:
            if arrival is None or arrival[0][i]<=arrival[1][n]:
                f.imu(u[i],gyro[i],accel[i])
            else:
                late += 1
            i += 1
        path,mode = f.scan(q,p)
        modes.append(mode)
        paths.append(path if path is not None else np.full(3,np.nan))
    return np.array(paths),np.array(modes),dict(events=f.events,late=late,
        age_s=None if f.updated is None else t[-1]-f.updated,
        lock_s=None if not f.events else f.events[0][0])
