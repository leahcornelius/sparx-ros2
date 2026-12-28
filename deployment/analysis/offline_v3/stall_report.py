"""Offline. Say which stage delayed the sensor stream, from arrivals.csv. Causes need other evidence.

on_robot   publish time minus measurement time. Camera, driver or process delay on the Pi.
transport  local DDS arrival minus publish time. Wi-Fi, DDS retransmission or local network stack.
callback   local callback minus DDS arrival. Recorder delay.
Clock offset between the machines only shifts the transport baseline, so each is relative to its median.
"""
import csv
import json
from pathlib import Path
import sys

import numpy as np

IMU='/camera/gyro_accel/sample'
LIMIT={IMU:100.,'/scan':250.}


def load(path):
    out={}
    with path.open() as f:
        for r in csv.DictReader(f):
            if r['source_ns'] in ('','0') or r['received_ns'] in ('','0'):
                raise ValueError('Missing DDS timestamps')
            out.setdefault(r['topic'],[]).append([int(r[k]) for k in
                ('mono_ns','wall_ns','header_ns','source_ns','received_ns')])
    return {k:np.array(v,dtype=np.int64) for k,v in out.items()}


def stages(a):
    d=np.column_stack([a[:,3]-a[:,2],a[:,4]-a[:,3],a[:,1]-a[:,4]])*1e-6
    return d-np.median(d,axis=0)


def stalls(data):
    t0=min(a[0,0] for a in data.values())
    found=[]
    for topic,a in data.items():
        excess=stages(a)
        arrive=np.diff(a[:,0])*1e-6
        header=np.diff(a[:,2])*1e-6
        for i in np.where((arrive>LIMIT[topic])|(header>LIMIT[topic]))[0]:
            row=dict(topic=topic,at_s=float((a[i,0]-t0)*1e-9),arrival_gap_ms=float(arrive[i]),
                     header_gap_ms=float(header[i]),publish_gap_ms=float((a[i+1,3]-a[i,3])*1e-6),
                     first_after_ms=dict(zip(('on_robot','transport','callback'),map(float,excess[i+1]))))
            worst=max(row['first_after_ms'],key=row['first_after_ms'].get)
            # No late sample means the measurements themselves are absent.
            row['held_at']=worst if row['first_after_ms'][worst]>.3*arrive[i] else 'not delayed, samples missing'
            row['other_topics']={k:int(((b[:,0]>a[i,0])&(b[:,0]<a[i+1,0])).sum())
                                 for k,b in data.items() if k!=topic}
            found.append(row)
    return sorted(found,key=lambda r:r['at_s'])


def health(path):
    with path.open() as f:
        rows=list(csv.DictReader(f))
    return dict(max_loop_ms=max(float(r['max_loop_ms']) for r in rows),
                max_callback_ms=max(float(r['max_callback_ms']) for r in rows),
                imu_publishers=sorted({int(r['imu_pubs']) for r in rows}),
                scan_publishers=sorted({int(r['scan_pubs']) for r in rows}))


if __name__=='__main__':
    session=Path(sys.argv[1])
    data=load(session/'arrivals.csv')
    print(json.dumps(dict(stalls=stalls(data),health=health(session/'health.csv')),indent=2))
