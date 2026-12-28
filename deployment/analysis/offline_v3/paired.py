"""Matched header and bounded midpoint trials on retained RF2O inputs."""
import csv
from pathlib import Path
import sys
import numpy as np
from experiment import read_bag, stamp_ns, IMU, save
from buffered import query, run
from field import offline
from metrics import held_maps

def export(path,stamps,poses):
    if not np.isfinite(poses).all():
        raise ValueError('Unobservable path')
    with path.open('x') as stream:
        w=csv.writer(stream)
        w.writerow(['stamp_ns','x','y','yaw'])
        w.writerows((s,*p) for s,p in zip(stamps,poses,strict=True))

def stats(t,h,sid):
    def mean(a,b):
        return h[(t>=a)&(t<b)].mean()
    d=dict(net=h[-1]-h[0])
    if sid=='135332':
        errors=np.diff([mean(*w) for w in [(10,16),(33,39),(53,60),(76,83),(96,108)]])-[-90,90,90,-90]
        d.update(signed=errors.tolist(),mae=abs(errors).mean(),late_shift=mean(155,165)-mean(96,108))
    return d

def evaluate(bag,source,out,sid):
    out.mkdir()
    records,_=read_bag(bag)
    scans={stamp_ns(m.header):(r,(len(m.ranges)-1)*m.time_increment) for r,m in records['/scan']}
    received=np.array([r for r,m in records[IMU]])
    origin=stamp_ns(records[IMU][0][1].header)
    for folder in ['tracks','held_tracks']:
        dest=out/folder
        dest.mkdir()
        with np.load(source/folder/'inputs.npz') as data:
            stamps,t,p,u,g,a=[data[k] for k in ('stamps','t','pose','u','gyro','accel')]
        np.testing.assert_allclose(t,(stamps-origin)*1e-9)
        np.testing.assert_allclose(u,[(stamp_ns(m.header)-origin)*1e-9 for _,m in records[IMU]])
        mid=np.array([query(x,scans[s][1],True) for x,s in zip(t,stamps)])
        receipt=np.array([scans[s][0] for s in stamps])
        report=dict(max_lookahead_ms=max(mid-t)*1000,methods={})
        for label,q in [('header',t),('mid',mid)]:
            for policy in ['fixed','lock','adapt','strict_lock','strict']:
                name=label+'_'+policy
                path,m,info=run(u,g,a,q,p,policy)
                export(dest/(name+'.csv'),stamps,path)
                h=np.degrees(path[:,2])
                moving=(abs(np.diff(np.degrees(p[:,2]))/np.diff(t))>5)&(m[1:]=='gyro')
                residual=np.diff(h-np.degrees(p[:,2]))[moving]
                info.update(stats(t,h,sid),fallback=sum(m=='imu_gap'),moving=len(residual),
                            rms=np.sqrt(np.mean(residual**2)) if len(residual) else None)
                if policy=='strict' and folder=='tracks':
                    for wait in (0,20):
                        trace,states,delivery=run(u,g,a,q,p,policy,(received,receipt+wait*1000000))
                        info[str(wait)]=dict(missed=delivery['late'],fallback=sum(states=='imu_gap'),
                            end_delta=np.degrees(trace[-1,2]-path[-1,2]))
                report['methods'][name]=info
        save(dest/'paired.json',report)
        print(sid,folder,flush=True)
    save(out/'held.json',held_maps(bag,sorted(dest.glob('*.csv'))+
         [source/folder/(n+'.csv') for n in ('rf2o','ekf','gyro','auto_gyro')],5))

if __name__=='__main__':
    offline()
    root=Path.home()/'sparx-data'
    for sid in ('135332','130525','101259'):
        evaluate(next((root/'bags').glob('*-'+sid)),root/'analysis/v3'/sid,Path(sys.argv[1])/sid,sid)
