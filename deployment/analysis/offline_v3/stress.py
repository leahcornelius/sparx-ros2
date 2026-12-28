"""Generated truth trials and explicit fault injections on the bench recording."""
from pathlib import Path
import sys
import numpy as np
from experiment import IMU,read_bag,read_pose,replay,save,stamp_ns
from buffered import run,query
from field import offline

def inject(out):
    root=Path.home()/'sparx-data'
    bag=next((root/'bags').glob('*-135332'))
    rec,tf=read_bag(bag)
    origin=stamp_ns(rec[IMU][0][1].header)
    with np.load(root/'analysis/v3/135332/tracks/inputs.npz') as d:
        u,g,a,t,p=[d[k] for k in ('u','gyro','accel','t','pose')]
    kept=[x for x in rec['/scan'] if not 65<=(stamp_ns(x[1].header)-origin)*1e-9<70]
    raw=out/'missing_scans'
    raw.mkdir()
    replay(kept,tf,raw)
    _,short,poses=read_pose(raw/'rf2o-odom.csv',kept,origin,stamp_ns(rec[IMU][-1][1].header))
    result={}
    for mid in [False,True]:
        def times(timeline,records):
            return np.array([query(s,(len(m.ranges)-1)*m.time_increment,mid)
                             for s,(_,m) in zip(timeline,records[1:],strict=True)])
        q=times(t,rec['/scan'])
        qs=times(short,kept)
        ref=run(u,g,a,q,p)[0]
        for case in ('imu','laser','both','delay'):
            laser=case in ('laser','both')
            chosen=(u<65)|(u>=70) if case in ('imu','both') else np.ones(len(u),bool)
            st,qt,rf=(short,qs,poses) if laser else (t,q,p)
            delivery=(u+np.where((u>=65)&(u<70),.32,0),q+.02) if case=='delay' else None
            path,m,info=run(u[chosen],g[chosen],a[chosen],qt,rf,arrival=delivery)
            j=t.searchsorted(st)
            np.testing.assert_array_equal(st,t[j])
            bad=np.where((m!='gyro')&(st>64))[0]
            k=bad[-1]+1
            err=path-ref[j]
            entry=dict(first_flag_s=st[bad[0]],counts={x:int(sum(m==x)) for x in set(m)},
                       late=info['late'],resume_s=None,remaining_invalid=int(np.isnan(path[:,2]).sum()))
            if np.isfinite(path[-1]).all():
                entry.update(resume_s=st[k],resume_deg=np.degrees(err[k,2]),
                             final_deg=np.degrees(err[-1,2]),final_xy_m=np.linalg.norm(err[-1,:2]))
            result[('mid_' if mid else 'header_')+case]=entry
    save(out/'injected.json',result)

def synthetic(out,n=20):
    results={}
    for case in ('still','slow02','slow08','negative08','creep','temp','scale','outage','moving_start'):
        duration=7 if case.startswith(('slow','negative','still')) else 32
        u=np.arange(0,duration,.005)
        t=np.arange(.05,duration,.1)
        rate=np.zeros_like(u)
        if case in ('slow02','slow08','negative08'):
            rate[:]=dict(slow02=.02,slow08=.08,negative08=-.08)[case]
        if case=='creep':
            rate[u>=8]=.03
        if case=='moving_start':
            rate[u<9]=3
        if case in ('outage','scale'):
            rate[(u>=10)&(u<20)]=9
        truth=np.r_[0,np.cumsum(rate[:-1]*np.diff(u))]
        h=np.interp(t,u,truth)
        bias=.0082+(.0005*u/duration if case=='temp' else 0)
        trials={key:[] for key in ('fixed','lock','adapt','strict_lock','strict')}
        for seed in range(n):
            rng=np.random.default_rng(seed)
            p=np.zeros((len(t),3))
            p[:,2]=np.radians(h+t*rng.uniform(-.04,.04)+rng.normal(0,.025,len(t)))
            g=rng.normal(0,.00035,(len(u),3))
            g[:,2]+=bias+np.radians(rate)*(1.01 if case=='scale' else 1)
            a=rng.normal(0,.012,g.shape)+[0,0,9.80665]
            keep=(u<12)|(u>=17) if case=='outage' else np.ones(len(u),bool)
            for key,rows in trials.items():
                path,m,info=run(u[keep],g[keep],a[keep],t,p,key)
                lock=info['lock_s']
                def contaminated(q):
                    return bool(rate[(u>=q-5)&(u<=q)].any())
                rows.append(dict(lock_s=lock,age_s=info['age_s'],
                    false_lock=lock is not None and contaminated(lock),
                    moving_updates=sum(contaminated(q) for q,_ in info['events'][1:]),
                    fallback=int(sum(m=='imu_gap')),
                    error=np.degrees(path[-1,2]-path[0,2])-(h[-1]-h[0])))
        results[case]={}
        for key,rows in trials.items():
            results[case][key]=dict(missing=sum(v['lock_s'] is None for v in rows),
                false=sum(v['false_lock'] for v in rows),updates=sum(v['moving_updates'] for v in rows),
                mae=np.mean([abs(v['error']) for v in rows]),trials=rows)
    save(out/'synthetic.json',results)

if __name__=='__main__':
    offline()
    out=Path(sys.argv[1])
    inject(out)
    synthetic(out)
