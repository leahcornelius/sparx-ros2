"""Freeze bias decisions on header time to isolate scan integration effects."""
import sys
from pathlib import Path
import numpy as np
from experiment import read_bag,IMU,stamp_ns,save
from paired import export,stats
from field import offline,score
from metrics import held_maps
from buffered import run,query
from fusion import integrated_intervals,track

def compare(out,sid):
    root=Path.home()/'sparx-data'
    bag=next((root/'bags').glob('*-'+sid))
    rec,_=read_bag(bag)
    durations={stamp_ns(m.header):(len(m.ranges)-1)*m.time_increment for _,m in rec['/scan']}
    folder=out/sid
    folder.mkdir()
    for source in ['tracks','held_tracks']:
        with np.load(root/'analysis/v3'/sid/source/'inputs.npz') as data:
            u,g,a,t,p,ns=[data[k] for k in ('u','gyro','accel','t','pose','stamps')]
        mid=np.array([query(x,durations[s],True) for x,s in zip(t,ns)])
        raw=np.diff(p[:,2])
        modes={}
        result={}
        dest=folder/source
        dest.mkdir()
        for policy in ('fixed','lock','adapt','strict'):
            header,status,info=run(u,g,a,t,p,policy)
            bias=np.full(len(t),np.nan)
            for x,value in info['events']:
                bias[t>=x]=value
            for name,q in [('header',t),('mid',mid)]:
                inc,ok,_=integrated_intervals(u,g[:,2],np.zeros(len(u)),q)
                valid=ok & np.isfinite(bias[:-1])
                delta=np.where(valid,inc-bias[:-1]*np.diff(q),raw)
                path=track(p,p[0,2]+np.r_[0,delta.cumsum()])
                if name=='header':
                    np.testing.assert_allclose(path,header,rtol=0,atol=1e-10)
                key=name+'_'+policy
                export(dest/(key+'.csv'),ns,path)
                modes[key]=np.where(valid,np.degrees(delta-raw),np.nan)
                result[key]=stats(t,np.degrees(path[:,2]),sid)
                if sid=='101259':
                    result[key].update(score(t,path,'parked'))
        mask=(abs(np.degrees(raw)/np.diff(t))>5)&np.isfinite(list(modes.values())).all(axis=0)
        for key,err in modes.items():
            result[key].update(common_moving=int(mask.sum()),
                common_rms=np.sqrt(np.mean(err[mask]**2)) if mask.any() else None)
        save(dest/'control.json',result)
    save(folder/'held.json',held_maps(bag,sorted(dest.glob('*.csv')),5))

def natural(out):
    root=Path.home()/'sparx-data'
    data={}
    for sid in ('134753','135046'):
        with np.load(root/'analysis/v3'/sid/'tracks/inputs.npz') as d:
            u,g,a,t,p=[d[k] for k in ('u','gyro','accel','t','pose')]
        rec,_=read_bag(next((root/'bags').glob('*-'+sid)))
        origin=stamp_ns(rec[IMU][0][1].header)
        durations={(stamp_ns(m.header)-origin)*1e-9:(len(m.ranges)-1)*m.time_increment
                   for _,m in rec['/scan']}
        invalid=[(x,durations[x]) for x in t if not 0<durations[x]<=.120]
        q=t if invalid else np.array([query(x,durations[x],True) for x in t])
        path,status,info=run(u,g,a,q,p)
        data[sid]=dict(clock='header' if invalid else 'mid',rejected=invalid,
            lock=info['lock_s'],gap_imu=max(np.diff(u)),gap_laser=max(np.diff(t)),
            flags=[(x,m) for x,m in zip(q,status) if m not in ('init','warmup','gyro')],
            invalid=int(np.isnan(path[:,2]).sum()))
    save(out/'natural.json',data)

if __name__=='__main__':
    offline()
    out=Path(sys.argv[1])
    out.mkdir()
    natural(out)
    for sid in ('135332','101259','130525'):
        compare(out,sid)
