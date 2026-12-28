"""Sensitivity only. Split incomplete intervals assuming uniform RF yaw within a scan."""
import sys
from pathlib import Path
import numpy as np
from buffered import run,query
from experiment import IMU,read_bag,stamp_ns,save
from field import offline
from bias import IMU_GAP

def partial(u,z,left,right,bias,rf):
    i=max(0,u.searchsorted(left,side='right')-1)
    j=u.searchsorted(right,side='right')
    if j<=i:
        return rf,0.
    times=u[i:j]
    dt=np.diff(np.r_[times,right])
    valid=dt<=IMU_GAP
    dt[0]-=max(0,left-times[0])
    coverage=dt[valid].sum()/(right-left)
    return (z[i:j][valid]-bias)@dt[valid]+(1-coverage)*rf,coverage

def trial(sid):
    root=Path.home()/'sparx-data'
    rec,_=read_bag(next((root/'bags').glob('*-'+sid)))
    with np.load(root/'analysis/v3'/sid/'tracks/inputs.npz') as d:
        u,g,a,p,t,stamps=[d[k] for k in ('u','gyro','accel','pose','t','stamps')]
    duration={stamp_ns(m.header):(len(m.ranges)-1)*m.time_increment for _,m in rec['/scan']}
    result={}
    for label,q in [('header',t),('mid',np.array([query(x,duration[s],True) for s,x in zip(stamps,t)]))]:
        ref=run(u,g,a,q,p)[0]
        cases=[('natural',u>=0)] if sid=='101259' else [
            (str(phase),(u<65+phase)|(u>=70+phase)) for phase in np.arange(10)*.01]
        for name,keep in cases:
            path,m,info=run(u[keep],g[keep],a[keep],q,p)
            delta=np.diff(path[:,2])
            details=[]
            for j in np.where(m=='imu_gap')[0]:
                bias=[b for x,b in info['events'] if x<=q[j-1]][-1]
                angle,frac=partial(u[keep],g[keep,2],q[j-1],q[j],bias,delta[j-1])
                details.append(dict(end=q[j],fraction=frac,rf_deg=np.degrees(delta[j-1]),
                                    split_deg=np.degrees(angle)))
                delta[j-1]=angle
            anchor=ref[-1,2] if sid!='101259' else path[0,2]
            result[label+'_'+name]=dict(full_deg=np.degrees(path[-1,2]-anchor),
                split_deg=np.degrees(path[0,2]+delta.sum()-anchor),intervals=details)
    return result

if __name__=='__main__':
    offline()
    save(Path(sys.argv[1]),{s:trial(s) for s in ['101259','135332']})
