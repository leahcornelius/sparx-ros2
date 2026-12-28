"""Independent synchronized SE(2) reference in seconds from first IMU header."""
import csv
from pathlib import Path
import numpy as np

def load_reference(path):
    with Path(path).expanduser().open() as f:
        rows=list(csv.DictReader(f))
    samples=np.array([[float(r[key]) for key in ('t_s','x_m','y_m','yaw_unwrapped_deg')]
                      for r in rows])
    if len(samples)<3 or not np.isfinite(samples).all() or np.any(np.diff(samples[:,0])<=0):
        raise ValueError('Need ordered finite reference poses')
    samples[:,3]=np.deg2rad(samples[:,3])
    return samples

def relative(p,i,j):
    d=p[j]-p[i]
    return (d[:,0]+1j*d[:,1])*np.exp(-1j*p[i,2]),d[:,2]

def compare(ref,t,p):
    """No clock fit, scale fit or frame fit after the first common pose."""
    r=ref[:,0]
    j=np.clip(r.searchsorted(t),1,len(r)-1)
    valid=(t>=r[0])&(t<=r[-1])&((r[j]-r[j-1]<=.250001)|(t==r[j])|(t==r[j-1]))
    refp=np.column_stack([np.interp(t[valid],r,v) for v in ref[:,1:].T])
    u=t[valid]
    if len(u)<3:
        raise ValueError('Insufficient reference overlap')
    result=dict(supported=len(u),total=len(t),first_s=u[0],last_s=u[-1])
    def stats(i,j):
        x,h=relative(p[valid],i,j)
        y,k=relative(refp,i,j)
        err=np.degrees(h-k)
        return dict(n=len(j),xy_rmse_m=np.sqrt(np.mean(abs(x-y)**2)),
                    yaw_rmse_deg=np.sqrt(np.mean(err**2)),yaw_worst_deg=max(abs(err)),
                    signed_last_deg=err[-1])
    result['anchored']=stats(np.zeros(len(u)-1,int),np.arange(1,len(u)))
    j=u.searchsorted(u+.95)
    i=np.flatnonzero(j<len(u))
    i=i[u[j[i]]-u[i]<=1.05]
    result['relative_1s']=stats(i,j[i]) if len(i) else None
    return result
