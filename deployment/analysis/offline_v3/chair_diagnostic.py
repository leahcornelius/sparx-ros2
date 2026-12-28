"""Read the failed Chair02 capture offline. Never promote it to accepted data."""
from pathlib import Path
import numpy as np
from field import offline, read_bag, IMU, Time, stamp_ns, rotate, replay, read_pose, save
from buffered import run

def main():
    offline()
    root=Path.home()/'sparx-data'
    out=root/'guided/runs/Chair02/diagnostic'
    out.mkdir()
    records,tf=read_bag(root/'field/20261228T111714Z-psu-parked/bag')
    imu=records[IMU]
    scans=records['/scan']
    ns=np.array([stamp_ns(m.header) for _,m in imu])
    rot=tf.lookup_transform('base_footprint',imu[0][1].header.frame_id,Time()).transform.rotation
    def vectors(name):
        v=[getattr(m,name) for _,m in imu]
        return rotate(rot,np.array([[a.x,a.y,a.z] for a in v]))
    replay(scans,tf,out)
    _,t,p=read_pose(out/'rf2o-odom.csv',scans,ns[0],ns[-1])
    u=(ns-ns[0])*1e-9
    g,a=vectors('angular_velocity'),vectors('linear_acceleration')
    result={'status':'excluded, diagnostic only','imu_gap_start_s':u[np.diff(u).argmax()]}
    for key in ['rf2o','fixed','adapt','strict']:
        path,modes,info=run(u,g,a,t,p,'adapt' if key=='rf2o' else key)
        if key=='rf2o':
            path=p
        y=np.degrees(path[:,2])
        result[key]=dict(span_deg=np.ptp(y[t>=10]),shift_deg=y[(t>90)&(t<105)].mean()-y[(t>12)&(t<28)].mean(),
                         fallback=None if key=='rf2o' else int(sum(modes=='imu_gap')))
    save(out/'summary.json',result)

if __name__=='__main__':
    main()
