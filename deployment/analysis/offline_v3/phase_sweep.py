"""Five separate RF2O fits per recording. Each input scan withheld once."""
import sys
import subprocess
from pathlib import Path
import numpy as np
from experiment import read_bag,IMU,Time,stamp_ns,read_pose,save
from field import offline
from metrics import read_laser,relative_endpoints,sample_track,occupancy_diagnostic
from buffered import query,run

def build(out):
    ws=Path.home()/'sparx_ws'
    build=out/'build'
    with (out/'build.log').open('x') as log:
        for command in (['cmake','-S','../rf2o-offline','-B',build,
            f'-DRF2O_SOURCE={ws}/src/rf2o_laser_odometry',
            f'-DRF2O_LIBRARY={ws}/build/rf2o_laser_odometry/librf2o_laser_odometry.a'],
            ['cmake','--build',build,'-j','2']):
            subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True)
    return build/'sparx_rf2o_offline'

def phases(sid,out,binary):
    root=Path.home()/'sparx-data'
    bag=next((root/'bags').glob('*-'+sid))
    records,tf=read_bag(bag)
    scans=records['/scan']
    stamps,start,clouds,laser=read_laser(bag)
    mount=tf.lookup_transform('base_footprint',scans[0][1].header.frame_id,Time()).transform
    point,rot=mount.translation,mount.rotation
    with np.load(root/'analysis/v3'/sid/'tracks/inputs.npz') as d:
        u,g,a=d['u'],d['gyro'],d['accel']
    durations={stamp_ns(m.header):(len(m.ranges)-1)*m.time_increment for _,m in scans}
    for phase in range(5):
        dest=out/f'{sid}-{phase}'
        dest.mkdir()
        mask=np.arange(len(scans))%5==phase
        keep=[v for i,v in enumerate(scans) if not mask[i]]
        text=dest/'input.txt'
        csv=dest/'raw.csv'
        with text.open('x') as f:
            print(point.x,point.y,point.z,rot.x,rot.y,rot.z,rot.w,file=f)
            for _,m in keep:
                print(m.header.stamp.sec,m.header.stamp.nanosec,m.angle_min,m.angle_max,
                      m.angle_increment,m.range_min,m.range_max,len(m.ranges),*m.ranges,file=f)
        with (dest/'replay.log').open('x') as log:
            subprocess.run([binary,text,csv],stdout=log,stderr=subprocess.STDOUT,check=True,timeout=60)
        ns,t,p=read_pose(csv,keep,start,stamp_ns(records[IMU][-1][1].header))
        mid=np.array([query(x,durations[s],True) for x,s in zip(t,ns)])
        paths={'rf2o':p}
        for policy in ['strict','lock','fixed','adapt']:
            for name,q in [('header',t),('mid',mid)]:
                paths[name+'_'+policy]=run(u,g,a,q,p,policy)[0]
        scores={}
        early=stamps-stamps[0]<(stamps[-1]-stamps[0])//2
        for key,path in paths.items():
            if not np.isfinite(path).all():
                raise ValueError('Unobservable')
            poses=sample_track(ns,path,stamps,False)
            poses[mask]=sample_track(ns,path,stamps[mask],True)
            good=np.isfinite(poses).all(axis=1)&np.array([len(c)>=30 for c in clouds])
            anchor=poses[np.flatnonzero(good&~mask)[0]]
            world=[relative_endpoints(np.vstack([laser,clouds[i]]),poses[i],anchor) for i in np.flatnonzero(good)]
            scores[key]=occupancy_diagnostic(world,mask[good],early[good])['forward']
        save(dest/'score.json',dict(test=sum(mask&good),scores=scores))
        print(sid,phase,scores['header_strict'],scores['mid_strict'],flush=True)

if __name__=='__main__':
    offline()
    out=Path(sys.argv[1])
    out.mkdir()
    binary=build(out)
    for sid in ('101259','130525','135332'):
        phases(sid,out,binary)
