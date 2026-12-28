"""Sensor-only MCAP capture and separate offline validation. Use field.bash."""
import argparse
import csv
import hashlib
import os
from datetime import datetime, timezone
from pathlib import Path
import shutil
import time

import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py as rb
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage
from experiment import IMU, Time, read_bag, timing, rotate, replay, read_pose, run_paths, save, stamp_ns
from metrics import held_maps, read_csv

ROOT = Path.home()/'sparx-data'
TYPES = {IMU: (Imu,'sensor_msgs/msg/Imu'), '/scan': (LaserScan,'sensor_msgs/msg/LaserScan'),
         '/tf_static': (TFMessage,'tf2_msgs/msg/TFMessage')}
TRIALS = ['parked','cw','ccw','straight','loop','creep','startup','hand','drive']


def offline():
    xml = Path(__file__).with_name('loopback.xml').read_text().strip()
    if (os.getenv('ROS_DOMAIN_ID')!='71' or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST'
        or os.getenv('CYCLONEDDS_URI')!=xml or os.getenv('RMW_IMPLEMENTATION')!='rmw_cyclonedds_cpp'
        or os.getenv('ROS_STATIC_PEERS') or os.getenv('ROS_DISCOVERY_SERVER')):
        raise RuntimeError('Use field.bash for isolated analysis')


def writer(path):
    w = rb.SequentialWriter()
    w.open(rb.StorageOptions(uri=str(path),storage_id='mcap'),rb.ConverterOptions('',''))
    for i,(name,(_,typ)) in enumerate(TYPES.items(),1):
        w.create_topic(rb.TopicMetadata(id=i,name=name,type=typ,serialization_format='cdr'))
    return w


class Delivery:
    """Compare sensor cadence with local callback cadence without assuming synced clocks."""
    def __init__(self):
        self.last={}
        self.events=[]
        self.stale=set()
        self.peak={}
        self.failed=False

    def check(self,now):
        for key,(prev,_) in self.last.items():
            if now-prev>1 and key not in self.stale:
                self.stale.add(key)
                self.failed=True
                self.events.append(dict(topic=key,event='silence',at_s=now))
                print('Diagnostic only, waiting for',key,flush=True)

    def sample(self,key,now,stamp):
        self.check(now)
        if key in self.last:
            prev,header=self.last[key]
            arrival=(now-prev)*1000
            measurement=(stamp-header)*1e-6
            # Report cadence anomalies separately from the acquisition gate.
            limit=25 if key==IMU else 150
            peak=self.peak[key]
            peak['arrival_ms']=max(peak['arrival_ms'],arrival)
            peak['header_ms']=max(peak['header_ms'],measurement)
            if arrival>limit or measurement>limit or measurement<=0:
                self.events.append(dict(topic=key,event='gap',at_s=now,header_ns=stamp,
                                        arrival_ms=arrival,header_ms=measurement))
            if key in self.stale:
                self.stale.remove(key)
                self.events.append(dict(topic=key,event='resumed',at_s=now))
        else:
            self.peak[key]=dict(arrival_ms=0.,header_ms=0.)
        self.last[key]=(now,stamp)


class Arrivals:
    """Per-message stage times and local health. Raw evidence only, never an acceptance gate.

    header, source   robot clocks. Measurement time and publish time.
    received, wall   local wall clock. DDS arrival and callback.
    mono             local monotonic clock for intervals.
    """
    def __init__(self,session):
        self.files=[(session/name).open('x',newline='') for name in ('arrivals.csv','health.csv')]
        self.rows,self.health=[csv.writer(f) for f in self.files]
        self.rows.writerow(['topic','mono_ns','wall_ns','header_ns','source_ns','received_ns','seq'])
        self.health.writerow(['mono_ns','imu_pubs','scan_pubs','max_loop_ms','max_callback_ms'])
        self.prev=self.last=time.monotonic_ns()
        self.loop=self.callback=0

    def sample(self,topic,mono,wall,header,info):
        self.rows.writerow([topic,mono,wall,header,info.get('source_timestamp'),
                            info.get('received_timestamp'),info.get('publication_sequence_number')])
        self.callback=max(self.callback,time.monotonic_ns()-mono)

    def spin(self,subs):
        now=time.monotonic_ns()
        self.loop=max(self.loop,now-self.prev)
        self.prev=now
        if now-self.last>=250_000_000:
            self.health.writerow([now,*[subs[k].get_publisher_count() for k in (IMU,'/scan')],
                                  self.loop*1e-6,self.callback*1e-6])
            self.last=now
            self.loop=self.callback=0

    def close(self):
        for f in self.files:
            f.close()


def capture(args):
    if not (args.live42 and os.getenv('ROS_DOMAIN_ID')=='42' and os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')=='SUBNET'
            and os.getenv('RMW_IMPLEMENTATION')=='rmw_cyclonedds_cpp'):
        raise RuntimeError('Live capture requires domain 42 and SUBNET')
    if not 35 <= args.seconds <= 600 or (args.power=='psu' and args.trial not in ('parked','hand','drive')):
        raise ValueError('35–600 seconds. PSU supports parked, hand-turned and limited drive capture only.')
    if shutil.disk_usage(ROOT).free < 2*1024**3:
        raise RuntimeError('Less than 2 GiB free')
    date = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    session = ROOT/'field'/f'{date}-{args.power}-{args.trial}'
    session.mkdir(parents=True,exist_ok=False)
    save(session/'trial.json',dict(trial=args.trial,power=args.power,seconds=args.seconds,
                                  note=args.note,start_utc=date,domain=42))
    print('Session',session,flush=True)
    ready,elapsed,monitor=collect(session,args.seconds,42)
    if ready is None or elapsed < args.seconds:
        raise RuntimeError('Partial recording')
    inspect(session/'bag',session)
    if monitor.failed:
        raise ValueError('Diagnostic only. Sensor silence exceeded one second.')
    print('Next: bash field.bash analyze',session/'bag',args.trial)


def collect(session,seconds,domain,stop=None):
    """Passive subscriptions only. Callers must check the environment for their domain first."""
    rclpy.init(args=[],domain_id=domain)
    node = rclpy.create_node('sparx_field_'+str(os.getpid()),enable_rosout=False,
                             start_parameter_services=False)
    w = writer(session/'bag')
    counts = dict.fromkeys(TYPES,0)
    monitor=Delivery()
    arrivals=Arrivals(session)
    subs={}
    start = time.monotonic()
    ready = None
    def receive(raw, info, topic):
        mono=time.monotonic_ns()
        now=mono*1e-9
        receipt=time.time_ns()
        w.write(topic,raw,receipt)
        counts[topic]+=1
        if topic!='/tf_static':
            msg=deserialize_message(raw,TYPES[topic][0])
            stamp=stamp_ns(msg.header)
            arrivals.sample(topic,mono,receipt,stamp,info)
            monitor.sample(topic,now-start,stamp)
            if topic=='/scan':
                duration=(len(msg.ranges)-1)*msg.time_increment
                if not 0<duration<=.120:
                    monitor.events.append(dict(topic=topic,event='unsupported_duration',
                        header_ns=stamp,duration_ms=duration*1000 if np.isfinite(duration) else None))
    try:
        for topic,(cls,_) in TYPES.items():
            static = topic=='/tf_static'
            qos = QoSProfile(depth=100 if static else 500,
                   reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL if static else DurabilityPolicy.VOLATILE)
            def callback_for(name):
                return lambda raw,info: receive(raw,info,name)
            subs[topic]=node.create_subscription(cls,topic,callback_for(topic),qos,raw=True)
        last = -1
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.02)
            arrivals.spin(subs)
            now = time.monotonic()
            if ready is None:
                if counts[IMU]>=150 and counts['/scan']>=8 and counts['/tf_static']:
                    ready=now
                    print('Streams present. Timer begins. Keep still for the first 15 seconds.',flush=True)
                elif now-start>15:
                    raise RuntimeError(f'Missing streams {counts}')
            if ready is not None:
                monitor.check(now-start)
                elapsed=int(now-ready)
                if elapsed!=last and elapsed%5==0:
                    print(elapsed,'s',counts,flush=True)
                last=elapsed
                if elapsed>=seconds or (stop is not None and stop()):
                    break
    finally:
        w.close()
        arrivals.close()
        node.destroy_node()
        rclpy.try_shutdown()
        save(session/'counts.json',counts)
        save(session/'delivery.json',dict(reliability='RELIABLE',peak=monitor.peak,
            events=monitor.events,silence_failed=monitor.failed,stale_at_end=sorted(monitor.stale)))
    return ready,0 if ready is None else time.monotonic()-ready,monitor


def inspect(bag,out):
    records,tf=read_bag(bag)
    data={}
    times={}
    for key in (IMU,'/scan'):
        series=records[key]
        if len(series)<2 or len({m.header.frame_id for _,m in series})!=1:
            raise ValueError('Missing samples or changing frame '+key)
        ns,stats=timing(series)
        times[key]=ns
        frame=series[0][1].header.frame_id
        mount=tf.lookup_transform('base_footprint',frame,Time()).transform
        p,q=mount.translation,mount.rotation
        stats.update(frame=frame,mount=[p.x,p.y,p.z,q.x,q.y,q.z,q.w])
        data[key]=stats
    seen={}
    for _,msg in records['/tf_static']:
        for tr in msg.transforms:
            edge=(tr.header.frame_id,tr.transform)
            if seen.setdefault(tr.child_frame_id,edge)!=edge:
                raise ValueError('Conflicting static transform '+tr.child_frame_id)
    i,s=times[IMU],times['/scan']
    data['duration_s']=(i[-1]-i[0])*1e-9
    data['overlap']=np.mean((s>=i[0])&(s<=i[-1]))
    data['hashes']={}
    for f in bag.glob('*.mcap'):
        with f.open('rb') as stream:
            data['hashes'][f.name]=hashlib.file_digest(stream,'sha256').hexdigest()
    data['pass']=bool(data['duration_s']>=30 and data['overlap']>=.95 and
                      data[IMU]['max_gap_ms']<=50 and data['/scan']['max_gap_ms']<=250 and
                      data[IMU]['hz']>=175 and data['/scan']['hz']>=8)
    diagnostic=bag.parent/'delivery.json'
    if diagnostic.exists():
        import json
        data['silence_failed']=json.loads(diagnostic.read_text())['silence_failed']
        data['pass']=data['pass'] and not data['silence_failed']
    save(out/'quality.json',data)
    if not data['pass']:
        raise ValueError('Acquisition checks failed. Inspect quality.json')
    return records,tf,i


def score(t,p,trial,distance=None):
    a=(t>=5)&(t<9)
    b=(t>=t[-1]-7)&(t<t[-1]-2)
    if min(a.sum(),b.sum())<25:
        raise ValueError('Insufficient settled samples')
    first,last=p[a].mean(axis=0),p[b].mean(axis=0)
    diff=last-first
    c,s=np.cos(first[2]),np.sin(first[2])
    h=np.degrees(diff[2])
    result=dict(change_deg=h,displacement_m=np.linalg.norm(diff[:2]),
                forward_m=c*diff[0]+s*diff[1],lateral_m=-s*diff[0]+c*diff[1])
    if trial=='parked':
        result.update(span_deg=np.degrees(np.ptp(p[t>5,2])),
                      shift_deg_min=h*60/(t[b].mean()-t[a].mean()))
    if trial in ('cw','ccw'):
        result['nominal_error_deg']=h-(-360 if trial=='cw' else 360)
    if distance is not None:
        result['along_error_m']=result['forward_m']-distance
    return result


def analyze(args):
    offline()
    bag=args.bag.resolve()
    out=ROOT/'analysis'/('field-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    out.mkdir()
    print('Analysis',out,flush=True)
    records,tf,ns=inspect(bag,out)
    imu=records[IMU]
    scans=records['/scan']
    rot=tf.lookup_transform('base_footprint',imu[0][1].header.frame_id,Time()).transform.rotation
    def vectors(key):
        vs=[getattr(m,key) for _,m in imu]
        return rotate(rot,np.array([[v.x,v.y,v.z] for v in vs]))
    u=(ns-ns[0])*1e-9
    gyro,accel=vectors('angular_velocity'),vectors('linear_acceleration')
    if args.distance is not None and (args.trial!='straight' or not np.isfinite(args.distance) or args.distance<=0):
        raise ValueError('Use positive distance for straight runs only')
    result=dict(bag=str(bag),trial=args.trial,distance_m=args.distance,warnings=[])
    for prefix in ('','held_'):
        keep=scans if not prefix else [v for i,v in enumerate(scans) if i%5!=4]
        raw=out/(prefix+'raw')
        raw.mkdir()
        replay(keep,tf,raw)
        stamps,t,pose=read_pose(raw/'rf2o-odom.csv',keep,ns[0],ns[-1])
        dest=out/(prefix+'tracks')
        summary=run_paths(dest,'field',stamps,t,pose,u,gyro,accel,True)
        if summary['lock_s'] is None or summary['lock_s']>9:
            result['warnings'].append(prefix+'missing or late calibration. Do not rank automatic paths.')
        if prefix:
            maps=held_maps(bag,sorted(dest.glob('*.csv')),5)
            save(out/'held_maps.json',maps)
            result['forward_error']={k:v['forward'] for k,v in maps['scores'].items()}
            continue
        result['lock_s']=summary['lock_s']
        result['fallback_intervals']=summary['n_postlock_fallback']
        result['methods']={f.stem:score(t,read_csv(f)[1],args.trial,args.distance)
                           for f in sorted(dest.glob('*.csv'))}
        if args.trial=='startup':
            result['warnings'].append('Moving start. Fixed gyro and original EKF calibration invalid by design.')
        windows=[(0,9),(t[-1]-9,t[-1])]
        for lo,hi in windows:
            if (np.ptp(pose[(t>=lo)&(t<=hi),2])>np.deg2rad(1.5)
                or np.std(gyro[(u>=lo)&(u<=hi),2])>.004):
                result['warnings'].append(f'Possible motion in rest window starting at {lo:.2f}s')
    save(out/'result.json',result)
    print((out/'result.json').read_text())


def rehearse(args):
    offline()
    dest=ROOT/'analysis'/('rehearsal-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    dest.mkdir()
    reader=rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(args.bag),storage_id='mcap'),rb.ConverterOptions('',''))
    w=writer(dest/'bag')
    try:
        while reader.has_next():
            topic,raw,stamp=reader.read_next()
            if topic in TYPES:
                w.write(topic,raw,stamp)
    finally:
        w.close()
    inspect(dest/'bag',dest)
    print(dest/'bag')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    subs=p.add_subparsers(dest='cmd',required=True)
    rec=subs.add_parser('capture')
    rec.add_argument('--live42',action='store_true',required=True)
    rec.add_argument('power',choices=['psu','battery'])
    rec.add_argument('trial',choices=TRIALS)
    rec.add_argument('seconds',type=int)
    rec.add_argument('--note',required=True)
    check=subs.add_parser('analyze')
    check.add_argument('bag',type=Path)
    check.add_argument('trial',choices=TRIALS)
    check.add_argument('--distance',type=float)
    subs.add_parser('rehearse').add_argument('bag',type=Path)
    args=p.parse_args()
    {'capture':capture,'analyze':analyze,'rehearse':rehearse}[args.cmd](args)
