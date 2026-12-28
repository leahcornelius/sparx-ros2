"""Finite isolated ROS replay. Cached RF2O by exact scan stamp. No TF broadcast."""
from pathlib import Path
from collections import deque
import secrets
import time
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import serialize_message
from geometry_msgs.msg import PoseStamped
from field import (offline, writer, inspect, TYPES, IMU, QoSProfile, ReliabilityPolicy,
                   DurabilityPolicy, read_bag, stamp_ns, Time, rotate, save, read_csv)
from replay_slam import isolate
from buffered import Filter,query

def qos(topic):
    static=topic=='/tf_static'
    return QoSProfile(depth=100 if static else 500,
        reliability=ReliabilityPolicy.RELIABLE if static else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if static else DurabilityPolicy.VOLATILE)

class Lab(Node):
    def __init__(self,ns,origin,rot,poses):
        super().__init__('midpoint_lab',namespace=ns)
        self.origin,self.rot,self.poses=origin,rot,poses
        self.f=Filter()
        self.queue={}
        self.pending=deque()
        self.closed=-np.inf
        self.discard=0
        self.status=[]
        self.last={}
        self.stale=set()
        self.alerts=[]
        self.pub=self.create_publisher(PoseStamped,'estimate',100)
        for key,callback in [(IMU,self.imu),('/scan',self.scan)]:
            self.create_subscription(TYPES[key][0],key[1:],callback,qos(key))
        self.create_timer(.005,self.tick)

    def imu(self,msg):
        t=(stamp_ns(msg.header)-self.origin)*1e-9
        if t<=self.closed or t in self.queue:
            self.discard+=1
            return
        if len(self.queue)>=1600:
            raise RuntimeError('Scan stream stalled')
        self.last['imu']=time.monotonic()
        self.queue[t]=msg

    def scan(self,msg):
        stamp=stamp_ns(msg.header)
        self.last['scan']=time.monotonic()
        if stamp not in self.poses:
            return
        q=query((stamp-self.origin)*1e-9,(len(msg.ranges)-1)*msg.time_increment,True)
        if q<=(self.pending[-1][0] if self.pending else self.closed):
            self.discard+=1
            return
        self.pending.append((q,msg.header.stamp,self.poses[stamp],time.monotonic()+.020))

    def tick(self):
        now=time.monotonic()
        for key,limit in [('imu',.025),('scan',.25)]:
            if key in self.last:
                expired=now-self.last[key]>limit
                if expired!=(key in self.stale):
                    self.alerts.append((key,'stale' if expired else 'resumed',now))
                    (self.stale.add if expired else self.stale.discard)(key)
        while self.pending and self.pending[0][3]<=now:
            q,stamp,p,_=self.pending.popleft()
            ts=sorted(t for t in self.queue if t<=q)
            if ts:
                msgs=[self.queue.pop(t) for t in ts]
                def mounted(attr):
                    vs=[getattr(m,attr) for m in msgs]
                    return rotate(self.rot,np.array([(v.x,v.y,v.z) for v in vs]))
                for t,g,a in zip(ts,mounted('angular_velocity'),mounted('linear_acceleration')):
                    self.f.imu(t,g,a)
            self.closed=q
            path,mode=self.f.scan(q,p)
            self.status.append((q,mode))
            if path is None:
                continue
            msg=PoseStamped()
            msg.header.stamp=stamp
            msg.header.frame_id='lab_odom'
            msg.pose.position.x,msg.pose.position.y=map(float,path[:2])
            msg.pose.orientation.z=float(np.sin(path[2]/2))
            msg.pose.orientation.w=float(np.cos(path[2]/2))
            self.pub.publish(msg)

def main(out,sid):
    offline()
    out.mkdir()
    isolate(out)
    root=Path.home()/'sparx-data'
    records,tf=read_bag(next((root/'bags').glob('*-'+sid)))
    origin=stamp_ns(records[IMU][0][1].header)
    rot=tf.lookup_transform('base_footprint',records[IMU][0][1].header.frame_id,Time()).transform.rotation
    with np.load(root/'analysis/v3'/sid/'tracks/inputs.npz') as data:
        poses=dict(zip(data['stamps'],data['pose']))
    stamps,ref=read_csv(out.parent/sid/'tracks/mid_strict.csv')
    ns='/sparx_lab_'+secrets.token_hex(5)
    rclpy.init(args=[],domain_id=71)
    ex=SingleThreadedExecutor()
    source=Node('source',namespace=ns)
    ex.add_node(source)
    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            ex.spin_once(timeout_sec=max(0,end-time.monotonic()))
    def check():
        if any(space!=ns for _,space in source.get_node_names_and_namespaces()):
            raise RuntimeError('Other nodes on 71')
    w=writer(out/'bag')
    counts=dict.fromkeys(TYPES,0)
    received=[]
    def capture(key,raw):
        i=counts[key]
        r,msg=records[key][i]
        if raw!=serialize_message(msg):
            raise RuntimeError('Payload mismatch '+key)
        w.write(key,raw,r)
        counts[key]+=1
    try:
        pump(.6)
        check()
        pubs={k:source.create_publisher(v[0],k[1:],qos(k)) for k,v in TYPES.items()}
        for _,msg in records['/tf_static']:
            pubs['/tf_static'].publish(msg)
        lab=Lab(ns,origin,rot,poses)
        ex.add_node(lab)
        for key,(cls,_) in TYPES.items():
            source.create_subscription(cls,key[1:],lambda raw,k=key:capture(k,raw),qos(key),raw=True)
        source.create_subscription(PoseStamped,'estimate',received.append,100)
        pump(1)
        check()
        if counts['/tf_static']!=len(records['/tf_static']) or any(pubs[k].get_subscription_count()!=2 for k in [IMU,'/scan']):
            raise RuntimeError('Discovery or transient history failed')
        events=sorted([(r,k,i) for k in [IMU,'/scan'] for i,(r,_) in enumerate(records[k])])
        start=time.monotonic()
        for n,(r,key,i) in enumerate(events):
            pump(start+(r-events[0][0])*1e-9-time.monotonic())
            if n%500==0:
                check()
            pubs[key].publish(records[key][i][1])
        pump(.12)
        check()
        save(out/'transport.json',dict(counts=counts,poses=len(received),discard=lab.discard,
            alerts=lab.alerts,status=lab.status,events=lab.f.events))
    finally:
        w.close()
        for node in ex.get_nodes():
            node.destroy_node()
        ex.shutdown()
        rclpy.shutdown()
    inspect(out/'bag',out)
    if any(counts[k]!=len(records[k]) for k in counts):
        raise RuntimeError('Missing sensor messages')
    np.testing.assert_array_equal([stamp_ns(m.header) for m in received],stamps)
    def xyz(m):
        p=m.pose
        return [p.position.x,p.position.y,2*np.arctan2(p.orientation.z,p.orientation.w)]
    err=np.abs(np.array([xyz(m) for m in received])-ref)
    save(out/'comparison.json',dict(max_abs_xy_yaw=err.max(axis=0).tolist()))
    np.testing.assert_allclose(err,0,atol=1e-9)

if __name__=='__main__':
    main(Path(sys.argv[1]),sys.argv[2])
