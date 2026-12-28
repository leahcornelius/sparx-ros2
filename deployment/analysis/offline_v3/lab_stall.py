"""Loopback rehearsal of the recorder with one injected stall. Domain 71 only, no robot data.

driver     the fake camera keeps measuring but publishes late, in a burst
missing    the fake camera skips measurements for the same period
"""
import multiprocessing as mp
from pathlib import Path
import sys
import time

SECONDS,AT,HOLD=8,4.,1.2


def publish(mode,done):
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import Imu,LaserScan
    from tf2_msgs.msg import TFMessage
    from field import IMU
    rclpy.init(args=[],domain_id=71)
    n=rclpy.create_node('fake_sensors',enable_rosout=False,start_parameter_services=False)
    imu=n.create_publisher(Imu,IMU,500)
    scan=n.create_publisher(LaserScan,'/scan',10)
    tf=n.create_publisher(TFMessage,'/tf_static',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    m=TFMessage()
    for frame in ('imu','laser'):
        t=TransformStamped()
        t.header.frame_id,t.child_frame_id='base_footprint',frame
        t.transform.rotation.w=1.
        m.transforms.append(t)
    tf.publish(m)
    def stamped(cls,frame,ns):
        x=cls()
        x.header.frame_id=frame
        x.header.stamp.sec,x.header.stamp.nanosec=divmod(ns,10**9)
        return x
    while imu.get_subscription_count()==0 and not done.is_set():
        time.sleep(.02)
    start=time.monotonic()
    k=0
    held=[]
    while not done.is_set():
        t=k*.005
        time.sleep(max(0,start+t-time.monotonic()))
        ns=time.time_ns()
        stalled=AT<=t<AT+HOLD
        x=stamped(Imu,'imu',ns)
        if stalled and mode=='driver':
            held.append(x)
        elif not stalled:
            for old in held:
                imu.publish(old)
            held=[]
            imu.publish(x)
        if k%20==0:
            s=stamped(LaserScan,'laser',ns)
            s.ranges=[1.]*200  # One packet. Fragmented scans were lost intermittently on this loopback setup.
            s.time_increment=.1/200
            scan.publish(s)
        k+=1
    rclpy.shutdown()


def main(mode):
    import json
    from field import offline,collect,ROOT
    from stall_report import load,stalls,health
    offline()
    out=ROOT/'analysis'/f'lab-stall-{mode}-{time.time_ns()}'
    out.mkdir()
    done=mp.Event()
    p=mp.Process(target=publish,args=(mode,done))
    p.start()
    try:
        ready,elapsed,monitor=collect(out,SECONDS,71)
    finally:
        done.set()
        p.join(5)
        if p.is_alive():
            p.terminate()
    assert ready and elapsed>=SECONDS and monitor.failed
    found=stalls(load(out/'arrivals.csv'))
    print(out,json.dumps(dict(stalls=found,health=health(out/'health.csv')),indent=1))
    assert len(found)==1
    assert found[0]['held_at']==('on_robot' if mode=='driver' else 'not delayed, samples missing')
    assert found[0]['other_topics']['/scan']>=10
    print('PASS',mode)


if __name__=='__main__':
    mp.set_start_method('spawn')
    main(sys.argv[1])
