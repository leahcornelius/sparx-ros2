"""Finite read-only ROS sensor timing probe. No payloads saved."""
import os, time, csv, sys
from pathlib import Path
import rclpy
from sensor_msgs.msg import Imu, LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy

def main():
    if (sys.argv[1:] != ['--live42'] or os.getenv('ROS_DOMAIN_ID')!='42'
        or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='SUBNET'
        or os.getenv('RMW_IMPLEMENTATION')!='rmw_cyclonedds_cpp'
        or any(os.getenv(k) for k in ('CYCLONEDDS_URI','ROS_STATIC_PEERS','ROS_DISCOVERY_SERVER','ROS_LOCALHOST_ONLY'))):
        raise RuntimeError('Wrong environment')
    out=Path.home()/'sparx-data/analysis'/('delivery-'+str(time.time_ns()))
    out.mkdir()
    print(out,flush=True)
    rclpy.init(args=[],domain_id=42)
    n=rclpy.create_node('sparx_delivery_watch',enable_rosout=False,start_parameter_services=False)
    try:
        with (out/'samples.csv').open('x') as f,(out/'health.csv').open('x') as h:
            w=csv.writer(f)
            w.writerow(['sensor','mono','wall','header','source','received','seq','gid'])
            health=csv.writer(h)
            health.writerow(['mono','imu_pubs','scan_pubs','max_loop_ns'])
            def callback(label):
                def sample(m,info):
                    t=m.header.stamp
                    w.writerow([label,time.monotonic_ns(),time.time_ns(),t.sec*10**9+t.nanosec,
                                info.get('source_timestamp'),info.get('received_timestamp'),
                                info.get('publication_sequence_number'),bytes(info.get('publisher_gid',[])).hex()])
                return sample
            subs=[n.create_subscription(cls,topic,callback(label),QoSProfile(depth=500,reliability=ReliabilityPolicy.BEST_EFFORT))
                  for label,cls,topic in [('imu',Imu,'/camera/gyro_accel/sample'),('scan',LaserScan,'/scan')]]
            start=prev=last=time.monotonic_ns()
            peak=0
            while prev-start<150*10**9:
                rclpy.spin_once(n,timeout_sec=.01)
                now=time.monotonic_ns()
                peak=max(peak,now-prev)
                prev=now
                if now-last>=250000000:
                    health.writerow([now,*[s.get_publisher_count() for s in subs],peak])
                    last=now
                    peak=0
                    f.flush()
                    h.flush()
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
