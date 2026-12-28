import numpy as np
import pytest
import shadow_odom
from buffered import query, run
from shadow_core import Core, Pacer
from test_buffered import inputs
from test_guide import ENV

SWEEP=.1

def feed(core,u,g,a,t,p,sweep=None,late=None):
    """Stream recorded-style data in arrival order. Scans arrive as the sweep ends, poses 10 ms later."""
    events=[(x+.004 if late is None else late(x),0,i) for i,x in enumerate(u)]
    events+=[(x+SWEEP+.002,1,i) for i,x in enumerate(t)]+[(x+SWEEP+.012,2,i) for i,x in enumerate(t)]
    out=[]
    ns=lambda x:int(round(x*1e9))
    ok={}
    for now,kind,i in sorted(events):
        if kind==0:
            core.imu(ns(u[i]),g[i],a[i])
        elif kind==1:
            ok[i]=core.scan(ns(t[i]),SWEEP if sweep is None else sweep[i],now)
        elif ok[i]:
            core.laser(ns(t[i]),p[i])
        out+=core.poll(now)
    return out+core.poll(np.inf)

def test_stream_equals_batch_through_a_wrap():
    u,g,a,t,p=inputs()
    p[:,2]=np.linspace(0,5,len(t))*(t>9)
    wrapped=p.copy()
    wrapped[:,2]=(p[:,2]+np.pi)%(2*np.pi)-np.pi
    out=feed(Core(),u,g,a,t,wrapped)
    k=len(out)
    q=np.array([query(x,SWEEP,True) for x in t])
    batch=run(u,g,a,q,p,'adapt')[0]
    np.testing.assert_allclose([o.pose for o in out],batch[:k],atol=1e-9)
    assert k==len(t) and out[-1].source=='gyro' and out[-1].calibrated and out[0].source=='laser'

def test_laser_gap_before_lock_restarts():
    u,g,a,t,p=inputs()
    keep=(t<3)|(t>3.25)
    out=feed(Core(),u,g,a,t[keep],p[keep])
    assert [o.source for o in out].count('restart')==1 and out[-1].epoch==1
    assert out[-1].source=='gyro' and np.isfinite([o.pose for o in out]).all()

def test_double_gap_keeps_calibration():
    u,g,a,t,p=inputs()
    ku,kt=(u<9)|(u>10),(t<9.3)|(t>9.6)
    out=feed(Core(),u[ku],g[ku],a[ku],t[kt],p[kt])
    i=[o.source for o in out].index('restart')
    assert all(o.calibrated for o in out[i:]) and out[-1].source=='gyro'
    assert out[i].yaw_var==0 and out[-1].yaw_var>0

def test_long_sweep_is_skipped():
    u,g,a,t,p=inputs()
    sweep=np.full(len(t),SWEEP)
    sweep[100]=.198
    c=Core()
    out=feed(c,u,g,a,t,p,sweep)
    assert c.count['long_sweep']==1 and len(out)==len(t)-1 and out[-1].epoch==0

def test_late_imu_falls_back_then_returns():
    u,g,a,t,p=inputs()
    c=Core()
    out=feed(c,u,g,a,t,p,late=lambda x: 11.2+x*1e-6 if 10<=x<11 else x+.004)
    states=[o.source for o in out]
    assert 'laser' in states[95:115] and states[-1]=='gyro' and 100<c.count['imu_late']<=200
    assert len(c.late)==c.count['imu_late']

def test_bad_values_are_dropped():
    c=Core()
    c.imu(10**9,[np.nan,0,0],[0,0,9.8])
    assert not c.queue and c.count['imu_bad']==1
    assert c.scan(2*10**9,.1,0) and not c.scan(2*10**9,.1,0) and not c.scan(3*10**9,np.nan,0)
    c.laser(2*10**9,(0,np.inf,0))
    c.laser(5*10**9,(0,0,0))
    assert c.count['laser_bad']==1 and c.count['laser_unmatched']==1 and not c.poll(np.inf)
    for i in range(2000):
        c.imu(10**9+i*5_000_000,[0,0,0],[0,0,9.8])
    assert len(c.queue)==1600

def test_bunched_scans_go_one_at_a_time():
    p=Pacer()
    for i in range(3):
        p.add(i,f'scan{i}')
    assert p.next(0)==(0,'scan0') and p.next(.01) is None
    assert p.next(.07)==(1,'scan1')          # the first scan never gets an answer
    p.answered(0)
    assert p.next(.08) is None               # a stale answer does not count
    p.answered(1)
    assert p.next(.08)==(2,'scan2') and p.next(1) is None
    for i in range(150):
        p.add(10+i,None)
    assert p.dropped==50 and p.next(2)[0]==60

def test_live_needs_everything(monkeypatch):
    good=['--live42','--ready','isolated','--owner-approved','yes, 45 minutes','--minutes','45']
    def never(*a,**k):
        raise AssertionError('Must not start')
    monkeypatch.setattr(shadow_odom.rclpy,'init',never)
    for k in ENV:
        monkeypatch.delenv(k,raising=False)
    with pytest.raises(ValueError):
        shadow_odom.live(good)
    for missing in (['--live42'],['--ready','isolated'],['--owner-approved','yes, 45 minutes']):
        cut=[x for x in good if x not in missing]
        with pytest.raises(SystemExit):
            shadow_odom.live(cut)
    for k,v in ENV.items():
        monkeypatch.setenv(k,v)
    for k in ('CYCLONEDDS_URI','ROS_STATIC_PEERS','ROS_DISCOVERY_SERVER','ROS_LOCALHOST_ONLY','ROS_SUPER_CLIENT'):
        monkeypatch.delenv(k,raising=False)
    with pytest.raises(ValueError):
        shadow_odom.live(good[:-1]+['90'])
    with pytest.raises(ValueError):
        shadow_odom.live([x if x!='yes, 45 minutes' else ' ' for x in good])

def test_real_rf2o_mounting_error_is_fatal(tmp_path,monkeypatch):
    """Positive control. The real program must report a missing mounting in a form the node treats as fatal."""
    import rclpy,secrets,time
    from sensor_msgs.msg import LaserScan
    from field import offline
    from replay_slam import isolate
    if not shadow_odom.RF2O.exists():
        pytest.skip('RF2O not built')
    try:
        offline()
    except RuntimeError:
        pytest.skip('Needs offline_env.bash')
    import os
    for k in ('CYCLONEDDS_URI','ROS_LOG_DIR'):
        monkeypatch.setenv(k,os.environ.get(k,''))
    isolate(tmp_path)
    out=tmp_path/'node'
    out.mkdir()
    ns='/sparx_lab_'+secrets.token_hex(4)
    rclpy.init(args=[],domain_id=71)
    try:
        node=shadow_odom.Shadow(out,ns,ns+'/fusion')
        node.start_rf2o()
        end=time.monotonic()+8
        scan=LaserScan(angle_min=-3.1,angle_max=3.1,angle_increment=6.2/359,range_min=.05,range_max=12.,ranges=[1.]*360)
        scan.header.frame_id='laser_frame'
        while node.error is None and time.monotonic()<end:
            if node.relay.get_subscription_count():
                node.relay.publish(scan)
            rclpy.spin_once(node,timeout_sec=.05)
        assert node.error and 'lookupTransform' in node.error
        node.close()
        assert node.child.poll() is not None
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
