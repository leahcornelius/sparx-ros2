import numpy as np
import pytest
from buffered import run,query,Filter
from cohort import classify,aggregate,errors
from lab_node import Lab
from types import SimpleNamespace
from sensor_msgs.msg import Imu
from gap_control import partial
from reference import compare,load_reference

def test_independent_reference(tmp_path):
    t=np.arange(0,4,.1)
    p=np.column_stack([t,t*0,t*2])
    f=tmp_path/'truth.csv'
    np.savetxt(f,np.column_stack([t,t*0+3,t+2,np.degrees(t*2)+90]),delimiter=',',
               comments='',header='t_s,x_m,y_m,yaw_unwrapped_deg')
    ref=load_reference(f)
    result=compare(ref,t,p)
    for key in ['anchored','relative_1s']:
        assert result[key]['xy_rmse_m']<1e-12
        assert result[key]['yaw_rmse_deg']<1e-10
    p[-1,2]+=2*np.pi
    assert abs(compare(ref,t,p)['anchored']['signed_last_deg']-360)<1e-8
    assert compare(np.delete(ref,np.arange(10,20),axis=0),t,p)['supported']==30

def test_partial():
    u=np.arange(0,.11,.01)
    angle,frac=partial(u,np.ones_like(u),0,.1,0,.25)
    np.testing.assert_allclose([angle,frac],[.1,1])
    subset=(u<.031)|(u>.079)
    angle,frac=partial(u[subset],np.ones_like(u[subset]),0,.1,0,.25)
    np.testing.assert_allclose([angle,frac],[.175,.5])

def inputs():
    rng=np.random.default_rng(1)
    u=np.arange(0,15,.005)
    t=np.arange(.05,15,.1)
    g=rng.normal(0,.0003,(len(u),3))+[0,0,.008]
    a=rng.normal(0,.01,g.shape)+[0,0,9.81]
    return u,g,a,t,np.zeros((len(t),3))

def test_bounds():
    assert query(1,.12,True)==1.06
    for invalid in (0,-.1,.1201,np.nan):
        with pytest.raises(ValueError):
            query(1,invalid,True)
    f=Filter()
    f.imu(.2,np.zeros(3),np.zeros(3))
    with pytest.raises(ValueError):
        f.scan(.1,np.zeros(3))
    with pytest.raises(ValueError):
        f.imu(.2,np.zeros(3),np.zeros(3))

def test_prefix():
    u,g,a,t,p=inputs()
    path,m,info=run(u,g,a,t,p)
    g[u>8,2]+=1
    partial,_,short=run(u,g,a,t[:80],p[:80])
    np.testing.assert_array_equal(path[:80],partial)
    assert 5<=info['lock_s']<5.2
    assert short['events']==info['events'][:1]
    assert len(info['events'])==2
    assert len(run(u,g,a,t,p,'strict_lock')[2]['events'])==1

def test_gap_modes():
    u,g,a,t,p=inputs()
    keep=(u<8)|(u>9)
    scans=(t<8)|(t>9)
    path,m,_=run(u[keep],g[keep],a[keep],t,p)
    assert 'imu_gap' in m and m[-1]=='gyro' and np.isfinite(path).all()
    path,m,_=run(u,g,a,t[scans],p[scans])
    assert 'lidar_gap' in m and m[-1]=='gyro'
    path,m,_=run(u[keep],g[keep],a[keep],t[scans],p[scans])
    assert 'unobservable' in m and np.isnan(path[-1]).all()
    _,m,info=run(u,g,a,t,p,arrival=(u+.4*(~keep),t+.01))
    assert 'imu_gap' in m and info['late']>0

def test_out_of_order_delivery():
    receiver=SimpleNamespace(origin=0,closed=.05,queue={},discard=0,last={})
    for ms in [90,80,90,50,30]:
        msg=Imu()
        msg.header.stamp.nanosec=ms*1000000
        Lab.imu(receiver,msg)
    assert receiver.discard==3
    np.testing.assert_allclose(sorted(receiver.queue),[.08,.09])

def test_slow_and_still():
    u,g,a,t,p=inputs()
    p[:,2]=np.radians(t*.08)
    g[:,2]+=np.radians(.08)
    assert run(u,g,a,t,p,'strict')[2]['lock_s'] is None
    assert run(u,g,a,t,p,'adapt')[2]['lock_s'] is not None

def test_labels():
    assert classify([],[[0,8,'still']],10)['missed_initial_rest']
    d=classify([(5,0),(10,0)],[[0,4,'moving'],[4,10,'still']],12)
    assert d['lock_label']=='moving' and d['age_s']==2
    assert classify([(6,0)],[],9)['lock_label']=='unknown'
    with pytest.raises(ValueError):
        classify([],[[0,6,'moving'],[5,7,'still']],10)

def test_pairs():
    rows=[]
    for direction,temp,delta in [('cw','cold',-2),('ccw','cold',4),('cw','warm',1)]:
        angle=-359 if direction=='cw' else 358
        e=errors(dict(change_deg=angle+delta),dict(change_deg=angle,source='fixture',uncertainty_deg=.1))
        rows.append(dict(status='ok',trial=direction,meta=dict(power='test',surface='A',
            thermal=temp,speed='slow',pair='1'),results=dict(a=dict(eligible=True,errors=e))))
    result=aggregate(rows+[dict(status='excluded')])
    assert sorted(p['second_minus_first_abs_error'] for p in result['pairs'])==[-2,-1]
    assert len(result['groups'])==3
    with pytest.raises(ValueError):
        aggregate(rows+rows)
    assert errors({},None)=={}
    with pytest.raises(ValueError):
        errors({},dict(change_deg=1))
