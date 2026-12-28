import numpy as np
import pytest
from buffered import run
from compare_sessions import blackout, gaps, laser_gap, restart, summary, turning
from test_buffered import inputs

def test_gaps():
    ns=np.array([0,5,10,40,45])*1_000_000
    assert gaps(ns,25)==[dict(at_s=.01,ms=30.)]
    assert gaps(ns,30)==[]

def test_summary():
    t=np.arange(0,60,.1)
    yaw=np.radians(np.where(t>30,2.,0.))
    modes=np.full(len(t),'gyro',dtype=object)
    modes[100:103]='imu_gap'
    s=summary(t,yaw,modes)
    assert s['change_deg']==pytest.approx(2) and s['worst_deg']==pytest.approx(2)
    assert s['fallback']==3 and s['fallback_s']==pytest.approx(.3)
    yaw[-1]=np.nan
    assert summary(t,yaw)['invalid']==1 and 'change_deg' not in summary(t,yaw)
    with pytest.raises(ValueError):
        summary(t[:80],yaw[:80])

def test_blackout_uses_laser_then_returns_to_gyro():
    u,g,a,t,p=inputs()
    p[(t>=9)&(t<10),2]=np.linspace(0,.01,((t>=9)&(t<10)).sum())
    p[t>=10,2]=.01
    whole=run(u,g,a,t,p,'adapt')[0]
    keep=blackout(u,9,1)
    path,modes,_=run(u[keep],g[keep],a[keep],t,p,'adapt')
    lost=modes=='imu_gap'
    assert 10<=lost.sum()<=12 and modes[-1]=='gyro' and np.isfinite(path).all()
    # The laser's own error during the stall is kept afterwards.
    assert (path-whole)[-1,2]==pytest.approx(.01,abs=2e-3)

def test_turning_includes_edges():
    t=np.arange(0,10,.1)
    yaw=np.radians(np.where(t>5,3.,0.))
    assert not turning(t,yaw,2,1) and turning(t,yaw,4.5,.4) and turning(t,yaw,5.2,.5)

def test_laser_gap_before_lock_is_permanent_until_restart():
    rng=np.random.default_rng(2)
    u=np.arange(0,45,.005)
    t=np.arange(.05,45,.1)
    g=rng.normal(0,.0003,(len(u),3))+[0,0,.008]
    a=rng.normal(0,.01,g.shape)+[0,0,9.81]
    p=np.zeros((len(t),3))
    lost=laser_gap(u,g,a,t,p)
    assert lost['before_lock']['lost']>400 and lost['inside_1s_imu_stall']['lost']>200
    assert lost['after_lock']['lost']==0
    keep=(t<3)|(t>=3.21)
    path=run(u,g,a,t[keep],p[keep],'adapt')[0]
    again=restart(t[keep],p[keep],u,g,a,path)
    assert again['header_adapt']['invalid']==0 and 5<=again['lock_after_s']<5.3
