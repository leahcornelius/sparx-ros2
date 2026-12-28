import numpy as np
import pytest
from fusion import estimate, track, integrated_intervals, combine
from diagnostics import gains


def test_body_increments_and_unwrap():
    p = np.array([[0,0,3.13],[1,0,3.15],[1,2,3.17]])
    np.testing.assert_allclose(track(p,p[:,2]),p)
    np.testing.assert_allclose(track(p,p[:,2]+np.pi/2)[:,:2],[[0,0],[0,1],[-2,1]],atol=1e-12)


def test_dropout():
    t = np.arange(201)/200
    ok = (t<.4)|(t>.72)
    t = t[ok]
    d,valid,_ = integrated_intervals(t,t*0+1,t*0,np.arange(11)/10)
    np.testing.assert_allclose(d[valid],.1)
    assert not valid[4:8].any()
    assert valid[8:].all()
    with pytest.raises(ValueError,match='Concurrent'):
        combine(np.array([1.]), d[:1], d[:1], valid[5:6], valid[:1])


def test_causal_prefix_and_slow_rotation():
    u = np.arange(3001)/200
    t = np.arange(1,150)/10
    rng = np.random.default_rng(30)
    g = rng.normal(0,.0005,(len(u),3))
    g[:,2] += .008 + (u>9)*.04
    a = rng.normal(0,.006,g.shape)+[0,0,9.81]
    p = np.c_[t*0,t*0,np.maximum(0,t-9)*.04]
    paths,cal = estimate(u,g,a,t,p)
    assert np.isfinite(cal['bias'][-1])
    assert abs(paths['candidate'][-1]-p[-1,2]) < .002
    for end in [4.,7.,11.]:
        sub,_ = estimate(u[u<=end],g[u<=end],a[u<=end],t[t<=end],p[t<=end])
        for k in paths:
            np.testing.assert_allclose(sub[k],paths[k][t<=end],atol=1e-12)


def test_model_and_outlier_bound():
    assert .997 < gains(2,1)['gyro_gain'] < .999
    arr = np.array([.1])
    v = combine(arr, arr*20, arr, arr>0, arr<0)
    assert 0 < v['candidate'][0]-.1 <= np.deg2rad(.051)
