import numpy as np
import pytest
from field import score, offline, TYPES, IMU


def test_domains(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID','42')
    with pytest.raises(RuntimeError):
        offline()
    assert set(TYPES)=={'/scan',IMU,'/tf_static'}


@pytest.mark.parametrize('trial,target',[('ccw',360),('cw',-360)])
def test_unwrapped_turn(trial,target):
    t=np.arange(0.,60.,.1)
    h=np.deg2rad(170+target*np.clip((t-16)/20,0,1))
    result=score(t,np.c_[0*t,0*t,h],trial)
    assert abs(result['nominal_error_deg'])<1e-8


def test_straight():
    t=np.arange(0.,60.,.1)
    y=np.clip((t-16)/10,0,2)
    result=score(t,np.c_[0*t,y,0*t+np.pi/2],'straight',2.)
    assert abs(result['along_error_m'])<1e-8
    assert abs(result['lateral_m'])<1e-8
