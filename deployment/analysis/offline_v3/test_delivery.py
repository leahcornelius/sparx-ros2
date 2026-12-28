from field import Delivery, IMU


def test_silence_persists_after_recovery():
    d=Delivery()
    d.sample(IMU,0,0)
    d.sample('/scan',.8,800000000)
    d.check(1.1)
    d.check(1.2)
    d.sample(IMU,1.3,5000000)
    assert d.failed and not d.stale
    assert [r['event'] for r in d.events]==['silence','gap','resumed']
    assert d.peak[IMU]==dict(header_ms=5,arrival_ms=1300)


def test_header_and_arrival_are_independent():
    d=Delivery()
    d.sample('/scan',0,0)
    d.sample('/scan',.3,100000000)
    d.sample('/scan',.31,400000000)
    assert len(d.events)==2 and not d.failed
    assert d.events[0]['header_ms']==100
    assert d.events[1]['arrival_ms']<11


def test_silence_without_spin():
    d=Delivery()
    d.sample(IMU,0,0)
    d.sample(IMU,1.1,1100000000)
    assert d.failed


def test_report_below_rejection_limit():
    d=Delivery()
    d.sample('/scan',0,0)
    d.sample('/scan',.2,199000000)
    assert d.events[0]['header_ms']==199 and not d.failed
