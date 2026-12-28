import json
import pytest
import field
import guide
import soak
from test_guide import ENV
from test_stall import streams

ARGS=['--live42','--ready','isolated','--minutes','40','--note','test']


def fake(session,seconds,domain):
    assert (seconds,domain)==(2400,42)
    names=['mono_ns','wall_ns','header_ns','source_ns','received_ns']
    with (session/'arrivals.csv').open('x') as f:
        print('topic',*names,'seq',sep=',',file=f)
        for topic,rows in streams(on_robot=1).items():
            for r in rows:
                print(topic,*r,'',sep=',',file=f)
    (session/'health.csv').write_text('mono_ns,imu_pubs,scan_pubs,max_loop_ms,max_callback_ms\n1,1,1,20,1\n')
    raise RuntimeError('stopped early')


def test_guard_and_report(tmp_path,monkeypatch):
    monkeypatch.setattr(field,'ROOT',tmp_path)
    monkeypatch.setattr(guide,'ROOT',tmp_path/'guided')
    monkeypatch.setattr(field,'collect',fake)
    for k in list(guide.os.environ):
        if k.startswith(('ROS_','RMW_','CYCLONE')):
            monkeypatch.delenv(k)
    with pytest.raises(ValueError):
        soak.main(ARGS)
    assert not (tmp_path/'field').exists()
    for k,v in ENV.items():
        monkeypatch.setenv(k,v)
    with pytest.raises(ValueError):
        soak.main(ARGS[:4]+['90']+ARGS[5:])
    with pytest.raises(RuntimeError,match='stopped early'):
        soak.main(ARGS)
    out,=(tmp_path/'field').iterdir()
    report=json.loads((out/'stall-report.json').read_text())
    assert [s['held_at'] for s in report['stalls']]==['on_robot']
