"""No graph, no hardware. Test live command construction with a stubbed subprocess."""
from argparse import Namespace,ArgumentTypeError
import pytest
import guide

ENV=dict(ROS_DOMAIN_ID='42',ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')

def options(**changes):
    defaults=dict(step='practice',power='psu',ready='isolated',live42=True)
    return Namespace(**(defaults|changes))

def test_live_guard():
    guide.live_check(options(),ENV)
    for k in ENV:
        with pytest.raises(ValueError):
            guide.live_check(options(),ENV|{k:''})
    for key in ('CYCLONEDDS_URI','ROS_STATIC_PEERS','ROS_DISCOVERY_SERVER','ROS_LOCALHOST_ONLY','ROS_SUPER_CLIENT'):
        with pytest.raises(ValueError):
            guide.live_check(options(),ENV|{key:'set'})
    for changes in [dict(live42=False),dict(step='ccw'),dict(step='ccw',power='battery'),
                    dict(step='startup',power='battery',ready='commissioned')]:
        with pytest.raises(ValueError):
            guide.live_check(options(**changes),ENV)
    guide.live_check(options(step='ccw',power='battery',ready='commissioned'),ENV)
    guide.live_check(options(step='creep',power='battery',ready='fixture'),ENV)

def test_exclusive(tmp_path,monkeypatch):
    monkeypatch.setattr(guide,'ROOT',tmp_path)
    with guide.exclusive():
        with pytest.raises(RuntimeError),guide.exclusive():
            pass
    with guide.exclusive():
        pass
    for key in ['../test','-id','a/b','', 'two words']:
        with pytest.raises(ArgumentTypeError):
            guide.run_id(key)

def test_evidence(tmp_path,monkeypatch):
    import trial_sheet
    row=dict(kind='physical',trial='parked',duration_s=55,power='psu',thermal='cold',
             analysis='/dummy',first_imu_ns=123,settled_windows_s=[],surface='desk',
             speed='stationary',reference={},motion=[],trajectory='')
    guide.write(tmp_path/'sheet.json',row)
    monkeypatch.setattr(trial_sheet,'draft',lambda _:row)
    args=Namespace(still=True,motion=None,source='fixture',trajectory=None,angle=None,
                   angle_unc=None,forward=None,lateral=None,xy_unc=None)
    guide.attach(tmp_path,args)
    first=guide.current_sheet(tmp_path)
    assert guide.read(first)['motion']==[[0,55,'still']]
    assert guide.read(first)['reference']=={}
    args.angle_unc=.4
    guide.attach(tmp_path,args)
    valid=guide.current_sheet(tmp_path)
    assert guide.read(valid)['reference']['change_deg']==0
    args.angle_unc=-.4
    with pytest.raises(ValueError):
        guide.attach(tmp_path,args)
    assert guide.current_sheet(tmp_path)==valid
    assert guide.read(first)['reference']=={}
    assert guide.read(tmp_path/'sheet.json')==row

def test_cues():
    assert 'still' in guide.cue('parked',0,60)
    assert 'fixture' in guide.cue('startup',15,90)
    assert 'stationary' in guide.cue('ccw',75,90)
    assert 'safe' in guide.cue('ccw',15,90)

@pytest.mark.parametrize('mode',['ok','silence','quality','mismatch'])
def test_capture_protocol(mode,tmp_path,monkeypatch):
    monkeypatch.setattr(guide,'DATA',tmp_path)
    session=tmp_path/'field'/'stub'
    session.mkdir(parents=True)
    meta=dict(kind='physical',id='check',power='psu',trial='parked',seconds=60,note='test')
    guide.write(tmp_path/'run.json',meta)
    guide.write(session/'trial.json',meta|dict(seconds=90 if mode=='mismatch' else 60))
    guide.write(session/'quality.json',{'pass':mode!='quality','hashes':{'x':'fake'}})
    def stub(folder,stage,cmd,callback):
        assert cmd==['bash','field.bash','record','--live42','psu','parked','60','--note','check test']
        callback('Session '+str(session))
        callback('Streams present. Timer begins.')
        callback('0 s {}')
        if mode=='silence':
            raise RuntimeError('Sensor silence')
        callback('60 s {}')
    monkeypatch.setattr(guide,'stream',stub)
    if mode=='ok':
        guide.acquire(tmp_path,meta)
        assert guide.read(tmp_path/'verified.json')['bag']==str(session/'bag')
        with pytest.raises(ValueError,match='bag changed'):
            guide.analyze(tmp_path)
    else:
        with pytest.raises((ValueError,RuntimeError)):
            guide.acquire(tmp_path,meta)
        assert not (tmp_path/'verified.json').exists()

def test_resume_never_records(tmp_path,monkeypatch):
    folder=tmp_path/'runs'/'attempt'
    folder.mkdir(parents=True)
    monkeypatch.setattr(guide,'ROOT',tmp_path)
    monkeypatch.setattr(guide,'preflight',lambda:None)
    monkeypatch.setattr(guide.sys,'argv',['guide.py','resume','attempt'])
    monkeypatch.setattr(guide,'acquire',lambda *a:pytest.fail('recaptured'))
    with pytest.raises(ValueError,match='No completed capture'):
        guide.main()
    guide.write(folder/'verified.json',{})
    events=[]
    monkeypatch.setattr(guide,'analyze',lambda x:events.append('analysis'))
    monkeypatch.setattr(guide,'compare',lambda x:events.append('report'))
    guide.main()
    assert events==['analysis','report']
    guide.write(folder/'sheet.json',{})
    guide.main()
    assert events==['analysis','report','report']

@pytest.mark.parametrize('step,seconds',[('hand',60),('hand-slow',120)])
def test_hand_turn_needs_isolation(step,seconds):
    assert guide.PLAN[step][:2]==('hand',seconds)
    for power in ('psu','battery'):
        guide.live_check(options(step=step,power=power),ENV)
        for ready in ('fixture','commissioned'):
            with pytest.raises(ValueError,match='isolated'):
                guide.live_check(options(step=step,power=power,ready=ready),ENV)
    with pytest.raises(ValueError):
        guide.live_check(options(step=step,live42=False),ENV)

def test_driven_turns_still_need_commissioning():
    for step in ('cw','ccw','straight','loop'):
        for ready in ('isolated','fixture'):
            with pytest.raises(ValueError,match='commissioned'):
                guide.live_check(options(step=step,power='battery',ready=ready),ENV)
        with pytest.raises(ValueError,match='PSU'):
            guide.live_check(options(step=step,ready='commissioned'),ENV)

def test_hand_cues():
    for seconds in (60,120):
        said={t:guide.cue('hand',t,seconds) for t in range(seconds+1)}
        assert [t for t in said if said[t]]==[0,15,seconds-25,seconds-15,seconds]
        assert 'Turn' in said[15] and 'let go' in said[seconds-25] and 'Hands off' in said[seconds-15]

def test_hand_evidence(tmp_path,monkeypatch):
    import trial_sheet
    row=dict(kind='physical',trial='hand',duration_s=60,power='psu',thermal='warm',
             analysis='/dummy',first_imu_ns=123,settled_windows_s=[],surface='floor',
             speed='by hand',reference={},motion=[],trajectory='')
    guide.write(tmp_path/'sheet.json',row)
    monkeypatch.setattr(trial_sheet,'draft',lambda _:row)
    def attach(**changes):
        guide.attach(tmp_path,Namespace(**(dict(still=False,motion=None,source='tape corner',trajectory=None,
            angle=90.,angle_unc=.5,forward=None,lateral=None,xy_unc=None)|changes)))
    for bad in (dict(still=True),dict(angle=0.),dict(angle_unc=None)):
        with pytest.raises(ValueError):
            attach(**bad)
    assert guide.current_sheet(tmp_path)==tmp_path/'sheet.json'
    attach(angle=-90.,motion='[[0,15,"still"],[15,35,"moving"],[45,60,"still"]]')
    saved=guide.read(guide.current_sheet(tmp_path))
    assert saved['reference']=={'source':'tape corner','change_deg':-90.,'uncertainty_deg':.5}

def test_limited_drive_is_separate():
    assert guide.PLAN['map-drive'][0]=='drive'
    guide.live_check(options(step='map-drive',power='battery',ready='limited'),ENV)
    for ready in ('isolated','fixture','commissioned'):
        with pytest.raises(ValueError,match='limited'):
            guide.live_check(options(step='map-drive',power='battery',ready=ready),ENV)
    guide.live_check(options(step='map-drive',power='psu',ready='limited'),ENV)
    for step in guide.PLAN:
        if step!='map-drive':
            with pytest.raises(ValueError):
                guide.live_check(options(step=step,power='battery',ready='limited'),ENV)
