import json
from types import SimpleNamespace

import numpy as np
import pytest
import field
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


class Sensors:
    """Stands in for ROS. Each spin moves the clock 1 ms and delivers what is due: 200 IMU samples and 10 sweeps a second."""
    def __init__(self, monkeypatch, silent=()):
        from geometry_msgs.msg import TransformStamped
        from rclpy.serialization import serialize_message
        self.t, self.calls, self.sent, self.silent = 0, {}, dict.fromkeys(TYPES, 0), silent
        tf = TYPES['/tf_static'][0](transforms=[TransformStamped(child_frame_id=c) for c in ('imu', 'laser')])
        for tr in tf.transforms:
            tr.header.frame_id = 'base_footprint'
        def message(topic):
            if topic == '/tf_static':
                return serialize_message(tf)
            msg = TYPES[topic][0]()
            msg.header.frame_id = 'imu' if topic == IMU else 'laser'
            ns = 10**18+self.t*10**6
            msg.header.stamp.sec, msg.header.stamp.nanosec = ns//10**9, ns % 10**9
            if topic == '/scan':
                msg.ranges, msg.time_increment = [1.]*11, .01
            return serialize_message(msg)

        def spin(node, timeout_sec):
            self.t += 1
            for topic, every, first in (('/tf_static', 10**9, 1), (IMU, 5, 2), ('/scan', 100, 3)):
                if self.t % every == first % every and not any(a <= self.t < b for k, a, b in self.silent if k == topic):
                    self.calls[topic](message(topic), {})
                    self.sent[topic] += 1
        node = SimpleNamespace(create_subscription=lambda cls, topic, call, qos, raw: self.calls.setdefault(topic, call)
                               and SimpleNamespace(get_publisher_count=lambda: 1), destroy_node=lambda: None)
        monkeypatch.setattr(field, 'rclpy', SimpleNamespace(init=lambda **k: None, create_node=lambda *a, **k: node, ok=lambda: True,
                                                            spin_once=spin, try_shutdown=lambda: None))
        clock = lambda: 100+self.t/1000
        monkeypatch.setattr(field, 'time', SimpleNamespace(monotonic=clock, monotonic_ns=lambda: int(clock()*1e9),
                                                           time_ns=lambda: 10**18+self.t*10**6))


def record(tmp_path, seconds, split):
    parts = [tmp_path/'a-drive']
    parts[0].mkdir()
    def another():
        parts.append(tmp_path/f'a-drive-part{len(parts)+1:02d}')
        parts[-1].mkdir()
        return parts[-1]
    return parts, field.collect(parts[0], seconds, 71, split=split, another=another)


def headers(parts, topic):
    return [[field.stamp_ns(msg.header) for _, msg in field.read_bag(p/'bag')[0][topic]] for p in parts]


def test_no_sample_is_lost_or_doubled_between_parts(tmp_path, monkeypatch):
    s = Sensors(monkeypatch)
    parts, (ready, elapsed, monitor) = record(tmp_path, 125, 40)
    assert len(parts) == 4 and 4 < elapsed < 6 and not monitor.failed
    for topic, step in ((IMU, 5), ('/scan', 100)):
        every = [t for part in headers(parts, topic) for t in part]
        assert len(every) == s.sent[topic] and set(np.diff(every)) == {step*10**6}
    for p in parts[:3]:  # Each full part passes the usual checks by itself, with its own copy of the mountings.
        field.inspect(p/'bag', p)
    assert {f.name for f in parts[1].iterdir()} == {'bag', 'arrivals.csv', 'health.csv', 'counts.json', 'delivery.json', 'quality.json'}
    with pytest.raises(ValueError):
        field.inspect(parts[3]/'bag', parts[3])  # The 30 s rule still stands.


def test_silence_across_a_join_is_not_hidden(tmp_path, monkeypatch):
    # The laser stops 0.6 s before the 40 s join and comes back 0.6 s after it. Neither part sees over a second alone.
    Sensors(monkeypatch, silent=[('/scan', 40200, 41400)])
    parts, _ = record(tmp_path, 100, 40)
    failed = [json.loads((p/'delivery.json').read_text())['silence_failed'] for p in parts]
    assert failed == [False, True, False]


def test_one_part_unless_asked(tmp_path, monkeypatch):
    Sensors(monkeypatch)
    parts, (_, elapsed, _) = record(tmp_path, 60, None)
    assert len(parts) == 1 and elapsed >= 60


def test_free_space_counts_the_windows_drive_too(tmp_path, monkeypatch):
    sizes = {str(tmp_path): 900, '/mnt/c': 7}
    monkeypatch.setattr(field.shutil, 'disk_usage', lambda p: SimpleNamespace(free=sizes[str(p)]))
    monkeypatch.setattr(field.Path, 'is_mount', lambda p: True)
    assert field.free(tmp_path) == 7
    monkeypatch.setattr(field.Path, 'is_mount', lambda p: False)
    assert field.free(tmp_path) == 900
