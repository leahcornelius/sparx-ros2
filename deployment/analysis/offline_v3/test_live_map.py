"""Live map rules that need no sensors."""
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import zipfile
from types import SimpleNamespace

import numpy as np
import pytest

import live_map as m
import map_spin


def test_other_odometry_and_mapping_nodes_are_recognised():
    for name in ('slam_toolbox', 'CLaserOdometry2DNode', 'rf2o_laser_odometry', 'sparx_fusion_shadow', 'cartographer_node'):
        assert m.OTHERS.search(name.lower().replace('_node', '')), name
    for name in ('sparx_console', 'sllidar_node', 'camera', 'robot_state_publisher', 'sparx_monitor_sparxpi4_lidar'):
        assert not m.OTHERS.search(name.lower().replace('_node', '')), name


def test_saved_map_is_the_right_way_up(tmp_path):
    grid = np.full((3, 4), -1, np.int8)
    grid[0, 0], grid[2, 3], grid[1, 1] = 100, 0, 50
    info = SimpleNamespace(height=3, width=4, resolution=.05,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-1., y=-2.)))
    m.keep(SimpleNamespace(data=grid.ravel(), info=info), [0, 0, 0], tmp_path)
    head, size, top, pixels = (tmp_path/'map.pgm').read_bytes().split(b'\n', 3)
    image = np.frombuffer(pixels, np.uint8).reshape(3, 4)
    assert (head, size, top) == (b'P5', b'4 3', b'255')
    assert image[2, 0] == 0 and image[0, 3] == 254 and image[1, 1] == 205  # wall, free, unknown
    assert m.yaml.safe_load((tmp_path/'map.yaml').read_text())['origin'] == [-1., -2., 0.]


@pytest.mark.parametrize('turn', [-60., 60.])
def test_unsmear_restores_a_square_room(turn):
    """A C1 sweep of a square room taken while turning, last reading first."""
    n, w = 720, np.radians(turn)
    inc = 2*np.pi/(n-1)
    angle, after = -np.pi+np.arange(n)*inc, (n-1-np.arange(n))*.1/(n-1)
    room = lambda a: 2/np.maximum(abs(np.cos(a)), abs(np.sin(a)))
    scan = SimpleNamespace(ranges=room(angle+w*after), angle_min=-np.pi, angle_increment=inc, time_increment=.1/(n-1))
    still = SimpleNamespace(transform=SimpleNamespace(rotation=SimpleNamespace(x=0, y=0, z=0, w=1),
                                                      translation=SimpleNamespace(x=0, y=0)))
    poses = [(int(i*1e8), 0., 0., w*i*.1) for i in range(2)]
    def error(order):
        r = np.array(map_spin.unsmear([scan, scan], poses, still, order)[0].ranges)
        ok = np.isfinite(r)
        return np.median(abs(r-room(angle))[ok])
    assert error(-1) < .01 < error(1)


def room():
    grid = np.zeros((60, 90), np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = 100
    grid[20:26, 30:40] = grid[45:, 70:74] = 100
    return grid


def seen_from(grid, x, y, yaw, res=.05):
    a = np.arange(0, 2*np.pi, np.pi/180)
    r = np.arange(0, 6, .01)
    px, py = x+np.outer(np.cos(a+yaw), r), y+np.outer(np.sin(a+yaw), r)
    hit = grid[np.clip((py/res).astype(int), 0, 59), np.clip((px/res).astype(int), 0, 89)] == 100
    d = r[hit.argmax(axis=1)]
    return np.c_[d*np.cos(a), d*np.sin(a)]


def test_finds_its_place_with_no_guess_and_admits_when_it_cannot():
    import locate
    grid = room()
    got = locate.Finder(grid, .05, [0, 0]).find(seen_from(grid, 3.1, 1.9, 2.))
    assert got['sure'] and np.allclose(got['pose'], [3.1, 1.9, 2.], atol=.06)
    plain = np.zeros((60, 90), np.int8)
    plain[[0, -1]] = plain[:, [0, -1]] = 100  # looks the same from the opposite corner
    assert not locate.Finder(plain, .05, [0, 0]).find(seen_from(plain, 3.1, 1.9, 2.))['sure']


def test_continue_picks_the_newest_map_that_has_its_graph(tmp_path, monkeypatch):
    monkeypatch.setattr(m, 'DATA', tmp_path)
    for n, graph in (('20261228T1Z-Room02', 1), ('20261228T2Z-Hall', 1), ('20261228T3Z-Hall', 0)):
        (tmp_path/'live-maps'/n/'node').mkdir(parents=True)
        if graph:
            (tmp_path/'live-maps'/n/'node/map.posegraph').touch()
    assert m.saved('last').parent.name == '20261228T2Z-Hall'
    assert m.saved('Room02').parent.name == '20261228T1Z-Room02'
    with pytest.raises(SystemExit):
        m.saved('Kitchen')


def test_studio_problem_is_reported_not_fatal(tmp_path):
    import studio_maps
    with pytest.raises(RuntimeError, match='did not answer'):
        studio_maps.add(tmp_path, 'Room', 'http://127.0.0.1:9')


HERE = Path(m.__file__).parent


def test_features_need_no_robot_and_no_ros():
    r = subprocess.run([HERE/'map.sh', 'features'], env={'PATH': '/usr/bin:/bin'}, capture_output=True, text=True)
    assert r.returncode == 0 and json.loads(r.stdout) == {'open_ended': True, 'progress': 1, 'keep': True} and r.stdout.count('\n') == 1
    assert subprocess.run([HERE/'map.sh', 'Room'], env={'PATH': '/usr/bin:/bin'}, capture_output=True).returncode == 2


def test_map_sh_passes_the_minutes_on(tmp_path):
    (tmp_path/'python3').write_text('#!/bin/sh\necho "$@"\n')
    (tmp_path/'python3').chmod(0o755)
    def asked(*args):
        return subprocess.run([HERE/'map.sh', *args], env={'PATH': f'{tmp_path}:/usr/bin:/bin'}, capture_output=True, text=True).stdout
    assert '--power psu --minutes 0 --from last' in asked('Room', 'psu', '0', '--from', 'last')
    assert '--minutes 7' in asked('Room', 'psu', '7')
    assert '--minutes 10' in asked('Room', 'psu')


def test_rehearsal_times_do_not_apply_with_the_robot(monkeypatch):
    monkeypatch.setenv('SPARX_REHEARSE_PART', '45')
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    assert m.setting('PART', m.PART) == 600
    monkeypatch.setenv('ROS_DOMAIN_ID', '71')
    assert m.setting('PART', m.PART) == 45


def test_a_reader_that_has_gone_does_not_stop_the_program():
    code = ('import sys, live_map as m; sys.stdout = m.Steady(sys.stdout); sys.stdin.readline()\n'
            'for _ in range(3): print("ENDED", flush=True)\nprint("saved", file=sys.stderr)')
    p = subprocess.Popen([sys.executable, '-B', '-c', code], cwd=HERE, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, text=True)
    p.stdout.close()
    p.stdin.write('\n')
    p.stdin.close()
    said = p.stderr.read()
    assert p.wait(20) == 0 and said == 'saved\n'


def save_folder(node, n):
    """A save as the map builder and the live node leave it, with n in every file that matters."""
    folder = node/'saves'/f'{n:04d}'
    folder.mkdir(parents=True)
    np.save(folder/'grid.npy', np.full((3, 4), 100*(n-1), np.int8))
    m.save(folder/'about.json', dict(resolution=.05, origin=[-1., -2.], start=[0, 0, 0], end=[0., 0., 0.]))
    m.save(folder/'map.json', dict(error=None, saved_utc=str(n)))
    for name in ('map.data', 'map.posegraph'):
        (folder/name).write_text(str(n))
    return folder


def which(node):
    """The save that node/ shows, after checking every file comes from the same one."""
    found = {(node/'map.data').read_text(), (node/'map.posegraph').read_text(), json.loads((node/'map.json').read_text())['saved_utc'],
             str(np.load(node/'map.npz')['grid'][0, 0]//100+1),
             '1' if zipfile.ZipFile(node/'studio.zip').read('map.pgm')[-1] == 254 else '2'}
    assert len(found) == 1
    return int(found.pop())


def test_a_crash_at_any_moment_of_a_save_leaves_a_whole_map(tmp_path, monkeypatch):
    """Stop the program at each change to the disk in turn. The map must be wholly the old save or wholly the new one."""
    real = {n: getattr(os, n) for n in ('replace', 'fsync', 'link', 'unlink', 'symlink', 'rmdir')}
    for final, asked in ((False, False), (True, False), (False, True)):
        for stop in range(1, 200):
            node = tmp_path/f'{final}{asked}{stop}'
            m.store(save_folder(node, 1), False)
            assert which(node) == 1 and (node/'map.posegraph').is_symlink()
            new, left = save_folder(node, 2), [stop]

            def counted(name):
                def act(*a, **k):
                    left[0] -= 1
                    if left[0] == 0:
                        raise KeyboardInterrupt
                    return real[name](*a, **k)
                return act
            for name in real:
                monkeypatch.setattr(os, name, counted(name))
            try:
                m.store(new, final, asked)
                done = True
            except KeyboardInterrupt:
                done = False
            finally:
                for name in real:
                    monkeypatch.setattr(os, name, real[name])
            assert which(node) in ((2,) if done else (1, 2))
            assert (which(node/'kept') == 2) if (node/'kept').exists() else not (done and asked)
            if done:
                break
        assert done and stop > 10
        assert (node/'current').exists() != final and (node/'saves').exists() != final
        assert (node/'map.posegraph').is_symlink() != final


def test_a_crash_in_the_very_first_save_never_shows_half_a_map(tmp_path, monkeypatch):
    """Studio takes a killed session's map when the graph and the zip exist and map.json has no error."""
    real, seen = {n: getattr(os, n) for n in ('replace', 'fsync', 'symlink')}, set()
    for stop in range(1, 60):
        node, left = tmp_path/str(stop), [stop]
        folder = save_folder(node, 1)
        def counted(name):
            def act(*a, **k):
                left[0] -= 1
                if left[0] == 0:
                    raise KeyboardInterrupt
                return real[name](*a, **k)
            return act
        with monkeypatch.context() as p:
            for name in real:
                p.setattr(os, name, counted(name))
            try:
                m.store(folder, False)
                done = True
            except KeyboardInterrupt:
                done = False
        there = (node/'map.posegraph').is_file()
        seen.add(there)
        assert not there or which(node) == 1
        if done:
            break
    assert done and seen == {True, False}


def test_a_save_without_its_graph_is_not_used(tmp_path):
    m.store(save_folder(tmp_path, 1), False)
    (save_folder(tmp_path, 2)/'map.data').write_text('')
    with pytest.raises(RuntimeError, match='map.data'):
        m.store(tmp_path/'saves/0002', False)
    assert which(tmp_path) == 1


def saver(tmp_path, monkeypatch):
    """The saving part of the live node, with a map builder that answers when told to."""
    info = SimpleNamespace(height=3, width=4, resolution=.05, origin=SimpleNamespace(position=SimpleNamespace(x=-1., y=-2.)))
    asked = []

    class Answer:
        ready, code = False, 0
        def done(self):
            return self.ready
        def result(self):
            return SimpleNamespace(result=self.code)

    def call(request):
        asked.append(request.filename)
        for end in ('.data', '.posegraph'):
            Path(request.filename+end).write_text(str(len(asked)))
        asked.append(Answer())
        return asked[-1]
    n = SimpleNamespace(out=tmp_path, grid=SimpleNamespace(info=info, data=np.zeros(12, np.int8)), saves=0, saving=None, good=None,
                        ending=False, said=True, due=0, place=(0., 0., 0.), space=SimpleNamespace(free=1e12), error=None,
                        slam=SimpleNamespace(poll=lambda: None), grids=1, used=1, skipped=0, leaned=0, last=(0., 0., 0.), correction=(0., 0., 0.),
                        store=SimpleNamespace(call_async=call, remove_pending_request=lambda a: None))
    for name in ('where', 'summary', 'begin_save', 'tend_save', 'autosave', 'wait_save', 'finish_save', 'keep_last'):
        setattr(n, name, getattr(m.LiveMap, name).__get__(n))
    return n, asked


def test_saving_never_waits_and_a_failure_keeps_the_last_good_one(tmp_path, monkeypatch, capsys):
    n, asked = saver(tmp_path, monkeypatch)
    n.autosave()
    began = time.monotonic()
    n.autosave()
    assert len(asked) == 2 and n.saving and time.monotonic()-began < .1  # still waiting for the map builder
    asked[1].ready = True
    n.autosave()
    began = time.monotonic()
    assert n.saving.child and n.due > time.monotonic()+100
    while n.saving and time.monotonic()-began < 30:
        n.tend_save()
        time.sleep(.05)
    assert n.good.name == '0001' and (tmp_path/'map.posegraph').read_text() == '1'
    n.due = 0
    n.autosave()
    asked[3].ready, asked[3].code = True, 1
    n.autosave()
    assert n.saving is None and 'NOT SAVED' in capsys.readouterr().out and n.error is None
    n.due = 0
    n.autosave()
    n.saving.since -= 300  # never answers
    n.autosave()
    assert n.saving is None and (tmp_path/'map.posegraph').read_text() == '1'
    n.due, n.space.free = 0, m.SAVE_ROOM/2
    n.autosave()
    assert n.saving is None and 'almost full' in capsys.readouterr().out and len(asked) == 6
    n.error = 'The map builder stopped'
    n.keep_last()
    info = json.loads((tmp_path/'map.json').read_text())
    assert info['error'] and info['saved_utc'] and not info['finished'] and not (tmp_path/'saves').exists()
    assert (tmp_path/'map.posegraph').read_text() == '1' and not (tmp_path/'map.posegraph').is_symlink()


def test_the_last_save_is_a_plain_finished_map(tmp_path, monkeypatch):
    n, asked = saver(tmp_path, monkeypatch)
    monkeypatch.setattr(m.rclpy, 'spin_once', lambda *a, **k: (setattr(asked[-1], 'ready', True), time.sleep(.02)))
    n.finish_save()
    n.keep_last()
    assert json.loads((tmp_path/'map.json').read_text())['finished']
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(m.SAVED)
    assert not any(p.is_symlink() for p in tmp_path.iterdir())


def test_a_kept_save_is_what_a_map_goes_on_from_when_the_rest_is_dropped(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(m, 'DATA', tmp_path)
    node = tmp_path/'live-maps/20261229T1Z-Room02/node'
    node.mkdir(parents=True)
    n, asked = saver(node, monkeypatch)
    monkeypatch.setattr(m.rclpy, 'spin_once', lambda *a, **k: (setattr(asked[-1], 'ready', True), time.sleep(.02)))
    n.due = np.inf
    n.autosave()
    assert not asked  # Nothing is due and nobody asked.
    for graph in ('1', '3'):  # The stand-in counts in twos.
        (node/'keep').touch()
        n.autosave()
        assert not (node/'keep').exists() and not (node/'kept').exists()  # None until the new one is whole.
        n.wait_save()
        assert (node/'kept/map.posegraph').read_text() == graph
        n.due = np.inf
    assert len(list((node/'keeps').iterdir())) == 1
    n.finish_save()
    n.keep_last()
    assert (node/'map.posegraph').read_text() == '5' and (node/'kept/map.posegraph').read_text() == '3'
    assert all((node/'kept'/f).stat().st_size for f in m.SAVED)
    assert m.saved('Room02') == node
    (node/'dropped').touch()
    assert m.saved('Room02') == node/'kept' and m.home(node/'kept') == node == m.home(node)
    (node/'keep').touch()  # Asked for and never answered, so the kept one is not the one meant.
    assert m.saved('Room02') == node
    (node/'keep').unlink()
    (node/'kept').unlink()
    assert m.saved('Room02') == node


def test_a_save_asked_for_just_before_the_end_is_still_kept(tmp_path, monkeypatch):
    n, asked = saver(tmp_path, monkeypatch)
    monkeypatch.setattr(m.rclpy, 'spin_once', lambda *a, **k: (setattr(asked[-1], 'ready', True), time.sleep(.02)))
    (tmp_path/'keep').touch()
    n.finish_save()
    assert (tmp_path/'kept/map.posegraph').read_text() == '1' and (tmp_path/'map.posegraph').read_text() == '3'


def test_a_kept_save_that_fails_leaves_none(tmp_path, monkeypatch, capsys):
    n, asked = saver(tmp_path, monkeypatch)
    (tmp_path/'keep').touch()
    n.autosave()
    asked[-1].ready, asked[-1].code = True, 1
    n.autosave()
    n.due, n.space.free = np.inf, m.SAVE_ROOM/2
    (tmp_path/'keep').touch()
    n.autosave()
    said = capsys.readouterr().out
    assert said.count('NOT SAVED') == 2 and not (tmp_path/'kept').exists() and not (tmp_path/'keep').exists()


def test_no_graph_still_leaves_the_picture(tmp_path, monkeypatch):
    n, _ = saver(tmp_path, monkeypatch)
    n.error = 'x'
    n.keep_last()
    assert (tmp_path/'map.png').exists() and (tmp_path/'studio.zip').exists() and not (tmp_path/'map.posegraph').exists()
    assert json.loads((tmp_path/'map.json').read_text())['error'] == 'x'


def test_a_killed_session_can_be_found(tmp_path, monkeypatch):
    monkeypatch.setattr(m, 'DATA', tmp_path)
    node = tmp_path/'live-maps/20261229T1Z-Hall/node'
    m.store(save_folder(node, 1), False)
    assert m.saved('last') == node and m.saved('Hall') == node


@pytest.fixture
def recording(tmp_path, monkeypatch):
    """The recorder with a pretend field.collect, which plays a list of steps, and real checks that read a verdict."""
    import field
    session = tmp_path/'20261229T100000Z-psu-drive'
    session.mkdir()
    m.save(session/'trial.json', dict(trial='drive', power='psu', seconds=0, start_utc='x', domain=42))
    monkeypatch.setenv('ROS_DOMAIN_ID', '71')
    script = SimpleNamespace(session=session, joins=0, bad=(), used=[], free=1e12, stopped=[])

    class Checks(m.Checks):
        def tend(self):
            while self.waiting:
                f = self.waiting.popleft()
                script.used.append(f.name)
                if f.name in script.bad:
                    self.failed.append(f)
                print('REJECTED' if f.name in script.bad else 'ACCEPTED', f, 'Too short to use')

    def collect(folder, seconds, domain, stop=None, split=None, another=None):
        script.seconds, script.split = seconds, split
        for _ in range(script.joins):
            assert not stop()
            another()
        script.stopped.append(stop())
        return 1., 40., SimpleNamespace(failed=False)
    monkeypatch.setattr(m, 'Checks', Checks)
    monkeypatch.setattr(m, 'Space', lambda p: SimpleNamespace(free=script.free))
    monkeypatch.setattr(field, 'collect', collect)
    monkeypatch.setattr(field, 'inspect', lambda bag, out: script.used.append('inspected '+out.name))
    return script


def test_one_part_is_named_and_checked_as_before(recording, capsys):
    m.recorder(recording.session, 300)
    assert recording.used == ['inspected '+recording.session.name] and recording.split is None and recording.seconds == 300
    assert capsys.readouterr().out == f"RECORDED {recording.session/'bag'}\n"


def test_later_parts_are_numbered_and_one_bad_one_stands_alone(recording, capsys):
    name, recording.joins = recording.session.name, 3
    recording.bad = (name+'-part02',)
    with pytest.raises(SystemExit) as e:
        m.recorder(recording.session, 0)
    out = capsys.readouterr().out
    assert e.value.code == 3 and recording.seconds == np.inf and recording.split == m.PART
    assert recording.used == [name, name+'-part02', name+'-part03', name+'-part04']
    assert out.count('ACCEPTED') == 3 and out.count('REJECTED') == 1 and 'RECORDED 3 of 4 parts' in out
    assert json.loads((recording.session.with_name(name+'-part03')/'trial.json').read_text())['part'] == 3


def test_low_disk_stops_the_recording_and_says_so(recording, capsys):
    recording.free = m.FLOOR-1
    m.recorder(recording.session, 0)
    assert recording.stopped == [True] and 'LOW DISK 2.0 GiB' in capsys.readouterr().out and m.FLOOR >= 2*1024**3


def test_no_new_part_once_finishing(recording):
    (recording.session/'finishing').touch()
    recording.joins = 1
    m.recorder(recording.session, 0)
    assert [p.name for p in recording.session.parent.iterdir()] == [recording.session.name]


@pytest.mark.parametrize('part', [0, 1])
def test_stop_is_noticed_in_the_first_part_or_the_one_being_written(recording, monkeypatch, part):
    import field
    seen = []

    def collect(folder, seconds, domain, stop, split, another):
        seen.append(stop())
        parts = [folder, another()]
        seen.append(stop())
        (parts[part]/'stop').touch()
        seen.append(stop())
        return 1., 40., SimpleNamespace(failed=False)
    monkeypatch.setattr(field, 'collect', collect)
    with pytest.raises(SystemExit) as e:
        m.recorder(recording.session, 0)
    assert seen == [False, False, True] and e.value.code == 0
    assert all(re.fullmatch(r'\d{8}T\d{6}Z-psu-drive(-part\d+)?', p.name) for p in recording.session.parent.iterdir())


def test_a_closed_terminal_counts_as_enter(monkeypatch):
    import pty
    master, slave = pty.openpty()
    with os.fdopen(slave) as keyboard:
        monkeypatch.setattr(m.sys, 'stdin', keyboard)
        assert keyboard.isatty() and not m.enter()
        os.close(master)
        assert m.enter() and not keyboard.isatty()  # so isatty() must only be asked at the start


def test_a_real_check_refuses_a_short_part_without_holding_anything_up(tmp_path, capsys):
    (tmp_path/'delivery.json').write_text('{"silence_failed": false}')
    (tmp_path/'arrivals.csv').write_text('topic,mono_ns\n/scan,0\n/scan,5000000000\n')
    c, began = m.Checks(), time.monotonic()
    c.add(tmp_path)
    assert time.monotonic()-began < .5 and c.running
    c.finish()
    assert c.failed == [tmp_path] and f'REJECTED {tmp_path} Too short to use' in capsys.readouterr().out
    assert json.loads((tmp_path/'quality.json').read_text())['pass'] is False


def test_a_long_run_keeps_a_log_and_little_in_memory(tmp_path):
    c = SimpleNamespace(p=SimpleNamespace(stdout=[f'{i} s counts\n' if i != 2500 else 'PART 2 x\n' for i in range(20000)]),
                        lines=['Streams present'], log=(tmp_path/'log').open('w'))
    m.Child.read(c)
    c.log.close()
    assert len(c.lines) <= 3000 and 'PART 2 x' in c.lines and c.lines[0] == 'Streams present' and c.lines[-1] == '19999 s counts'
    assert len((tmp_path/'log').read_text().splitlines()) == 20000


def test_reasons_are_one_plain_line():
    assert m.reason(SystemExit('NOT READY\nsparx-lidar is failed\nLoad 9')) == 'sparx-lidar is failed. Load 9'
    assert m.reason(SystemExit('The live map did not start\nx\nFAILED Already running, stop it first: rf2o')) == 'Already running, stop it first: rf2o'
    assert m.reason(KeyboardInterrupt()) == 'Stopped'


@pytest.fixture
def session(tmp_path, monkeypatch):
    """The whole live command with pretend programs and a clock that jumps, so an hour takes no time."""
    import guide
    import run_test
    import studio_maps
    now = [1000.]
    t = SimpleNamespace(now=now, enter=np.inf, end={}, made=0, code=0, sent=[], args={}, extra={}, kids={}, free=1e12, ctrl_c=np.inf)

    def sleep(s):
        now[0] += s
        if now[0] >= t.ctrl_c:
            t.ctrl_c = np.inf
            raise KeyboardInterrupt

    class Kid:
        def __init__(self, name, *args, log=None, **settings):
            self.name, self.args, self.p, t.kids[name] = name, args, self, self
            t.args[name] = list(map(str, args))
            self.lines = ['STARTED', 'MAPPING'] if name == 'map' else ['Streams present. Timer begins.']
            self.asked = False
            if name == 'map':
                Path(args[1]).mkdir()
        def poll(self):
            for at, line in t.extra.get(self.name, ()):
                if now[0] >= at and line not in self.lines:
                    self.lines.append(line)
            over = now[0] >= t.end.get(self.name, np.inf)
            return 1 if over else None
        def send_signal(self, s):
            t.sent.append((self.name, s, now[0]))
        def said(self, word):
            self.poll()
            return [s for s in self.lines if s.startswith(word)]
        def wait_for(self, word, seconds):
            return bool(self.said(word))
        def finish(self, seconds):
            if self.name == 'map':
                if t.made == 0:
                    for n in ('map.png', 'studio.zip', 'map.posegraph'):
                        (Path(self.args[1])/n).touch()
                    self.lines.append('ENDED 1.00 m, 2.00 m, 3 degrees')
                return t.made
            return t.code
    monkeypatch.setattr(m, 'time', SimpleNamespace(monotonic=lambda: now[0], sleep=sleep, time=time.time, strftime=time.strftime))
    monkeypatch.setattr(m, 'DATA', tmp_path)
    monkeypatch.setattr(m, 'Child', Kid)
    monkeypatch.setattr(m, 'free', lambda p: t.free)
    monkeypatch.setattr(m, 'enter', lambda: now[0] >= t.enter)
    monkeypatch.setattr(m.sys, 'stdin', SimpleNamespace(isatty=lambda: True))
    monkeypatch.setattr(m.sys, 'stdout', sys.stdout)
    monkeypatch.setattr(guide, 'ROOT', tmp_path/'guided')
    monkeypatch.setattr(guide, 'live_check', lambda *a: None)
    monkeypatch.setattr(run_test, 'ready', lambda s: [])
    monkeypatch.setattr(studio_maps, 'add', lambda *a: None)
    monkeypatch.setenv('ROS_DOMAIN_ID', '71')
    before = {s: signal.getsignal(s) for s in (signal.SIGHUP, signal.SIGTERM)}

    def run(minutes, capsys):
        out = m.live(SimpleNamespace(name='Room', power='psu', minutes=minutes, start=None, quiet=True, pictures=tmp_path/'pictures', studio='x'))
        assert out is None
        return capsys.readouterr().out
    t.run, t.data = run, tmp_path
    yield t
    for s, how in before.items():
        signal.signal(s, how)


def stages(out):
    return [json.loads(line[9:]) for line in out.splitlines() if line.startswith('PROGRESS ')]


def words(out):
    return [line[9:] for line in out.splitlines() if line[9:13] == 'SAID']


def test_an_open_ended_run_goes_on_until_enter(session, capsys):
    session.enter = 1000+3*3600
    out = session.run(0, capsys)
    assert words(out) == ['SAID Starting. Hands off, do not drive yet.', 'SAID The map is live. Drive slowly when it is clear.',
                          'SAID Finishing. Hands off for eight seconds.', 'SAID Finished.']
    assert session.args['map'][2] == '0' and session.args['recording'][2] == '0'
    s = stages(out)
    assert [k for k, v in zip([x['stage'] for x in s], [None]+[x['stage'] for x in s]) if k != v] == [
        'checking', 'settling', 'live', 'saving', 'finished']
    live = [x for x in s if x['stage'] == 'live']
    assert 10700 < live[-1]['elapsed'] < 10800 and all(x['recording'] == 'on' for x in live)
    # Studio takes the first words after the last spoken ones as the error, so progress never comes there.
    assert 'PROGRESS' not in out[out.index('SAID Finished.'):]


def test_a_timed_run_warns_and_stops_as_before(session, capsys):
    out = session.run(2, capsys)
    assert words(out)[2:4] == ['SAID Forty seconds left. Park and let go.', 'SAID Finishing. Hands off for eight seconds.']
    assert session.args['map'][2] == '300' and session.args['recording'][2] == '120'
    assert 1000+111 <= session.sent[0][2] <= 1000+121
    for bad in (.5, 11, -1, float('nan')):
        with pytest.raises(SystemExit, match='Choose 1 to 10 minutes'):
            session.run(bad, capsys)


def test_the_map_carries_on_when_the_disk_fills(session, capsys):
    session.enter, session.end['recording'] = 3000, 2000
    session.extra['recording'] = [(2000, 'LOW DISK 2.0 GiB free')]
    out = session.run(0, capsys)
    off = [x for x in stages(out) if x.get('recording') == 'off']
    assert 'disk is almost full' in off[0]['reason'] and off[0]['stage'] == 'live' and 980 < off[0]['elapsed'] < 1000
    assert session.sent[0][:2] == ('map', signal.SIGINT) and session.sent[0][2] >= 3000
    assert any('The map carries on' in w for w in words(out)) and 'Map saved in' in out


def test_the_end_waits_until_the_last_part_is_long_enough(session, capsys):
    session.extra['recording'] = [(1590, 'PART 2 x')]
    session.enter = 1595
    session.run(0, capsys)
    assert 1590+33 <= session.sent[0][2] < 1590+35


def test_one_bad_part_does_not_reject_the_rest(session, capsys, monkeypatch):
    session.enter, session.code = 2000, 3
    first = session.data/'field'
    monkeypatch.setattr(m, 'datetime', SimpleNamespace(now=lambda tz: SimpleNamespace(strftime=lambda f: '20261229T100000Z')))
    a = f'{first}/20261229T100000Z-psu-drive'
    session.extra['recording'] = [(1400, f'PART 2 {a}-part02'), (1500, f'ACCEPTED {a}'), (1600, f'REJECTED {a}-part02 A sensor went silent')]
    out = session.run(0, capsys)
    lines = [line for line in out.splitlines() if line.startswith('Recording ')]
    assert len(lines) == 2 and lines[0] == f'Recording saved in {a}'
    assert lines[1].startswith('Recording NOT accepted') and lines[1].endswith(f'{a}-part02: A sensor went silent')
    assert 'Map saved in' in out and stages(out)[-1]['stage'] == 'finished'


def test_problems_before_the_start_have_a_stage_and_a_reason(session, capsys, monkeypatch):
    import run_test
    monkeypatch.setattr(run_test, 'ready', lambda s: ['sparx-lidar is failed'])
    with pytest.raises(SystemExit, match='NOT READY'):
        session.run(0, capsys)
    assert stages(capsys.readouterr().out)[-1] == {'stage': 'failed', 'reason': 'sparx-lidar is failed'}
    session.free = m.FLOOR-1
    with pytest.raises(SystemExit, match='Less than 2 GiB'):
        session.run(0, capsys)


def test_ctrl_c_still_saves(session, capsys):
    session.ctrl_c = 1500
    with pytest.raises(KeyboardInterrupt):
        session.run(0, capsys)
    out = capsys.readouterr().out
    assert 'Map saved in' in out and session.sent[0][0] == 'map' and list(session.data.glob('field/*/stop'))
    assert [x['stage'] for x in stages(out)][-2:] == ['saving', 'finished']
