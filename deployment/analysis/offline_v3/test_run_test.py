"""No sensors, no robot, no sound."""
import threading

import pytest

import guide
import run_test as r

GOOD = {'sparx-camera': 'active', 'sparx-lidar': 'active', 'up_s': '4000', 'log_mb': '20', 'synced': 'yes'}


def test_every_plan_fits_its_recording():
    for step, note, (first, during, last) in r.TESTS.values():
        trial, seconds, _ = guide.PLAN[step]
        assert trial in guide.UNPOWERED+('drive',) and first and last
        if trial == 'drive':
            assert min(during) == 15 and max(during) <= seconds-25
        assert 0 < min(during) and max(during) < seconds
        if trial == 'hand':
            assert min(during) == 15 and 'Hands off.' == during[max(during)] and max(during) <= seconds-25
    assert r.test('Chair04b') == r.test('Chair04')
    for bad in ('Chair99', 'cw', 'Hand1'):
        with pytest.raises(ValueError):
            r.test(bad)


def test_turn_angle():
    assert r.turned('left', (10, 10), (10, 10), 300)[0] == 90
    assert r.turned('right', (10, 10), (10, 10), 300)[0] == -90
    # Ends with the front 5.24 mm too far from the strip over 300 mm. One degree short of a left turn.
    assert r.turned('left', (10, 10), (15.24, 10), 300)[0] == pytest.approx(89, abs=.01)
    # Starts one degree clockwise, so a left turn that ends square is 91 degrees.
    assert r.turned('left', (15.24, 10), (10, 10), 300)[0] == pytest.approx(91, abs=.01)
    # Out and back to the same place must sum to zero.
    out, back = r.turned('left', (12, 9), (7, 11), 280)[0], r.turned('right', (7, 11), (12, 9), 280)[0]
    assert out+back == pytest.approx(0)
    assert .3 < r.turned('left', (10, 10), (10, 10), 300)[1] < .6
    for bad in [dict(spacing=20), dict(before=(-1, 0)), dict(after=(200, 0))]:
        with pytest.raises(ValueError):
            r.turned(**(dict(way='left', before=(10, 10), after=(10, 10), spacing=300) | bad))


def test_ready_rules():
    assert r.problems(GOOD, ['12 python3 -m sparx_control.server'], .5) == []
    for change in [{'sparx-camera': 'failed'}, {'up_s': '900'}, {'log_mb': '900'}, {'synced': 'no'}]:
        assert len(r.problems(GOOD | change, [], .5)) == 1
    assert len(r.problems({}, [], .5)) == 5
    for busy in ('9 node x/vite build', '9 python3 -B soak.py', '9 python3 -m pytest', '9 node tests/touch.mjs'):
        assert len(r.problems(GOOD, [busy], .5)) == 1
    assert r.problems(GOOD, [], 9)


def test_prompts_in_order_and_stop():
    said = []
    voice = type('V', (), {'say': lambda self, w: said.append(w)})()
    plan = r.TESTS['Hand01'][2]
    r.prompts(voice, plan, threading.Event(), 1000)
    assert said == [plan[0], 'Turn left now.', 'Push flat and let go.', 'Hands off.']
    said.clear()
    stop = threading.Event()
    stop.set()
    r.prompts(voice, plan, stop)
    assert said == [plan[0]]


def test_show_is_silent(monkeypatch, capsys):
    """A preview once told the room to drive. It must stay silent unless asked."""
    def refuse(*_):
        raise AssertionError('Preview tried to speak')
    monkeypatch.setattr(r, 'Voice', refuse)
    monkeypatch.setattr('sys.argv', ['run_test.py', 'show', 'Drive01'])
    r.main()
    assert '265 s' in capsys.readouterr().out


def test_slow_sweeps_are_a_warning_and_nothing_else_is(tmp_path, monkeypatch):
    monkeypatch.setattr(r.guide, 'ROOT', tmp_path)
    run, report = tmp_path/'runs/D', tmp_path/'report.md'
    run.mkdir(parents=True)

    def attempt(reason, verified=True):
        report.write_text('# x\n'+reason+'\n')
        rows = ([{'state': 'verified'}] if verified else [])+[{'state': 'report', 'status': 'excluded', 'file': str(report)}]
        (run/'events.jsonl').write_text('\n'.join(map(r.json.dumps, rows)))
        return r.only_slow_sweeps('D')
    slow = 'EXCLUDED \u2014 Invalid scan duration or time'
    assert attempt(slow)
    assert not attempt(slow, verified=False)
    assert not attempt('EXCLUDED \u2014 IMU gap')
    assert not attempt(slow+'\nEXCLUDED \u2014 IMU gap')
    assert not r.only_slow_sweeps('missing')
