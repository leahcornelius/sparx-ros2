"""One planned sensor test at a time, with spoken prompts from the PC. The gates stay in guide.py and field.py.

show      Print the prompts at once, silently. --aloud speaks them in real time after saying it is practice.
ready     Read-only checks of Pi 4 and this PC.
record    Ready checks, then guide.py capture with prompts, then the stall and heading reports.
still     Enter the owner's words that SparX was not touched.
angle     Turn the measured tape gaps into an angle and enter it.
Records only when the owner has said they are ready. Never sends a drive command and never changes a Pi.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time

import numpy as np

import guide

HERE = Path(__file__).resolve().parent
KEEP = 'Recording. Keep still.'
DONE = 'Finished. You can move now.'
STILL = (KEEP, {60: 'Half way.', 110: 'Ten seconds left.'}, DONE)
LEFT, RIGHT = [('Hands off. Recording.', {15: f'Turn {way} now.', 30: 'Push flat and let go.', 35: 'Hands off.'},
                'Finished. Leave SparX there.') for way in ('left', 'right')]
# step, note, (at the start, at each second, at the end)
TESTS = {
    'Shake01': ('practice', 'Vibration check, laser cable tie loosened', (KEEP, {30: 'Half way.', 50: 'Ten seconds left.'}, DONE)),
    'Control02': ('control', 'Stationary control on microSD', STILL),
    'Chair04': ('chair', 'Stationary base, chair still 0-35 swivel 35-55 roll 55-75', (KEEP, {
        35: 'Swivel now.', 55: 'Roll now.', 75: 'Stop. Keep still.', 110: 'Ten seconds left.'}, DONE)),
    'Control03': ('control', 'Stationary control between chair runs', STILL),
    'Chair05': ('chair', 'Stationary base, chair still 0-15 swivel 15-35 roll 35-55', (KEEP, {
        15: 'Swivel now.', 35: 'Roll now.', 55: 'Stop. Keep still.', 110: 'Ten seconds left.'}, DONE)),
    **{f'Hand0{i}': ('hand', f'Hand turn {way} 90, tape corner', plan) for i, (way, plan) in
       enumerate([('left', LEFT), ('right', RIGHT)]*3, 1)},
    'Hand07': ('hand-slow', 'Slow hand turn left 90, tape corner', ('Hands off. Recording.', {
        15: 'Turn left, very slowly.', 55: 'About half way.', 90: 'Push flat and let go.', 95: 'Hands off.'},
        LEFT[2])),
    'Drive01': ('map-drive', 'Slow mapping loop, guard throttle cap off, speed set in Studio only, guard checks 1 to 6 only, signal loss at the motor driver untested', ('Recording. Hands off, do not drive yet.', {
        15: 'Click in Studio, then claim and arm. Do not drive yet.', 45: 'Ready. Drive slowly when it is clear.',
        150: 'Half way.', 220: 'Head back to the start mark.', 265: 'Stop on the start mark and let go.',
        275: 'Hands off.'}, 'Finished. Isolate motor power.'))}
BUSY = r'soak\.py|field\.py|guide\.py|shadow_\w+\.py|rf2o_laser_odometry_node|slam_toolbox|ros2 |colcon|cmake|cc1plus|\bvite|pytest|playwright|npm |setup\.sh|tests/\w+\.mjs'


def test(run):
    """Retries keep the plan and take a new ID, such as Chair04b."""
    name = re.sub('(?<=[0-9])[b-z]$', '', run)
    if name not in TESTS:
        raise ValueError('Unknown test. Use '+', '.join(TESTS)+', with a letter for a retry')
    return TESTS[name]


class Voice:
    """One PowerShell process for the whole run, so a prompt is not delayed by starting it."""
    def __init__(self, quiet=False):
        code = ('Add-Type -AssemblyName System.Speech; $s=New-Object System.Speech.Synthesis.SpeechSynthesizer; '
                'while($null -ne ($l=[Console]::In.ReadLine())){$s.Speak($l)}')
        self.child = None if quiet else subprocess.Popen(
            ['powershell.exe', '-NoProfile', '-Command', code], stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, text=True)

    def say(self, words):
        print(time.strftime('%H:%M:%S'), 'SAID', words, flush=True)
        try:
            if self.child:
                self.child.stdin.write(words+'\n')
                self.child.stdin.flush()
        except OSError:
            print('Voice stopped. The recording is not affected.', flush=True)
            self.child = None

    def close(self):
        if self.child:
            try:
                self.child.stdin.close()
                self.child.wait(20)
            except (OSError, subprocess.TimeoutExpired):
                self.child.kill()


def prompts(voice, plan, stop, rate=1.):
    start = time.monotonic()
    voice.say(plan[0])
    for at, words in sorted(plan[1].items()):
        if stop.wait(max(0, start+at/rate-time.monotonic())):
            return
        voice.say(words)


def problems(pi, processes, load, warm_s=1800):
    """Pure, so the rules can be tested without a robot."""
    found = [f'{k} is {pi.get(k, "missing")}' for k in ('sparx-camera', 'sparx-lidar') if pi.get(k) != 'active']
    if float(pi.get('up_s', 0)) < warm_s:
        found.append(f'Pi 4 has been on for under {warm_s//60} minutes, so the camera is not warm')
    if float(pi.get('log_mb', 1e9)) > 500:
        found.append('Camera logs in memory are over 500 MB')
    if pi.get('synced') != 'yes':
        found.append('Pi 4 clock is not set from the network')
    found += ['Busy on this PC: '+p for p in processes if re.search(BUSY, p)]
    if load > 4:
        found.append(f'This PC is busy, load {load:.1f}')
    return found


def ready(warm_s=1800):
    ask = ('for s in sparx-camera sparx-lidar; do echo "$s=$(systemctl is-active $s)"; done; '
           'echo "up_s=$(cut -d" " -f1 /proc/uptime)"; echo "log_mb=$(du -sm /run/sparx-camera | cut -f1)"; '
           'echo "synced=$(timedatectl show -p NTPSynchronized --value)"')
    r = subprocess.run(['ssh', '-T', '-oBatchMode=yes', '-oConnectTimeout=6', '-oStrictHostKeyChecking=yes',
                        '-oIdentitiesOnly=yes', '-i', str(Path.home()/'.ssh/claude_sparx_ed25519'), 'sparxpi4', ask],
                       stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30)
    if r.returncode:
        return ['Cannot read Pi 4: '+r.stderr.strip()[-200:]]
    pi = dict(line.split('=', 1) for line in r.stdout.splitlines() if '=' in line)
    print('Pi 4', pi, flush=True)
    own = {os.getpid(), os.getppid()}
    ps = subprocess.run(['ps', '-eo', 'pid=,args='], capture_output=True, text=True).stdout.splitlines()
    others = [p.strip()[:110] for p in ps if int(p.split()[0]) not in own and 'run_test.py' not in p]
    return problems(pi, others, os.getloadavg()[0], warm_s)


def report(bag):
    from stall_report import load, stalls
    found = stalls(load(bag.parent/'arrivals.csv'))
    print('Stalls', json.dumps(found) if found else 'none', flush=True)
    out = guide.DATA/'analysis'/('fusion-'+bag.parent.name)
    subprocess.run(guide.isolated('python3', '-B', 'compare_sessions.py', 'compare', out, bag), cwd=HERE, check=True,
                   stdout=subprocess.DEVNULL)
    d = guide.read(out/'comparison.json')[bag.parent.name]
    if 'excluded' in d:
        raise RuntimeError(d['excluded'])
    with np.load(out/bag.parent.name/'inputs.npz') as f:
        still = np.degrees(f['gyro'][(f['u'] >= 1) & (f['u'] < 5)].std(axis=0).max())
    print(f'Shaking in the first 5 s {still:.3f} deg/s. Control01 0.096, Control02 0.175, plain limit 0.172')
    print('Heading results', out/'comparison.json')
    for name in ('rf2o', 'header_adapt', 'live_adapt'):
        print(' ', name, json.dumps(d['methods'][name]))


def only_slow_sweeps(run):
    """True if the recording passed every quality gate and only the sweep timing check left it out of the comparison."""
    try:
        events = [json.loads(line) for line in (guide.ROOT/'runs'/run/'events.jsonl').read_text().splitlines()]
        file = next(e['file'] for e in reversed(events) if e['state'] == 'report' and e['status'] == 'excluded')
        reasons = re.findall('^EXCLUDED.*', Path(file).read_text(), re.M)
    except (OSError, StopIteration, KeyError, ValueError):
        return False
    return (any(e['state'] == 'verified' for e in events) and len(reasons) == 1 and
            reasons[0].endswith('Invalid scan duration or time'))


def record(args):
    step, note, plan = test(args.id)
    driven = guide.PLAN[step][0] not in guide.UNPOWERED
    if driven and args.power is None:
        raise SystemExit('Say how SparX is powered for a drive: --power psu or --power battery')
    if args.ready != ('limited' if driven else 'isolated'):
        raise SystemExit('Wrong physical setup for this test')
    found = ready(600 if driven else 1800)
    if found:
        raise SystemExit('NOT READY\n'+'\n'.join(found))
    if (guide.ROOT/'runs'/args.id).exists():
        raise SystemExit('That ID is used. Add a letter, such as '+args.id+'b')
    voice, stop, bag = Voice(args.quiet), threading.Event(), None
    cmd = [sys.executable, '-B', 'guide.py', 'capture', args.id, step, '--live42', '--power', args.power or 'psu', '--ready',
           args.ready, '--surface', args.surface, '--note', note]
    seconds = guide.PLAN[step][1]
    try:
        with subprocess.Popen(cmd, cwd=HERE, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True) as child:
            for line in child.stdout:
                print(line, end='', flush=True)
                if line.startswith('session '):
                    bag = Path(line[8:].strip())
                if line.startswith('cue 0 '):
                    threading.Thread(target=prompts, args=(voice, plan, stop), daemon=True).start()
                if line.startswith(f'cue {seconds} '):
                    stop.set()
                    voice.say(plan[2])
            code = child.wait()
        stop.set()
        if code and bag is not None and driven and only_slow_sweeps(args.id):
            voice.say('Recording saved, with a warning.')
            print('SAVED WITH A WARNING. Slow laser sweeps keep it out of the guided comparison. Maps can still use it.')
            code = 0
        if code or bag is None:
            voice.say('That recording did not pass. Please wait.')
            raise SystemExit('Recording not accepted. Keep the files and use a new ID.')
        report(bag)
    finally:
        stop.set()
        voice.close()


def turned(way, before, after, spacing, reading=1., corner=1.):
    """Signed turn in degrees and its uncertainty. Gaps are (front, back) in mm on the left side of SparX.

    Facing away from the corner beside the first strip is 90 degrees. Facing the corner beside the second is 180.
    A front gap wider than the back gap means SparX points that much clockwise of the strip.
    Gaps are square to the tape and spacing runs along SparX, so the ratio is a sine.
    """
    if way not in ('left', 'right') or spacing < 100 or min(*before, *after) < 0 or reading <= 0 or corner <= 0:
        raise ValueError('Check the gaps and the distance between the two measuring points')
    if max(abs(f-b) for f, b in (before, after)) > spacing*math.sin(math.radians(15)):
        raise ValueError('Over 15 degrees from the strip. Check the measurements')
    tilt = [math.degrees(math.asin((f-b)/spacing)) for f, b in (before, after)]
    angle = (90 if way == 'left' else -90)-(tilt[1]-tilt[0])
    corner_error = corner*math.sqrt(300**2+400**2+500**2)/(300*400)
    return angle, math.degrees(math.hypot(2*reading/spacing, corner_error))


def angle(args):
    note = test(args.id)[1]
    if 'and turn' not in note:
        raise SystemExit('Not a hand turn')
    way = 'left' if ' left ' in note else 'right'
    value, unc = turned(way, args.before, args.after, args.spacing, args.reading)
    print(f'{args.id} turned {value:+.2f} degrees, uncertainty {unc:.2f}')
    source = (f'{args.source}. Gaps in mm, front then back, before {args.before} after {args.after}, '
              f'{args.spacing:g} apart, 300/400/500 tape corner')
    if not args.dry:
        subprocess.run([sys.executable, '-B', 'guide.py', 'evidence', args.id, f'--angle={value:.3f}',
                        f'--angle-unc={unc:.3f}', '--source', source], cwd=HERE, check=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('show')
    s.add_argument('id')
    s.add_argument('--rate', type=float, default=1.)
    s.add_argument('--aloud', action='store_true')
    sub.add_parser('ready')
    r = sub.add_parser('record')
    r.add_argument('id', type=guide.run_id)
    r.add_argument('--ready', required=True, choices=['isolated', 'limited'])
    r.add_argument('--surface', required=True)
    r.add_argument('--power', choices=['psu', 'battery'])
    r.add_argument('--quiet', action='store_true')
    e = sub.add_parser('still')
    e.add_argument('id', type=guide.run_id)
    e.add_argument('--source', required=True)
    a = sub.add_parser('angle')
    a.add_argument('id', type=guide.run_id)
    for key in ('before', 'after'):
        a.add_argument('--'+key, type=float, nargs=2, required=True, metavar=('FRONT', 'BACK'))
    a.add_argument('--spacing', type=float, required=True)
    a.add_argument('--reading', type=float, default=1., help='mm, how far out one reading could be')
    a.add_argument('--source', required=True)
    a.add_argument('--dry', action='store_true')
    args = p.parse_args()
    if args.cmd == 'show':
        step, note, plan = test(args.id)
        print(args.id, step, note)
        for at, words in [(0, plan[0]), *sorted(plan[1].items()), (guide.PLAN[step][1], plan[2])]:
            print(f'{at:4d} s  {words}')
        if args.aloud:
            voice = Voice()
            voice.say('Practice only. Do nothing.')
            prompts(voice, plan, threading.Event(), args.rate)
            voice.say(plan[2])
            voice.close()
    elif args.cmd == 'ready':
        found = ready()
        print('READY' if not found else 'NOT READY\n'+'\n'.join(found))
        raise SystemExit(bool(found))
    elif args.cmd == 'record':
        record(args)
    elif args.cmd == 'still':
        subprocess.run([sys.executable, '-B', 'guide.py', 'evidence', args.id, '--still', '--source', args.source],
                       cwd=HERE, check=True)
    else:
        angle(args)


if __name__ == '__main__':
    main()
