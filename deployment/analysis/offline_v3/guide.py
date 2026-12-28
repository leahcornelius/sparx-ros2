"""One supervised acquisition at a time. Offline work always runs in a separate shell."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
DATA = Path.home()/'sparx-data'
ROOT = DATA/'guided'
IMU = '/camera/gyro_accel/sample'
# trial, seconds, thermal label
PLAN = {'practice': ('parked',60,'unknown'), 'cold': ('parked',300,'cold'),
        'chair': ('parked',120,'warm'), 'control': ('parked',120,'warm'),
        'warm': ('parked',300,'warm'), 'parked': ('parked',300,'unknown'),
        'startup': ('startup',90,'unknown'), 'creep': ('creep',120,'unknown'),
        'cw': ('cw',90,'unknown'), 'ccw': ('ccw',90,'unknown'),
        'straight': ('straight',90,'unknown'), 'loop': ('loop',180,'unknown'),
        # SparX turned by a person with propulsion isolated. Never a driven turn.
        'hand': ('hand',60,'warm'), 'hand-slow': ('hand',120,'warm')}
UNPOWERED = ('parked','hand')
# Owner's exception, 28 December 2026: a slow supervised drive after the agreed short list of checks.
# It is saved as limited, never as commissioned. Every other driven step still needs commissioning.
PLAN['map-drive'] = ('drive',300,'unknown')

def read(path):
    return json.loads(path.read_text())

def write(path, data):
    content=json.dumps(data,indent=2,allow_nan=False)+'\n'
    with path.open('x') as f:
        f.write(content)

def stamp():
    return datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')

def event(folder, state, **details):
    row = dict(utc=stamp(),state=state,**details)
    with (folder/'events.jsonl').open('a') as f:
        print(json.dumps(row),file=f)
    print(state, *details.values(),flush=True)

@contextmanager
def exclusive():
    ROOT.mkdir(exist_ok=True,parents=True)
    with (ROOT/'guide.lock').open('a') as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Another guided run is active')
        yield

def live_check(args, env):
    expected={'ROS_DOMAIN_ID':'42','ROS_AUTOMATIC_DISCOVERY_RANGE':'SUBNET',
              'RMW_IMPLEMENTATION':'rmw_cyclonedds_cpp'}
    if any(env.get(k)!=v for k,v in expected.items()) or any(env.get(k) for k in
        ['CYCLONEDDS_URI','ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY','ROS_DISCOVERY_SERVER','ROS_SUPER_CLIENT']):
        raise ValueError('Use the normal configured live sensor shell. No settings changed.')
    trial=PLAN[args.step][0]
    if not args.live42 or not args.ready:
        raise ValueError('Explicit live capture and physical readiness required')
    # The owner's limited drives may run on the PSU tether. Commissioned trials still need the battery.
    if args.power=='psu' and trial not in UNPOWERED+('drive',):
        raise ValueError('PSU is for parked, hand-turned and limited drive runs only')
    needed='isolated' if trial in UNPOWERED else 'fixture' if trial in ('startup','creep') else 'limited' if trial=='drive' else 'commissioned'
    if args.ready!=needed:
        raise ValueError('Physical setup must be '+needed)

def cue(trial,elapsed,seconds):
    if trial=='hand':
        return {0:'Hands off. Keep SparX still for the first 15 seconds.',
                15:'Turn SparX smoothly by hand to the mark. Motors stay isolated.',
                seconds-25:'Finish the turn, line up with the mark and let go.',
                seconds-15:'Hands off. Final stationary window. Flag this run if still moving.',
                seconds:'Timer complete. Leave SparX where it is until the angle is measured.'}.get(elapsed,'')
    if elapsed==0:
        if trial=='startup':
            return 'Fixture moving-start trial. Log actual stop time. Ignore standard stationary start prompt.'
        return 'Stay still throughout.' if trial=='parked' else 'First 15 seconds stationary.'
    if elapsed>=seconds:
        return 'Timer complete. Wait for file verification.'
    if trial=='parked':
        return f'Stay still. {seconds-elapsed} s left.' if elapsed%30==0 else ''
    if elapsed==15:
        return ('Mark the fixture stop and remain still.' if trial=='startup' else
                'Initial hold complete. Follow the agreed trial only if safe.')
    if elapsed==seconds-25:
        return 'Allow time to settle before the final 15 seconds.'
    if elapsed==seconds-15:
        return 'Final stationary window. Flag this run if still moving.'
    return ''

def stream(folder,stage,cmd,callback=None):
    event(folder,stage)
    log=folder/(stamp()+'-'+stage+'.log')
    env=dict(os.environ,PYTHONUNBUFFERED='1',PYTHONDONTWRITEBYTECODE='1')
    with log.open('x') as f, subprocess.Popen(cmd,cwd=HERE,env=env,stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace') as child:
        try:
            for line in child.stdout:
                f.write(line)
                f.flush()
                if callback:
                    callback(line.strip())
            code=child.wait()
        except BaseException:
            if child.poll() is None:
                child.terminate()
            raise
    if code:
        raise RuntimeError(f'{stage} failed. See {log}\n'+log.read_text()[-700:])

def isolated(*cmd):
    return ['bash','-c','set -e; source ./offline_env.bash; exec "$@"','offline',*map(str,cmd)]

def preflight():
    if shutil.disk_usage(DATA).free < 2*1024**3:
        raise RuntimeError('Less than 2 GiB free')
    for p in [HERE/'field.bash',HERE/'cohort.py',HERE/'trial_sheet.py',
              HERE.parent/'rf2o-offline/replay.cpp',
              Path.home()/'sparx_ws/build/rf2o_laser_odometry/librf2o_laser_odometry.a']:
        if not p.is_file():
            raise FileNotFoundError(p)
    subprocess.run(isolated('python3','-B','-c',
        'import field,cohort,trial_sheet,rosbag2_py,os,shutil; field.offline(); '
        'assert os.environ["ROS_DISTRO"]=="jazzy" and shutil.which("cmake") and shutil.which("c++"); '
        'print("Offline dependencies ready. Jazzy / 71 / LOCALHOST. No sensor connection.")'),
        cwd=HERE,check=True)

def acquire(folder,meta,bag=None):
    trial=meta['trial']
    practice=meta['kind']=='rehearsal'
    if practice:
        if bag is None or not (bag/'metadata.yaml').is_file():
            raise ValueError('Expected existing rehearsal MCAP directory')
        cmd=isolated('bash','field.bash','rehearse',bag)
    else:
        cmd=['bash','field.bash','record','--live42',meta['power'],trial,str(meta['seconds']),
             '--note',meta['id']+' '+meta['note']]
    location=[]
    def watch(line):
        if practice and line.startswith(str(DATA/'analysis/rehearsal-')) and line.endswith('/bag'):
            location.append(Path(line))
        if not practice and line.startswith('Session '):
            location.append(Path(line[8:])/'bag')
            event(folder,'session',bag=str(location[-1]))
        if line.startswith('Streams present.'):
            event(folder,'streams-ready')
        m=re.match(r'^(\d+) s ',line)
        if m:
            elapsed=int(m[1])
            prompt=cue(trial,elapsed,meta['seconds'])
            if prompt:
                event(folder,'cue',elapsed_s=elapsed,message=prompt)
    stream(folder,'copy' if practice else 'record',cmd,watch)
    if len(location)!=1:
        raise RuntimeError('Cannot identify a unique capture. Inspect log before proceeding.')
    bag=location[0].resolve()
    parent=DATA/('analysis' if practice else 'field')
    if bag.parent.parent!=parent or bag.name!='bag' or not read(bag.parent/'quality.json')['pass']:
        raise RuntimeError('Acquisition did not pass inspection')
    if not practice:
        original=read(bag.parent/'trial.json')
        if any(original[k]!=meta[k] for k in ('power','trial','seconds')):
            raise ValueError('Recording metadata mismatch')
    write(folder/'verified.json',dict(bag=str(bag),hashes=read(bag.parent/'quality.json')['hashes']))
    event(folder,'verified',bag=str(bag))

def analyze(folder):
    meta=read(folder/'run.json')
    verified=read(folder/'verified.json')
    bag=Path(verified['bag'])
    import hashlib
    if not verified['hashes'] or verified['hashes']!={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bag.glob('*.mcap')}:
        raise ValueError('Verified bag changed')
    paths=[]
    def watch(line):
        if line.startswith('Analysis '):
            paths.append(Path(line[9:]))
    stream(folder,'analysis',isolated('bash','field.bash','analyze',bag,meta['trial']),watch)
    if len(paths)!=1 or paths[0].parent!=DATA/'analysis':
        raise RuntimeError('Analysis path unknown')
    src=paths[0]
    result=read(src/'result.json')
    if Path(result['bag'])!=bag or result['trial']!=meta['trial'] or read(src/'quality.json')['hashes']!=verified['hashes']:
        raise ValueError('Analysis mismatch')
    from trial_sheet import draft
    row=draft(src)
    for key in ('power','thermal','surface','speed','pair','note'):
        row[key]=meta[key]
    row.update(run_id=meta['id'],kind=meta['kind'])
    write(folder/'sheet.json',row)
    event(folder,'analyzed',source=str(src),windows=row['settled_windows_s'])

def summarize(row):
    meta=row['meta']
    q=read(Path(meta['analysis'])/'quality.json')
    lines=['## '+meta['run_id']+' — '+meta['kind']+' / '+meta['trial'],
           f"{q['duration_s']:.1f} s recorded. IMU {q[IMU]['hz']:.1f} Hz, scan {q['/scan']['hz']:.1f} Hz. "
           f"Maximum gaps {q[IMU]['max_gap_ms']:.1f} and {q['/scan']['max_gap_ms']:.1f} ms.",
           'Analysis folder '+meta['analysis']]
    if row['status']!='ok':
        return lines+['EXCLUDED — '+row['reason']]
    lines+=['Review — '+w for w in row['warnings']]
    if not meta.get('reference'):
        lines.append('No independent endpoint measurement. Treat changes as estimates.')
    if not meta.get('motion'):
        lines.append('Rest and motion unverified. False locks cannot be scored.')
    lines+=['','| Method | Change ° | Drift °/min | Lock s | Lock label | Fallback intervals | Forward map error | End angle error ° |',
            '|---|---:|---:|---:|---|---:|---:|---:|']
    def fmt(n):
        return '—' if n is None else f'{n:.4f}'
    for name,d in row['results'].items():
        c=d['calibration'] or {}
        m=d['metrics']
        cells=[name,fmt(m['change_deg']),fmt(m.get('shift_deg_min')),fmt(c.get('lock_s')),
               c.get('lock_label','—'),str(d['fallback'] if d['fallback'] is not None else '—'),
               fmt(d['forward']),fmt(d['errors'].get('change_deg'))]
        lines.append('| '+' | '.join(cells)+' |')
    for name,d in row['results'].items():
        c=d['calibration'] or {}
        if c.get('lock_label') in ('moving','missing') or c.get('moving_updates'):
            lines.append(f"\nReview {name} — lock {c['lock_label']}, {c['moving_updates']} updates during motion.")
    return lines+['','Check warnings, moving updates and fallback before comparing methods. '
                  'Lower map error indicates internal consistency only.','']

def current_sheet(folder):
    return max(folder.glob('evidence-*.json'),default=folder/'sheet.json')

def attach(folder,args):
    from trial_sheet import collect
    row=read(current_sheet(folder))
    if row['kind']!='physical':
        raise ValueError('Do not label rehearsals as physical evidence')
    if args.still and row['trial']!='parked':
        raise ValueError('Full-run stillness requires a parked trial')
    if row['trial']=='hand' and args.angle is not None and abs(args.angle)<5:
        raise ValueError('Hand turns need the measured signed angle. Left is positive, right is negative.')
    if args.still:
        row['motion']=[[0,row['duration_s'],'still']]
    if args.motion is not None:
        row['motion']=json.loads(args.motion)
    if args.trajectory:
        row['trajectory']=str(args.trajectory.expanduser().resolve(strict=True))
    if args.still and args.angle is None and args.angle_unc is not None:
        args.angle=0.
    reference={'source':args.source}
    for key,value,unit,u in [('change_deg',args.angle,'deg',args.angle_unc),
                             ('forward_m',args.forward,'m',args.xy_unc),
                             ('lateral_m',args.lateral,'m',args.xy_unc)]:
        if value is not None:
            if u is None:
                raise ValueError('Provide measured uncertainty for '+key)
            reference[key]=value
            reference['uncertainty_'+unit]=u
    if len(reference)>1:
        row['reference']=reference
    elif not (args.still or args.motion is not None or args.trajectory):
        raise ValueError('No observation provided')
    row['observation_source']=args.source
    proposal=folder/('proposal-'+stamp()+'.json')
    write(proposal,row)
    collect([proposal])
    revision=folder/('evidence-'+stamp()+'.json')
    proposal.rename(revision)
    event(folder,'evidence',file=str(revision))

def compare(folders):
    from trial_sheet import collect
    rows=collect([current_sheet(p) for p in folders])
    for folder,row in zip(folders,rows,strict=True):
        meta=read(folder/'run.json')
        if row['kind']!=meta['kind'] or row['run_id']!=meta['id']:
            raise ValueError('Run identity changed')
        if read(Path(row['analysis'])/'quality.json')['hashes']!=read(folder/'verified.json')['hashes']:
            raise ValueError('Unexpected analysis source')
    if len({r['kind'] for r in rows})!=1:
        raise ValueError('Keep rehearsals separate from physical tests')
    dest=ROOT/'reports'/stamp()
    dest.mkdir(parents=True)
    write(dest/'manifest.json',rows)
    stream(dest,'comparison',isolated('python3','-B','cohort.py',dest/'manifest.json',dest/'results'))
    sessions=read(dest/'results/sessions.json')
    lines=['# Guided SparX comparison','']
    for row in sessions:
        lines.extend(summarize(row))
    report=dest/'report.md'
    report.write_text('\n'.join(lines)+'\n')
    for folder,row in zip(folders,sessions,strict=True):
        event(folder,'report',status=row['status'],file=str(report))
    if any(row['status']!='ok' for row in sessions):
        raise RuntimeError('Excluded trial. Review '+str(report))
    print(report.read_text(),flush=True)

def run_id(s):
    if not re.fullmatch('[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}',s):
        raise argparse.ArgumentTypeError('Use simple unique IDs')
    return s

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    sub.add_parser('check')
    sub.add_parser('status')
    for action in ['capture','rehearse','resume','compare','evidence']:
        p=sub.add_parser(action)
        p.add_argument('ids',nargs='+' if action=='compare' else 1,type=run_id)
        if action=='capture':
            p.add_argument('step',choices=PLAN)
            p.add_argument('--power',required=True,choices=['psu','battery'])
            p.add_argument('--ready',required=True,choices=['isolated','fixture','limited','commissioned'])
            p.add_argument('--live42',required=True,action='store_true')
            p.add_argument('--note',required=True)
            p.add_argument('--pair',default='')
            p.add_argument('--surface',default='unknown')
            p.add_argument('--speed',default='unknown')
            p.add_argument('--thermal',choices=['cold','warm','unknown'])
        if action=='rehearse':
            p.add_argument('--bag',type=Path,default=DATA/'bags/smoke-20261221-101259')
        if action=='evidence':
            p.add_argument('--source',required=True)
            labels=p.add_mutually_exclusive_group()
            labels.add_argument('--still',action='store_true')
            labels.add_argument('--motion')
            p.add_argument('--trajectory',type=Path)
            for key in ['angle','angle-unc','forward','lateral','xy-unc']:
                p.add_argument('--'+key,type=float)
    args=parser.parse_args()
    if args.action=='status':
        for file in sorted(ROOT.glob('runs/*/events.jsonl')):
            print(file.parent.name,file.read_text().splitlines()[-1])
        return
    if args.action=='capture':
        live_check(args,os.environ)
    with exclusive():
        preflight()
        if args.action=='check':
            return
        folders=[ROOT/'runs'/s for s in args.ids]
        folder=folders[0]
        if args.action in ('compare','evidence'):
            if args.action=='evidence':
                attach(folder,args)
            compare(folders)
            return
        if args.action!='resume':
            if args.action=='rehearse':
                meta=dict(kind='rehearsal',trial='parked',power='unknown',thermal='unknown',
                    speed='stationary',surface='unknown',pair='',note='Offline parked bag copy',seconds=0)
            else:
                trial,seconds,thermal=PLAN[args.step]
                if thermal!='unknown' and args.thermal and args.thermal!=thermal:
                    raise ValueError('Conflicting thermal labels')
                meta=dict(kind='physical',step=args.step,trial=trial,seconds=seconds,power=args.power,
                    ready=args.ready,thermal=args.thermal or thermal,space='42',surface=args.surface,
                    speed={'parked':'stationary','hand':'by hand'}.get(trial,args.speed),pair=args.pair,note=args.note)
            folder.mkdir(parents=True)
            meta.update(id=args.ids[0],created=stamp())
            write(folder/'run.json',meta)
        elif not (folder/'verified.json').exists():
            raise ValueError('No completed capture. Review retained logs and use a fresh ID for a new trial.')
        try:
            if args.action!='resume':
                acquire(folder,meta,getattr(args,'bag',None))
            if not (folder/'sheet.json').exists():
                analyze(folder)
            compare(folders)
        except (Exception,KeyboardInterrupt) as exc:
            event(folder,'stopped',reason=str(exc) or 'Interrupted')
            raise

if __name__=='__main__':
    main()
