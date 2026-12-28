"""Prepare offline cohort manifests. Never contacts ROS or modifies a recording."""
import argparse
import json
import math
from pathlib import Path

def read(path):
    return json.loads(path.read_text())

def draft(folder):
    folder=folder.expanduser().resolve()
    quality=read(folder/'quality.json')
    result=read(folder/'result.json')
    if not quality['pass']:
        raise ValueError('Failed acquisition')
    bag=Path(result['bag'])
    session=bag.parent/'trial.json'
    metadata=read(session) if session.is_file() else {}
    if metadata.get('trial',result['trial'])!=result['trial']:
        raise ValueError('Analysis and recorded trial labels disagree')
    imu=quality['/camera/gyro_accel/sample']
    import numpy as np
    with np.load(folder/'tracks/inputs.npz') as data:
        end=float(data['t'][-1])
    return dict(analysis=str(folder),trial=result['trial'],power=metadata.get('power','unknown'),
                thermal='',surface='',speed='',pair='',note=metadata.get('note',''),
                first_imu_ns=imu['first_ns'],duration_s=quality['duration_s'],
                settled_windows_s=[[5,9],[end-7,end-2]],warnings=result['warnings'],
                motion=[],trajectory='',reference={})

def collect(paths):
    rows=[]
    seen=set()
    for path in paths:
        row=read(path)
        original=draft(Path(row['analysis']))
        for key in ('analysis','trial','first_imu_ns','duration_s','settled_windows_s'):
            if row[key]!=original[key]:
                raise ValueError(f'{path} changed {key}')
        if original['power']!='unknown' and row['power']!=original['power']:
            raise ValueError('Wrong supply')
        if row['analysis'] in seen:
            raise ValueError('Repeated analysis')
        seen.add(row['analysis'])
        if any(not row[k].strip() for k in ('thermal','surface','speed','power')):
            raise ValueError('Fill thermal, surface, speed and power. Use unknown if needed.')
        previous=0
        for start,end,state in row['motion']:
            if not previous<=start<end<=row['duration_s'] or state not in ('still','moving'):
                raise ValueError('Check motion windows against duration_s')
            previous=end
        ref=row['reference']
        if ref:
            keys={'change_deg','forward_m','lateral_m'} & set(ref)
            if not keys or not ref.get('source'):
                raise ValueError('Supply a measured reference with its source')
            for key in keys:
                uncertainty=ref['uncertainty_'+key.split('_')[-1]]
                if not math.isfinite(ref[key]) or not math.isfinite(uncertainty) or uncertainty<0:
                    raise ValueError('Invalid reference or uncertainty')
        if row['trajectory']:
            p=Path(row['trajectory']).expanduser()
            if not p.is_absolute() or not p.is_file():
                raise ValueError('Use an existing absolute WSL trajectory path')
        rows.append(row)
    return rows

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='mode',required=True)
    new=sub.add_parser('new')
    new.add_argument('analysis',type=Path)
    combine=sub.add_parser('collect')
    combine.add_argument('sheets',type=Path,nargs='+')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    data=draft(args.analysis) if args.mode=='new' else collect(args.sheets)
    with args.out.open('x') as f:
        json.dump(data,f,indent=2,allow_nan=False)
        f.write('\n')
    print(args.out)
