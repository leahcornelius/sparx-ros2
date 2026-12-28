"""Long passive stationary recording to catch an intermittent stall. Same recorder, no acceptance claim."""
import argparse
from datetime import datetime, timezone
import json
import os
import shutil

import field
import guide
from stall_report import health, load, stalls


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--live42',action='store_true',required=True)
    p.add_argument('--ready',choices=['isolated'],required=True)
    p.add_argument('--minutes',type=int,required=True)
    p.add_argument('--note',required=True)
    args=p.parse_args(argv)
    # PSU, stationary only. Same environment and readiness guard as the guided steps.
    args.step,args.power='control','psu'
    guide.live_check(args,os.environ)
    if not 1<=args.minutes<=60:
        raise ValueError('1 to 60 minutes')
    if shutil.disk_usage(field.ROOT).free<5*1024**3:
        raise RuntimeError('Less than 5 GiB free')
    with guide.exclusive():
        date=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        session=field.ROOT/'field'/f'{date}-psu-soak'
        session.mkdir(parents=True)
        field.save(session/'trial.json',dict(trial='soak',power='psu',seconds=args.minutes*60,
                                             note=args.note,start_utc=date,domain=42))
        print('Session',session,flush=True)
        try:
            field.collect(session,args.minutes*60,42)
        finally:
            # A stopped run still holds useful evidence.
            data=load(session/'arrivals.csv')
            if data:
                report=dict(stalls=stalls(data),health=health(session/'health.csv'))
                field.save(session/'stall-report.json',report)
                print(json.dumps(report,indent=1),flush=True)


if __name__=='__main__':
    main()
