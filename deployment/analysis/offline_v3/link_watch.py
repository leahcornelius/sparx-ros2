"""Passive local TCP metadata only. Never connects to the guard."""
import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import re
import subprocess
import time

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--seconds', type=int, default=120)
p.add_argument('--port', type=int, default=18873)
args=p.parse_args()
if not 5 <= args.seconds <= 1800 or not 1 <= args.port <= 65535:
    p.error('Check duration and Studio port')
dest=Path.home()/'sparx-data/analysis'/datetime.now(timezone.utc).strftime('link-%Y%m%dT%H%M%SZ.csv')
start=time.monotonic()
prev=None
drops=0
with dest.open('x') as f:
    writer=csv.writer(f)
    writer.writerow(['utc','elapsed_s','guard_local_ports','studio_client_ports','last_rx_ms','retrans'])
    while time.monotonic()-start < args.seconds:
        lines=subprocess.check_output(['ss','-tniH','state','established',
              f'( dport = :9443 or sport = :{args.port} )'],text=True).splitlines()
        clients,guards,rx,rt=[],[],[],[]
        for i,line in enumerate(lines):
            if not line or line[0].isspace():
                continue
            local,remote=line.split()[2:4]
            if remote.endswith(':9443'):
                guards.append(local.split(':')[-1])
                if i+1<len(lines):
                    rx.extend(re.findall(r'\blastrcv:(\d+)',lines[i+1]))
                    rt.extend(re.findall(r'\bretrans:([0-9/]+)',lines[i+1]))
            else:
                clients.append(remote.split(':')[-1])
        ports=sorted(guards)
        elapsed=round(time.monotonic()-start,3)
        writer.writerow([datetime.now(timezone.utc).isoformat(),elapsed,*[' '.join(a) for a in (ports,sorted(clients),rx,rt)]])
        if ports != prev:
            if prev:
                drops+=1
            print(elapsed,'guard sockets',len(ports),'Studio sockets',len(clients),flush=True)
            prev=ports
        time.sleep(.12)
print(dest,'observed guard connection changes after establishment',drops)
print('Socket presence alone cannot verify arming or stopping.')
