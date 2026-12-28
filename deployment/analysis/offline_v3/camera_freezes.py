# Test: do silent periods end with several threads logging at once (shared block), and how long are they?
import re
from datetime import datetime as D
from pathlib import Path
L=sorted((Path('/mnt/c/Users/leahc/Documents/ChatGPT/SparX/SparX-V3-offline/evidence')).glob('camera-sdk-*.log'))[-1]
pat=re.compile(r'^\[\d+/\d+ (\S+)\]\[(\w+)\]\[(\d+)\]\[([^\]]+)\] (.*)')
P=[(D.strptime(m[1],'%H:%M:%S.%f'),m[3],m[4],m[5]) for m in map(pat.match,open(L,errors='replace')) if m]
# Each stream thread logs about every 5.00 s. Overdue time = extra delay of that heartbeat.
last={};late=[]
for t,th,src,msg in P:
    m=re.search(r'\] (\w+) (Streaming|backend)',msg)
    if not m: continue
    k=(m[1],m[2]); 
    if k in last:
        dt=(t-last[k][0]).total_seconds()
        if 5.35<dt<40: late.append((t,k,dt-5.0,th))
    last[k]=(t,)
g=[]
for x in late:
    if g and (x[0]-g[-1][0][0]).total_seconds()<6: g[-1].append(x)
    else: g.append([x])
print('freezes where a heartbeat was >0.35 s overdue:',len(g))
for q in g: print(q[0][0].strftime('%H:%M:%S.%f')[:-3],'max overdue %.1f s'%max(x[2] for x in q),'streams',sorted({x[1][0] for x in q}),'released within %.0f ms'%((q[-1][0]-q[0][0]).total_seconds()*1000))
