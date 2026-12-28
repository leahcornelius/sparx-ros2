"""Match Pi 4 drive stalls with camera stream stalls. Usage: compare_stalls.py <watch.txt> <OrbbecSDK.log>"""
import re,sys
from datetime import datetime as D,timezone as Z
f=lambda t:D.fromtimestamp(t,Z.utc).strftime('%H:%M:%S')
S=[]
for l in open(sys.argv[1]):
    a=l.split()
    if not a: continue
    if a[0]=='T' and len(a)==7: S.append(dict(t=float(a[1]),some=int(a[3]),H=[],k=None))
    elif S and a[0]=='K': S[-1]['k']=1
    elif S and a[0]=='H' and len(a)>=4 and a[2][0]=='D': S[-1]['H'].append(a[1]+' '+a[3])
drive=[]
for p,s in zip(S,S[1:]):
    x=(s['some']-p['some'])/1e6
    if x>.35:
        if drive and s['t']-drive[-1][1]<4: drive[-1][1]=s['t']; drive[-1][2]+=x; drive[-1][3]+=s['H']
        else: drive.append([p['t'],s['t'],x,list(s['H'])])
last={};late=[]
for l in open(sys.argv[2],errors='replace'):
    m=re.match(r'^\[(\d+)/(\d+) ([\d:.]+)\].*\] (\w+) (Streaming|backend).*=',l)
    if not m: continue
    t=D.strptime(f'2026-{m[1]}-{m[2]} {m[3]}','%Y-%m-%d %H:%M:%S.%f').replace(tzinfo=Z.utc).timestamp(); k=m[4]+(' in' if m[5]=='backend' else '')
    if k in last and t-last[k]>5.35 and S[0]['t']<t<S[-1]['t']: late.append((t,k,t-last[k]-5))
    last[k]=t
cam=[]
for t,k,x in late:
    if cam and t-cam[-1][0]<6: cam[-1][1].append((k,round(x,1))); cam[-1][2]=t
    else: cam.append([t,[(k,round(x,1))],t])
print('watch',f(S[0]['t']),'to',f(S[-1]['t']),'camera log ends',f(max(last.values())))
print('drive stalls',len(drive),'total %.0f s'%sum(d[2] for d in drive),'share of time %.1f%%'%(100*(S[-1]['some']-S[0]['some'])/1e6/(S[-1]['t']-S[0]['t'])))
used=set()
for a,b,x,h in drive:
    hit=[i for i,c in enumerate(cam) if a-1<=c[0]<=b+6]; used|=set(hit)
    print(f' {f(a)}-{f(b)} stalled {x:.1f} s, camera thread on disk in {len(h)} samples,',' ; '.join(f(cam[i][0])+' '+str(cam[i][1]) for i in hit) or 'no camera stall')
print('camera stalls',len(cam),'outside drive stalls:',[(f(c[0]),c[1]) for i,c in enumerate(cam) if i not in used])
