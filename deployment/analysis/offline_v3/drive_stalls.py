import glob
from datetime import datetime as D,timezone as Z
from collections import Counter
f=lambda t:D.fromtimestamp(t,Z.utc).strftime('%H:%M:%S.%f')[:-4]
w=sorted(glob.glob('/mnt/c/Users/leahc/Documents/ChatGPT/SparX/SparX-V3-offline/evidence/camera-watch-*.txt'))[-1]
S=[]
for l in open(w):
    a=l.split()
    if not a: continue
    if a[0]=='T' and len(a)==7: S.append(dict(t=float(a[1]),some=int(a[3]),full=int(a[4]),H={},D=[],k=None))
    elif S and a[0]=='K': S[-1]['k']=list(map(int,a[2:]))
    elif S and a[0]=='H' and len(a)>=4: S[-1]['H'][a[1]]=(a[2],a[3])
    elif S and a[0]=='D': S[-1]['D'].append(a[-1]+':'+(a[3] if len(a)>3 else ''))
S=[s for s in S if s['k']]
core=['104775','104777','104801','104802','104803','104804','104805','104808','104811']
def row(p,s): return '%s io+%.2f wr %d wait %d ms infl %d'%(f(s['t']),(s['some']-p['some'])/1e6,s['k'][2]-p['k'][2],s['k'][3]-p['k'][3],s['k'][4])
print('--- 12:15 freeze')
for p,s in zip(S,S[1:]):
    if '12:15:42'<=f(s['t'])<='12:15:56': print(row(p,s),{c[-3:]:'/'.join(s['H'].get(c,('gone','')))[:24] for c in core if s['H'].get(c,('S','x'))[0][0]!='S' or s['H'][c][1]!='futex_wait_queue'},'blocked',s['D'][:5])
print('--- all drive stalls (io pressure >0.35 s in a sample), grouped')
g=[]
for p,s in zip(S,S[1:]):
    if (s['some']-p['some'])/1e6>.35:
        d=[(c,s['H'][c][1]) for c in s['H'] if s['H'][c][0][0]=='D']
        if g and s['t']-g[-1][1]<4: g[-1][1]=s['t']; g[-1][2]+=(s['some']-p['some'])/1e6; g[-1][3]+=d
        else: g.append([p['t'],s['t'],(s['some']-p['some'])/1e6,d])
for a,b,x,d in g: print(' ',f(a),'-',f(b),'stalled %.1f s'%x,'camera threads in disk wait',Counter(d).most_common(3))
print('span',f(S[0]['t']),f(S[-1]['t']),'camera D states overall',Counter((c,v[1]) for s in S for c,v in s['H'].items() if v[0][0]=='D'))
