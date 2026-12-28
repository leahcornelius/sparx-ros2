"""Run after field analysis. JSON manifest is an array, one row per acquisition."""
from collections import defaultdict
import json
from pathlib import Path
import sys
import numpy as np
from field import offline,score,read_csv,save
from paired import evaluate
from reference import load_reference, compare
from experiment import read_bag,stamp_ns
from buffered import query

def classify(events,windows,end):
    previous=0
    rest=[]
    for a,b,state in windows:
        if not previous<=a<b<=end or state not in ('still','moving'):
            raise ValueError('Invalid motion labels')
        if state=='still' and b-a>=5:
            rest.append((a,b))
        previous=b
    labels=[]
    for q,_ in events:
        if any(state=='moving' and a<q and b>q-5 for a,b,state in windows):
            labels.append('moving')
        elif any(a<=q-5 and b>=q for a,b in rest):
            labels.append('still')
        else:
            labels.append('unknown')
    lock=events[0][0] if events else None
    return dict(lock_s=lock,lock_label=labels[0] if labels else 'missing',
        moving_updates=labels[1:].count('moving'),unknown_updates=labels[1:].count('unknown'),
        missed_initial_rest=None if not rest else lock is None or lock>rest[0][1],
        age_s=end-events[-1][0] if events else None)

def errors(metrics,ref):
    if not ref:
        return {}
    if not ref.get('source'):
        raise ValueError('Supply independent reference provenance')
    result={}
    for key,unit in [('change_deg','deg'),('forward_m','m'),('lateral_m','m')]:
        if key in ref:
            uncertainty=ref['uncertainty_'+unit]
            if not np.isfinite([ref[key],uncertainty]).all() or uncertainty<0:
                raise ValueError('Bad reference')
            result[key]=metrics[key]-ref[key]
    return result

def aggregate(rows):
    groups=defaultdict(list)
    matches=defaultdict(dict)
    for row in rows:
        if row['status']!='ok':
            continue
        meta=row['meta']
        for method,d in row['results'].items():
            if not d['eligible']:
                continue
            for metric,value in d['errors'].items():
                base=(meta['power'],meta['surface'],meta['speed'],method,metric)
                condition=(row['trial'],meta['thermal'])
                groups[base+condition].append(abs(value))
                if meta.get('pair'):
                    key=base+(meta['pair'],)
                    if condition in matches[key]:
                        raise ValueError('Duplicate matched trial')
                    matches[key][condition]=abs(value)
    pairs=[]
    for key,values in matches.items():
        for (trial,temp),v in values.items():
            for target in [('cw',temp),(trial,'warm')]:
                if target not in values or target==(trial,temp):
                    continue
                if (target[0]!=trial and trial!='ccw') or (target[1]!=temp and temp!='cold'):
                    continue
                pairs.append(dict(key=key,first=[trial,temp],second=target,
                                  second_minus_first_abs_error=values[target]-v))
    return dict(groups=[dict(key=k,n=len(v),median_abs=np.median(v),worst_abs=max(v))
                        for k,v in groups.items()],pairs=pairs)

def session(meta,out,seen):
    src=Path(meta['analysis']).expanduser()
    quality=json.loads((src/'quality.json').read_text())
    if not quality['pass']:
        raise ValueError('Failed acquisition')
    hashes=set(quality['hashes'].values())
    if not hashes or seen.intersection(hashes):
        raise ValueError('Missing hash or duplicate bag')
    seen.update(hashes)
    original=json.loads((src/'result.json').read_text())
    trial=original['trial']
    bag=Path(original['bag'])
    import hashlib
    if quality['hashes']!={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bag.glob('*.mcap')}:
        raise ValueError('Source bag changed')
    evaluate(bag,src,out,'field')
    methods=json.loads((out/'tracks/paired.json').read_text())['methods']
    maps=json.loads((out/'held.json').read_text())['scores']
    with np.load(src/'tracks/inputs.npz') as data:
        t,end=data['t'],data['u'][-1]
    results={}
    ref=None
    if meta.get('trajectory'):
        ref=load_reference(meta['trajectory'])
        rec,_=read_bag(bag)
        duration={stamp_ns(m.header):(len(m.ranges)-1)*m.time_increment for _,m in rec['/scan']}
    for name in maps:
        if name in methods:
            path=read_csv(out/'tracks'/(name+'.csv'))[1]
            metrics=score(t,path,trial)
            events=methods[name]['events']
            fallback=methods[name]['fallback']
        else:
            metrics=original['methods'][name]
            events=[]
            fallback=None
            if name=='auto_gyro':
                events=[(e['t'],e['bias_rad_s']) for e in json.loads((src/'tracks/calibration.json').read_text())
                        if e['type'] in ('lock','update')]
                fallback=original['fallback_intervals']
        calibration=classify(events,meta.get('motion',[]),end)
        eligible=not original['warnings'] and trial!='startup'
        if name in methods or name=='auto_gyro':
            eligible &= calibration['lock_label'] not in ('moving','missing') and calibration['lock_s']<=9 and not calibration['moving_updates']
        results[name]=dict(metrics=metrics,errors=errors(metrics,meta.get('reference')),
            calibration=calibration if name in methods or name=='auto_gyro' else None,
            fallback=fallback,forward=maps[name]['forward'],eligible=eligible)
        if ref is not None:
            ns,poses=read_csv((out if name in methods else src)/'tracks'/(name+'.csv'))
            mid=np.array([query(x,duration[s],True) for x,s in zip(t,ns,strict=True)])
            results[name]['trajectory']={'header':compare(ref,t,poses),'mid':compare(ref,mid,poses)}
    return dict(status='ok',meta=meta,trial=trial,warnings=original['warnings'],results=results)

def main(manifest,out):
    offline()
    out.mkdir()
    rows=[]
    seen=set()
    for i,meta in enumerate(json.loads(manifest.read_text())):
        try:
            for key in ('power','surface','speed','thermal'):
                if not meta.get(key):
                    raise ValueError('Missing '+key)
            rows.append(session(meta,out/str(i),seen))
        except (OSError,ValueError,KeyError,RuntimeError,AssertionError) as exc:
            rows.append(dict(status='excluded',reason=str(exc),meta=meta))
    save(out/'sessions.json',rows)
    save(out/'summary.json',aggregate(rows))

if __name__=='__main__':
    main(*map(Path,sys.argv[1:]))
