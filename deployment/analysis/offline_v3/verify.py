"""Check pinned baselines, compare isolated maps and draw the recorded yaw traces."""
import argparse
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from metrics import map_scores, read_csv


def load(p):
    return json.loads(p.read_text())


def verify(a):
    root = Path(__file__).resolve().parents[1]
    for name, kind in [('known-angle','raw'), ('ekf','old_ekf')]:
        if (root/(name+'-summary.json')).read_bytes() != (a/'135332'/kind/'summary.json').read_bytes():
            raise ValueError('Reference mismatch '+name)
    for sid in ('135332','101259'):
        d = a/sid
        inp = np.load(d/'tracks/inputs.npz')
        check = np.loadtxt(d/'check/yaw_deg.csv',delimiter=',',skiprows=1)
        np.testing.assert_allclose(inp['t'],check[:,0])
        for column,method in enumerate(['rf2o','gyro','ekf'],1):
            ns,pose = read_csv(d/'tracks'/(method+'.csv'))
            np.testing.assert_array_equal(ns,inp['stamps'])
            np.testing.assert_allclose(np.degrees(pose[:,2]-pose[0,2]),check[:,column],atol=1e-8)
    s = a.parent/'v3-slam'
    out = {}
    for group in ['known','smoke','imu','precise']:
        for folder in sorted(s.glob(group+'-*-?')):
            info = load(folder/'diagnostics.json')
            if (not all(info['validation'].values()) or info['domain_id']!=71
                    or info['discovery']!='LOCALHOST'):
                raise ValueError(folder)
            ref = s/(group+'-rf2o-1') if folder.name.endswith('-1') else s/(folder.name[:-1]+'1')
            score = map_scores(ref,folder)
            out[folder.name] = score
            print(folder.name,info['replayed_scans'],info['slam_pose_count'],
                  round(score['overlap']['occupied_iou'],4),round(score['overlap']['chamfer_mm'],3))
    return out


def plot(a, dest):
    fig, axes = plt.subplots(2,1,figsize=(10,6.6),layout='constrained')
    methods = [('rf2o','RF2O','#b43d24'),('ekf','Original EKF','#9a659b'),
               ('gyro','Fixed gyro','#1267a0'),('candidate','Gated increments','#008060')]
    for ax,sid,start,title in zip(axes,['135332','101259'],[96,5],
                  ['Bench • final pause','Parked • after initial calibration']):
        folder = a/sid/'tracks'
        t = np.load(folder/'inputs.npz')['t']
        for key,label,color in methods:
            h = np.degrees(read_csv(folder/(key+'.csv'))[1][:,2])
            ok = t>=start
            ref = h[ok & (t<108)].mean() if start==96 else h[ok][0]
            ax.plot(t[ok],h[ok]-ref,color=color,label=label,lw=1.55)
        if start==96:
            for x,y in [(96,108),(155,165)]:
                ax.axvspan(x,y,color='#8899aa',alpha=.14)
        ax.set_title(title,loc='left',fontsize=12,weight='bold')
        ax.set_ylabel('Heading change (°)')
        ax.grid(alpha=.17)
        ax.spines[['right','top']].set_visible(False)
    axes[1].set_xlabel('Seconds from first IMU sample')
    axes[0].legend(ncol=2,frameon=False,loc='lower left')
    fig.suptitle('SparX V3   /   Stationary heading on recorded data',fontsize=16,weight='bold')
    fig.savefig(dest/'heading.png',dpi=160)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('out',type=Path)
    p.add_argument('dest',type=Path)
    args=p.parse_args()
    score=verify(args.out)
    args.dest.mkdir()
    (args.dest/'maps.json').write_text(json.dumps(score,indent=2,allow_nan=False)+'\n')
    plot(args.out,args.dest)
