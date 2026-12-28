"""Audit the comparison bundle. Run after paired, control, stress, ROS and phases."""
import hashlib
from pathlib import Path
import json
import sys
import numpy as np
from experiment import save
from field import offline

def read(path):
    return json.loads(path.read_text())

def verify(root):
    data=Path.home()/'sparx-data'
    inventory=read(data/'analysis/v3/inventory.json')
    for name,d in inventory.items():
        hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (data/'bags'/name).glob('*.mcap')}
        if not hashes or hashes!=d['hashes']:
            raise ValueError('Changed recording '+name)
    result={}
    for sid,ros in [('135332','ros3'),('101259','ros1'),('130525','ros2')]:
        measurements=read(root/ros/'transport.json')
        err=read(root/ros/'comparison.json')['max_abs_xy_yaw']
        if measurements['discard'] or max(err)>1e-9 or not read(root/ros/'quality.json')['pass']:
            raise ValueError('ROS failure '+sid)
        with np.load(data/'analysis/v3'/sid/'tracks/inputs.npz') as inputs:
            if measurements['poses']!=len(inputs['t']):
                raise ValueError('Pose count')
        phases=[read(root/'phases'/f'{sid}-{k}'/'score.json') for k in range(5)]
        original=read(root/sid/'held.json')['scores']
        report={}
        for method in phases[0]['scores']:
            values=[d['scores'][method] for d in phases]
            np.testing.assert_allclose(values[-1],original[method]['forward'],rtol=0,atol=1e-10)
            report[method]=dict(mean=np.mean(values),minimum=min(values),maximum=max(values))
            if method.startswith('mid_'):
                diff=np.array(values)-[d['scores']['header_'+method[4:]] for d in phases]
                report[method].update(improved=int(sum(diff<0)),deltas=diff.tolist())
        result[sid]=dict(held_counts=[int(d['test']) for d in phases],scores=report,
                         max_pose_error=err,counts=measurements['counts'])
    for path in (root/'slam').glob('*/diagnostics.json'):
        d=read(path)
        if d['exit_code'] or d['replayed_scans']!=1695 or d['slam_pose_count']<2:
            raise ValueError(str(path))
    if read(root/'slam/repeat.json')['overlap']['occupied_iou']!=1.:
        raise ValueError('SLAM repeat changed')
    save(root/'audit.json',result)

if __name__=='__main__':
    offline()
    verify(Path(sys.argv[1]))
