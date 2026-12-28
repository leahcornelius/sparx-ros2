import numpy as np
from stall_report import IMU,stalls


def streams(on_robot=0,transport=0,callback=0,drop=False):
    """Two seconds of IMU and scan. Samples from 1.0 to 1.5 s are released together or dropped."""
    out={}
    offset=7_000_000_000  # Different robot clock
    for topic,step in ((IMU,5_000_000),('/scan',100_000_000)):
        h=np.arange(0,2_000_000_000,step,dtype=np.int64)
        s,r,c=h+2_000_000,h+30_000_000,h+30_100_000
        if topic==IMU:
            hit=(h>=1_000_000_000)&(h<1_500_000_000)
            if drop:
                h,s,r,c=[v[~hit] for v in (h,s,r,c)]
            else:
                late=np.where(hit,1_500_000_000-h,0)
                s,r,c=s+late*on_robot,r+late*(on_robot|transport),c+late*(on_robot|transport|callback)
        out[topic]=np.column_stack([c,c,h-offset,s-offset,r])
    return out


def test_each_stage():
    for key in ('on_robot','transport','callback'):
        rows=stalls(streams(**{key:1}))
        assert len(rows)==1 and rows[0]['held_at']==key
        assert rows[0]['header_gap_ms']==5 and rows[0]['other_topics']['/scan']>=4


def test_missing_measurements():
    row,=stalls(streams(drop=True))
    assert row['held_at'].startswith('not delayed') and row['header_gap_ms']>500


def test_clean():
    assert not stalls(streams())
