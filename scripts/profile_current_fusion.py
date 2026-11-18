#!/usr/bin/env python3
"""Measure current Fusion drain executions on explicit synthetic clouds; no 20 Hz claim."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import time
from pp_tracking.partial_fusion import PartialObservationFusion
import check_fusion_ros as F


class MeasuredFusion(PartialObservationFusion):
    def __init__(self, **kwargs):
        self.measurements=[]
        super().__init__(**kwargs)

    def drain(self):
        key=self.last_key; active=self.pending is not None and self.done!=key
        wall=time.perf_counter_ns(); cpu=time.thread_time_ns()
        try:return super().drain()
        finally:
            if active and self.done==key:
                self.measurements.append(dict(tick=key[0],wall_ns=time.perf_counter_ns()-wall,
                                              thread_cpu_ns=time.thread_time_ns()-cpu))


def stats(rows, key):
    values=sorted(row[key]/1e6 for row in rows)
    return dict(samples=len(values),p95_ms=values[math.ceil(.95*len(values))-1],
                maximum_ms=max(values),over_40ms=sum(v>40. for v in values),over_50ms=sum(v>50. for v in values))


def run(frames):
    F.FusionTracker=MeasuredFusion
    cases=[]
    for point_count in (1000,10000,50000):
        h=F.Harness()
        try:
            original=h.packet
            def packet(*args,**kwargs):
                result=original(*args,**kwargs);cloud=result['points']
                count=cloud.width*cloud.height
                cloud.data=bytes(cloud.data)+struct.pack('<ffff',0.,0.,-10.,0.)*(point_count-count)
                cloud.width=point_count;cloud.height=1;cloud.row_step=point_count*cloud.point_step
                return result
            h.packet=packet
            for tick in range(1,frames+3):
                h.send(tick,before=True);h.status(tick)
            measured=[m for m in h.node.measurements if m['tick']>2]
            assert len(measured)==frames
            statuses=[s['reason'] for s in h.statuses if s['tick']>2]
            cases.append(dict(point_count=point_count,frames=frames,status_counts=dict(Counter(statuses)),
                              final_drain_wall=stats(measured,'wall_ns'),final_drain_thread_cpu=stats(measured,'thread_cpu_ns'),
                              measurements=measured,objects_published=sum(m.tick>2 for m in h.outputs)))
            print('CURRENT_FUSION_PROFILE',point_count,cases[-1]['final_drain_wall'],flush=True)
        finally:h.close()
    root=Path(__file__).resolve().parents[1]
    return dict(status='profiled',cases=cases,synthetic_inputs=True,sequential_injection=True,
                clocks={'wall':'perf_counter_ns','CPU':'thread_time_ns'},
                scope='Final Fusion drain call: validation/conversion/core/publish; excludes DDS/input waits, prior drain attempts, detector, Risk, control',
                whole_pipeline_20hz_validated=False,original_sensor_bag_replayed=False,
                source_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
                    for folder in ('pp_tracking','pp_planning','pp_safety')
                    for p in (root/'src'/folder/folder).glob('*.py')})


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--frames',type=int,default=12);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if not 5<=a.frames<=100:p.error('frames must be5..100')
    r=run(a.frames);a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(r,indent=2)+'\n')
