#!/usr/bin/env python3
"""Measure current Fusion drain executions on explicit synthetic clouds; no 20 Hz claim."""
import argparse
import ast
from collections import Counter
from contextlib import ExitStack
from functools import wraps
from unittest.mock import patch
import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import time
from pp_tracking.partial_fusion import PartialObservationFusion
from pp_tracking.partial_position_core import PartialPositionFusion
from pp_tracking import fusion_node, fusion_tracking_core
from pp_tracking.fusion_ros_adapter import xyz_layout
import check_fusion_ros as F


class MeasuredFusion(PartialObservationFusion):
    def __init__(self, **kwargs):
        self.measurements=[]
        super().__init__(**kwargs)

    def drain(self):
        key=self.last_key; active=self.pending is not None and self.done!=key
        self.stages={}
        wall=time.perf_counter_ns(); cpu=time.thread_time_ns()
        try:return super().drain()
        finally:
            if active and self.done==key:
                self.measurements.append(dict(tick=key[0],wall_ns=time.perf_counter_ns()-wall,
                                              thread_cpu_ns=time.thread_time_ns()-cpu,stages=self.stages))

    def finish(self, *args, **kwargs):
        wall=time.perf_counter_ns();cpu=time.thread_time_ns()
        try:return super().finish(*args, **kwargs)
        finally:
            if hasattr(self, 'stages'):
                self.stages['finish_publish']=dict(wall_ns=time.perf_counter_ns()-wall,
                                                   thread_cpu_ns=time.thread_time_ns()-cpu)


def reference_xyz(msg, maximum):
    """Checkpoint scalar decoder retained for before/after measurement only."""
    fields,sizes=xyz_layout(msg,maximum)
    readers=[(struct.Struct(('>' if msg.is_bigendian else '<')+sizes[fields[n].datatype][0]),
              fields[n].offset) for n in ('x','y','z')]
    return tuple(tuple(reader.unpack_from(msg.data,row*msg.row_step+col*msg.point_step+offset)[0]
                       for reader,offset in readers)
                 for row in range(msg.height) for col in range(msg.width))


REFERENCE_COMMIT = '8b5d2168040d6e96b77f87cd7720713051ced591'


def reference_fuse():
    """Load only the trusted checkpoint's fuse function for an explicit comparison."""
    root = Path(__file__).resolve().parents[1]
    raw = subprocess.check_output(['git', 'show', REFERENCE_COMMIT+
        ':src/pp_tracking/pp_tracking/fusion_distance_core.py'], cwd=root, text=True)
    tree = ast.parse(raw)
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'fuse')
    namespace = dict(vars(fusion_tracking_core))
    from pp_tracking import fusion_distance_core
    namespace.update(vars(fusion_distance_core))
    exec(compile(ast.Module(body=[function], type_ignores=[]), '<checkpoint-fuse>', 'exec'), namespace)
    return namespace['fuse']


def timed(function, node, name):
    @wraps(function)
    def call(*args, **kwargs):
        wall=time.perf_counter_ns();cpu=time.thread_time_ns()
        try:return function(*args, **kwargs)
        finally:
            elapsed_wall=time.perf_counter_ns()-wall;elapsed_cpu=time.thread_time_ns()-cpu
            stage=node.stages.setdefault(name,dict(wall_ns=0,thread_cpu_ns=0,calls=0))
            stage['wall_ns']+=elapsed_wall;stage['thread_cpu_ns']+=elapsed_cpu;stage['calls']+=1
    return call


def stats(rows, key):
    values=sorted(row[key]/1e6 for row in rows)
    return dict(samples=len(values),p95_ms=values[math.ceil(.95*len(values))-1],
                maximum_ms=max(values),over_40ms=sum(v>40. for v in values),over_50ms=sum(v>50. for v in values))


def run(frames, reference_decoder=False, unique_points=False, reference_projection=False):
    F.FusionTracker=MeasuredFusion
    cases=[]
    for point_count in (1000,10000,50000):
        h=F.Harness()
        try:
            original=h.packet
            def packet(*args,**kwargs):
                result=original(*args,**kwargs);cloud=result['points']
                count=cloud.width*cloud.height
                cloud.data=bytes(cloud.data)+(b''.join(struct.pack('<ffff',i*.001,0.,-10.,0.) for i in range(point_count-count))
                    if unique_points else struct.pack('<ffff',0.,0.,-10.,0.)*(point_count-count))
                cloud.width=point_count;cloud.height=1;cloud.row_step=point_count*cloud.point_step
                return result
            h.packet=packet
            with ExitStack() as stack:
                decoder=reference_xyz if reference_decoder else fusion_node.xyz_points
                stack.enter_context(patch.object(fusion_node,'xyz_points',timed(decoder,h.node,'decode')))
                stack.enter_context(patch.object(PartialPositionFusion,'update',
                    timed(PartialPositionFusion.update,h.node,'core_update_inclusive')))
                stack.enter_context(patch.object(fusion_tracking_core,'fuse',
                    timed(reference_fuse() if reference_projection else fusion_tracking_core.fuse,h.node,'projection_support_inclusive')))
                for tick in range(1,frames+3):
                    h.send(tick,before=True);h.status(tick);h.flush(.01)
            measured=[m for m in h.node.measurements if m['tick']>2]
            assert len(measured)==frames
            statuses=[s['reason'] for s in h.statuses if s['tick']>2]
            cases.append(dict(point_count=point_count,frames=frames,status_counts=dict(Counter(statuses)),
                              final_drain_wall=stats(measured,'wall_ns'),final_drain_thread_cpu=stats(measured,'thread_cpu_ns'),
                              measurements=measured,objects_published=sum(m.tick>2 for m in h.outputs),
                              stage_wall={name:stats([m['stages'][name] for m in measured if name in m['stages']],'wall_ns')
                                  for name in sorted({name for m in measured for name in m['stages']})},
                              stage_thread_cpu={name:stats([m['stages'][name] for m in measured if name in m['stages']],'thread_cpu_ns')
                                  for name in sorted({name for m in measured for name in m['stages']})},
                              semantic_outputs=h.result()))
            print('CURRENT_FUSION_PROFILE',point_count,cases[-1]['final_drain_wall'],flush=True)
        finally:h.close()
    root=Path(__file__).resolve().parents[1]
    return dict(status='profiled',cases=cases,synthetic_inputs=True,sequential_injection=True,
                decoder='checkpoint_scalar' if reference_decoder else 'record_unpack',unique_points=unique_points,
                projection='checkpoint_scalar' if reference_projection else 'early_gates_and_seen',
                reference_commit=REFERENCE_COMMIT,profiler_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                stage_scope='core_update includes projection_support; stages are nested, not additive; finish includes ROS publish calls only',
                clocks={'wall':'perf_counter_ns','CPU':'thread_time_ns'},
                scope='Final Fusion drain call: validation/conversion/core/publish; excludes DDS/input waits, prior drain attempts, detector, Risk, control',
                whole_pipeline_20hz_validated=False,original_sensor_bag_replayed=False,
                source_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
                    for folder in ('pp_tracking','pp_planning','pp_safety')
                    for p in (root/'src'/folder/folder).glob('*.py')})


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--frames',type=int,default=12);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--reference-decoder',action='store_true');p.add_argument('--unique-points',action='store_true')
    p.add_argument('--reference-projection',action='store_true')
    a=p.parse_args()
    if not 5<=a.frames<=100:p.error('frames must be5..100')
    r=run(a.frames,a.reference_decoder,a.unique_points,a.reference_projection);a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(r,indent=2)+'\n')
