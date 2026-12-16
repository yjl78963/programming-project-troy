#!/usr/bin/env python3
"""Instrument unchanged policy callables during a new raw replay, not old outputs.

The same opt-in wall/thread CPU decorator is installed on both feature variants.
Instrumentation is local; report it separately from uninstrumented runs.
"""
import argparse
import json
import os
from pathlib import Path
import runpy
import sys
from collections import defaultdict

ROOT=Path(__file__).resolve().parents[1]
for package in ('pp_tracking','pp_planning','pp_safety','pp_integration'):
    sys.path.insert(0,str(ROOT/'src'/package))
from replay_uncertain_policy import stats,write
from replay_recorded_recovery import digest


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--timing-output',type=Path,required=True)
    a,forward=p.parse_known_args()
    if a.timing_output.exists():raise ValueError('TIMING_OUTPUT_EXISTS')
    a.timing_output.mkdir(parents=True)
    os.environ['TROY_PIPELINE_TIMING_DIR']=str(a.timing_output.resolve())
    from pp_tracking.pipeline_timing import measure
    from pp_tracking.lidar_continuation import Continuation
    from pp_planning.presentation_yield import TimedObservationYield
    from pp_planning.risk_node import RiskEvaluator
    for cls,methods,prefix in ((Continuation,('candidates','grounded','refresh'),'fusion.continuation'),
            (TimedObservationYield,('supported_clearance',),'risk.continuation'),
            (RiskEvaluator,('continuation_evidence','continued_object_copy','inflate_continued_people'),'risk.continuation')):
        for name in methods:setattr(cls,name,measure(prefix+'.'+name)(getattr(cls,name)))
    sys.argv=[str(ROOT/'scripts/replay_uncertain_policy.py'),*forward]
    code=0
    try:runpy.run_path(str(ROOT/'scripts/replay_uncertain_policy.py'),run_name='__main__')
    except SystemExit as exc:code=exc.code
    finally:
        groups=defaultdict(list);cpu=defaultdict(list)
        for path in a.timing_output.glob('spans-*.jsonl'):
            for line in path.open():
                r=json.loads(line);groups[r['stage']].append(r['elapsed_ms']);cpu[r['stage']].append(r['thread_cpu_ms'])
        write(a.timing_output/'summary.json',dict(replay_exit_code=code,instrumentation_source_sha256=digest(Path(__file__)),
            elapsed_ms={k:stats(v) for k,v in groups.items()},thread_cpu_ms={k:stats(v) for k,v in cpu.items()},
            nested_spans_are_not_additive=True,C3_inference_included=False,CARLA_runs=0))
    return code


if __name__=='__main__':raise SystemExit(main())
