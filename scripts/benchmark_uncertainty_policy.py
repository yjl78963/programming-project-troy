#!/usr/bin/env python3
"""Synthetic incremental policy CPU cost, not perception-to-judgment or a 50ms claim."""
import argparse
import ast
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
for p in ('pp_tracking','pp_planning'):sys.path.insert(0,str(ROOT/'src'/p))
from pp_planning import risk_integration as current
from pp_planning.uncertain_object_core import Policy,decode,assess
from pp_planning.risk_core import RiskPolicy
from pp_planning.pedestrian_core import PedestrianPolicy
from replay_uncertain_policy import stats


def run(iterations,objects,segments):
    raw=subprocess.check_output(['git','show','fa05b8948f49b72b5aaaca9a574c40f450e6ede0:src/pp_planning/pp_planning/risk_integration.py'],cwd=ROOT,text=True)
    namespace=dict(vars(current));exec(compile(ast.parse(raw),'<PR6 baseline>','exec'),namespace)
    old=namespace['RiskCoordinator']
    braking=RiskPolicy(4.,1.,2.,2.,2.,2.,1.);pedestrian=PedestrianPolicy(braking,1.,.3,.2,3.,50.,.5,.1,2,1.5,.3)
    route=[(float(i*2),0.,1.,0.,2.,float(i*2)) for i in range(segments)]
    def payload(tick):
        return json.dumps(dict(schema='troy.object-evidence.v1',stream_id='e'*32,tick=tick,stamp_ns=10**10+tick*50_000_000,
            known_objects=[],detection_gap=False,measurement_times_refreshed_by_uncertainty=False,
            uncertain_objects=[dict(detection_index=i,reason='INSUFFICIENT_POINTS',
                box=dict(class_name='person',score=.8,xmin=float(i*10),xmax=float(i*10+5),ymin=300.,ymax=400.),
                anchor=None) for i in range(objects)]))
    results={}
    for label,core in [('PR6_hold',old(braking,pedestrian)),('new_decode_assess_compose',current.RiskCoordinator(braking,pedestrian))]:
        values=[]
        for tick in range(1,iterations+101):
            text=payload(tick);zone=current.Frame(tick,current.ZoneData(8.33,(),3.),True);rule=current.Frame(tick,False,True)
            begin=time.perf_counter_ns()
            if label=='PR6_hold':
                hold=namespace['ObservationHold']('synthetic')
                frame=namespace['Frame'](tick,hold,True)
                z=namespace['Frame'](tick,namespace['ZoneData'](8.33,(),3.),True);r=namespace['Frame'](tick,False,True)
                answer=core.evaluate(tick,0.,0.,z,frame,r)
            else:
                data=decode(text,tick,10**10+tick*50_000_000);proof=assess(data,route,0.,0.,braking,pedestrian)
                answer=core.evaluate(tick,0.,0.,zone,current.Frame(tick,current.ObservationHold('synthetic',(),proof),True),rule)
            elapsed=(time.perf_counter_ns()-begin)/1e6
            assert answer.request_ready and answer.v_allowed==0.
            if tick>100:values.append(elapsed)
        results[label]=stats(values)
    return dict(scope='same-host synthetic hold workload; incremental decode/assessment/composition only',
        synthetic=True,iterations=iterations,objects=objects,route_segments=segments,python=sys.version,
        timing=results,missing_response_rate=0.,full_pipeline_50ms_verified=False,CARLA_runs=0,raw_sensor_replays=0)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--iterations',type=int,default=3000);p.add_argument('--objects',type=int,default=8)
    p.add_argument('--segments',type=int,default=200);a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    if not 1<=a.objects<=64 or not 10<=a.iterations<=100000 or not 10<=a.segments<=10000:raise ValueError('BOUNDED_BENCHMARK_REQUIRED')
    r=run(a.iterations,a.objects,a.segments);a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r));return 0


if __name__=='__main__':raise SystemExit(main())
