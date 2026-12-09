#!/usr/bin/env python3
"""Actual ROS adapters with synthetic curve/attitude and visibility-publication evidence."""
import argparse,json,math
from pathlib import Path
from rclpy.parameter import Parameter
import check_aeb_ros as A
import check_occlusion_trials_ros as Z
from pp_safety.swept_aeb_trial import SweptAeb
from pp_planning.occlusion_core import Candidate

def run():
    cases=[]
    original=A.AebNode
    def factory(**kwargs):
        params=kwargs.pop('parameter_overrides',[])
        return SweptAeb(parameter_overrides=[*params,Parameter('max_yaw_rate',value=.05),Parameter('max_tilt',value=.05)],**kwargs)
    A.AebNode=factory
    for name in ('curve','pitch','bound','uncertain'):
        h=A.AebHarness()
        try:
            def mutate(ego):
                ego.yaw_rate=.6 if name=='bound' else .2
                if name=='pitch':
                    ego.yaw_rate=0.;ego.pose.orientation.y=math.sin(.1/2);ego.pose.orientation.w=math.cos(.1/2)
            h.send(1,[(6.,.5,0.,0.,1 if name=='uncertain' else 3)],speed=8.,mutate=mutate)
            if name=='bound':
                h.flush(.05)
                assert not h.aeb_requests(1)
                assert any('SWEPT_MODEL_BOUND_EXCEEDED' in s.message for m in h.statuses for s in m.status)
            else:
                h.spin(lambda:bool(h.aeb_requests(1)))
                request=h.aeb_requests(1)[-1]
                assert request.speed==0. and request.emergency
                assert request.reason.startswith('AEB_')
            cases.append(dict(name=name,status='passed'))
        finally:h.close()
    A.AebNode=original
    original_zone=Z.LidarZoneInfoManager
    def zone_factory(**kwargs):
        params=kwargs.pop('parameter_overrides',[])
        return original_zone(parameter_overrides=[*params,Parameter('positive_clearance',value=True)],**kwargs)
    Z.LidarZoneInfoManager=zone_factory
    h=Z.LidarHarness();Z.LidarZoneInfoManager=original_zone
    try:
        candidate=Candidate(1,47.,53.,1.)
        def proof(*args):
            return dict(result=dict(candidates=(candidate,),provisional_candidates=(),ready=True,
                filtered_points=20,roi_points=20,pending_count=0,ego_points_removed=0,
                cleared_ids=[1],clearance_evidence={'1':{'coverage':1.,'consecutive':5}}),
                error=None,processing_ms=1.,thread_cpu_ms=.8)
        h.node.calculate=proof
        h.step(1)
        assert h.infos[-1].occlusions[0].cleared
        h.step(2,cloud=False)
        assert not h.infos[-1].occlusions[0].cleared
        assert all(not c.cleared for c in h.node.confirmed)
        cases.append(dict(name='fresh_clearance_never_reused_on_missing_cloud',status='passed'))
    finally:h.close()
    return dict(status='passed',actual_ROS_nodes=True,synthetic_inputs=True,cases=cases,CARLA_started=False)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    result=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n');print('FOLLOWUP_ROS',len(result['cases']),'passed')
