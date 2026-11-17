#!/usr/bin/env python3
"""Real ROS checks of opt-in distance tolerance and unchanged protective paths."""
import argparse,json
from pathlib import Path
from rclpy.parameter import Parameter
from pp_planning.presentation_creep_risk import PresentationCreepRisk
import check_presentation_ros as P
from check_zone_info_ros import obstacle_map

def run():
    cases=[]
    for case in ('within','creep','beyond','child','missing','blocked','frozen','off','rewind'):
        def factory(**kw):
            return PresentationCreepRisk(parameter_overrides=[
                Parameter('zone_config',value=str(P.ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                Parameter('right_lanes',value=1),Parameter('left_lanes',value=0),
                Parameter('occlusion_creep_speed',value=1.),Parameter('occlusion_preview_distance',value=40.),
                Parameter('occlusion_distance_tolerance',value=0. if case=='off' else 1.)],**kw)
        P.R.RiskEvaluator=factory;h=P.RiskHarness()
        try:
            for t in range(1,4):h.step(t,route_s=0.,speed=0.)
            h.step(4,route_s=30.,speed=3.)
            if case in ('within','off'):
                # Fixture obstacle is s47..53; usable=4 at ego45.
                target=h.step(5,route_s=45.,speed=3.)
                assert target.emergency==(case=='off')
                assert (target.speed>0.)==(case!='off')
            elif case=='creep':
                target=h.step(5,route_s=51.,speed=1.027)
                assert not target.emergency and 0.<target.speed<=1.
            elif case=='beyond':
                target=h.step(5,route_s=51.,speed=2.)
                assert target.emergency and target.speed==0.
            elif case=='child':
                target=h.step(5,[P.R.person(x=48.,y=0.)],route_s=45.,speed=3.)
                assert target.emergency and target.speed==0.
            elif case=='missing':
                target=h.step(5,people=None,route_s=45.,speed=3.)
                assert target.speed==0. and target.emergency and not any(x.tick==5 for x in h.requests)
            elif case=='blocked':
                msg=obstacle_map();msg.obstacles[0].pose.position.y=0.
                h.obstacle_pub.publish(msg);h.flush(.03)
                target=h.step(5,route_s=46.,speed=1.)
                assert target.speed==0. and target.emergency
            elif case=='frozen':
                assert not h.risk.set_parameters([Parameter('occlusion_distance_tolerance',value=.5)])[0].successful
            elif case=='rewind':
                h.send(2,route_s=30.,speed=0.);h.flush(.2)
                assert h.risk.core.distance_tolerance==1. and h.risk.core.preview.distance==40.
            if case in ('within','creep'):
                assert h.risk.core.last_tolerance_used
                assert any(v.key=='occlusion_tolerance_used' and v.value=='True'
                    for m in h.release_statuses for st in m.status for v in st.values)
            cases.append(dict(name=case,status='passed',observations=h.result()))
            print('ENVELOPE_ROS_CASE',case,'passed',flush=True)
        finally:h.close()
    return dict(status='passed',cases=cases,synthetic_inputs=True,actual_ROS_nodes=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    report=run();a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
