#!/usr/bin/env python3
"""S2/S7 synthetic ROS sequences. Ego motion is supplied, not CARLA dynamics."""
import argparse
import json
from pathlib import Path
from rclpy.parameter import Parameter
from pp_planning.presentation_creep_risk import PresentationCreepRisk
import check_presentation_ros as P


def run():
    cases=[]
    def create(**kwargs):
        return PresentationCreepRisk(parameter_overrides=[
            Parameter('zone_config',value=str(P.ROOT/'src/pp_bringup/config/zone_manager.yaml')),
            Parameter('right_lanes',value=1),Parameter('left_lanes',value=0),
            Parameter('occlusion_creep_speed',value=1.),
            Parameter('occlusion_preview_distance',value=40.),
            Parameter('occlusion_distance_tolerance',value=1.)],**kwargs)
    P.R.RiskEvaluator=create
    for name in ('two_children_stop_release_restart_restop',
                 'first_release_same_tick_second_child_still_yields',
                 'sensor_latch_survives_positive_pedestrian_release',
                 'held_id_change_migrates_then_releases',
                 'held_id_change_after_immature_frames'):
        h=P.RiskHarness();tick=0
        def step(people=(),speed=0.,camera=True):
            nonlocal tick
            tick+=1
            return h.step(tick,people=people,route_s=54.,speed=speed,camera=camera)
        def child(identifier=7,y=1.,vy=-1.):
            obj=P.R.person(x=57.,y=y,vy=vy);obj.track_id=identifier
            return obj
        def released(identifier,frame):
            for msg in h.release_statuses:
                for status in msg.status:
                    values={v.key:v.value for v in status.values}
                    if values.get('tick')==str(frame) and str(identifier) in values.get('released_track_ids','').split(','):
                        return values
            return None
        try:
            for _ in range(3):step()
            assert step().speed==1.
            assert step([child()]).speed==0.
            if name in ('held_id_change_migrates_then_releases','held_id_change_after_immature_frames'):
                if name=='held_id_change_after_immature_frames':
                    for y in (.95,.90,.85):
                        immature=child(8,y=y);immature.age=1
                        assert step([immature]).speed==0.
                        assert set(h.risk.core.pedestrians.held)=={7,8}
                    assert step([child(8,y=.8)]).speed==0.
                else:
                    assert step([child(8,y=.95)]).speed==0.
                assert set(h.risk.core.pedestrians.held)=={8}
                step([child(8,y=-2.)])
                for _ in range(19):assert step().speed==0.
                assert step().speed==1.
                assert released(8,tick) and not h.supervisor.state.latched
                cases.append(dict(name=name,status='passed',old_id=7,new_id=8,
                    source='synthetic_ROS',observations=h.result()))
                print('S2_S7_ROS',name,'passed',flush=True)
                continue
            step([child(y=-2.)])
            if name=='sensor_latch_survives_positive_pedestrian_release':
                for _ in range(7):step(camera=False)
                assert h.supervisor.state.latched
                step([child(y=-2.)])
                for _ in range(20):target=step()
                assert not h.risk.core.pedestrians.held
                assert h.supervisor.state.latched and target.speed==0.
                cases.append(dict(name=name,status='passed',latched=True,
                                  source='synthetic_ROS',observations=h.result()))
            elif name=='first_release_same_tick_second_child_still_yields':
                for _ in range(19):assert step().speed==0.
                target=step([child(8,y=0.)])
                assert target.speed==0. and set(h.risk.core.pedestrians.held)=={8}
                assert released(7,tick)
                request=[r for r in h.requests if r.tick==tick][-1]
                assert request.reason!='TRACK_NOT_REOBSERVED'
                assert not h.supervisor.state.latched
                cases.append(dict(name=name,status='passed',remaining_id=8,
                                  source='synthetic_ROS',observations=h.result()))
            else:
                for _ in range(19):assert step().speed==0.
                target=step();first_release=tick
                assert target.speed==1. and not h.supervisor.state.latched
                evidence=released(7,tick);assert evidence
                detail=json.loads(evidence['release_evidence'])
                assert detail['7']['elapsed_ns']>=10**9 and detail['7']['released']
                assert step(speed=.3).speed==1.
                target=step([child(8,y=0.)],speed=.3)
                assert target.speed==0. and set(h.risk.core.pedestrians.held)=={8}
                second_stop=tick
                step([child(8,y=-2.)])
                for _ in range(19):assert step().speed==0.
                assert step().speed==1.
                assert released(8,tick) and not h.supervisor.state.latched
                cases.append(dict(name=name,status='passed',first_release_tick=first_release,
                                  second_stop_tick=second_stop,second_release_tick=tick,
                                  source='synthetic_ROS',observations=h.result()))
            print('S2_S7_ROS',name,'passed',flush=True)
        finally:
            h.close()
    return dict(status='passed',cases=cases,actual_ROS_nodes=True,synthetic_inputs=True,
                CARLA_closed_loop_run=False,GT_used_for_planning=False)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    result=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
