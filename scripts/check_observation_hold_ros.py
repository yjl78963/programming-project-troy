#!/usr/bin/env python3
"""Actual ROS Risk/Supervisor, synthetic terminal Fusion evidence; no CARLA."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from pp_planning.supervisor_response_grace import ResponseGraceSupervisor
from pp_planning.risk_node import RiskEvaluator
import check_presentation_ros as P


def run(rule=False):
    if rule:
        from pp_integration.rule_risk import make_class
        base=make_class(P.PresentationRisk)
        def factory(**kwargs):
            from rclpy.parameter import Parameter
            return base(parameter_overrides=[Parameter('zone_config',value=str(P.ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                Parameter('right_lanes',value=1),Parameter('left_lanes',value=0)],**kwargs)
        P.R.RiskEvaluator=factory
    P.Health.Supervisor=ResponseGraceSupervisor
    cases=[]
    for case in ('long_hold_recovery','repeated_short_hold','pedestrian_overlap','bad_header','past_duplicate','health','estop','base_risk','collision_priority','moving_recovery','actual_loss','conflict','lap_b_spacing','window_periodic','persistent_truncated','persistent_sidewalk','event_driven'):
        original=P.R.RiskEvaluator
        if case=='base_risk':P.R.RiskEvaluator=RiskEvaluator
        h=P.RiskHarness();P.R.RiskEvaluator=original
        pub=h.probe.create_publisher(DiagnosticArray,'/perception/fusion_status',20)
        h.spin(lambda:pub.get_subscription_count()>0)
        def step(tick,hold=False,corrupt=False,people=(),camera=True,speed=0.):
            ego=h.send(tick,people=None if hold else people,camera=camera,speed=speed)
            if hold:
                msg=DiagnosticArray(header=deepcopy(ego.header),status=[DiagnosticStatus(name='fusion_tracker',level=DiagnosticStatus.WARN,
                    message=("POSITION_UNCONFIRMED:TRUNCATED_BOX" if case=='persistent_truncated' else
                             "UNLOCALIZED_DETECTIONS_WITHHELD:LIDAR_DEPTH_DISAGREEMENT" if case=='persistent_sidewalk' else
                             "POSITION_UNCONFIRMED:DEPTH_SPREAD_TOO_LARGE"),values=[
                    KeyValue(key='tick',value=str(tick)),KeyValue(key='observation_state',value='WITHHELD')])])
                if corrupt:msg.header.stamp.nanosec+=1
                pub.publish(msg)
            target=h.target(tick);h.flush(.02)
            return target
        try:
            if case=='base_risk':
                for tick in (1,2,3):assert step(tick).speed==0.
                assert step(4).speed>0.
            else:h.ready()
            if case in ('long_hold_recovery','repeated_short_hold','base_risk'):
                for tick in range(5,21):
                    hold=case!='repeated_short_hold' or tick%4!=0
                    target=step(tick,hold=hold)
                    assert target.speed==0. and not target.emergency
                    assert not h.supervisor.state.latched
                    assert any(r.tick==tick for r in h.requests)
                assert step(21,hold=True).speed==0.
                recovered = [step(tick).speed for tick in range(22,22+h.risk.recovery_ticks)]
                assert any(v > 0. for v in recovered)
                assert not h.risk.recovery.active
            elif case=='event_driven':
                h.risk.timer.cancel()
                assert step(5).speed>0.
                assert step(6,hold=True).speed==0.
                assert any(r.tick==6 for r in h.requests)
            elif case=='pedestrian_overlap':
                step(5,people=[P.R.person()])
                for tick in range(6,20):assert step(tick,hold=True).speed==0.
                for tick in range(20,24):assert step(tick).speed==0.
                assert h.risk.core.pedestrians.held
            elif case=='lap_b_spacing':
                # Exact relative spacing of rules8 lap_b 19042..19107 holds.
                holds={5,6,7,29,30,31,49,50,51,68,69,70}
                speeds=[]
                for tick in range(5,71+h.risk.recovery_ticks):
                    value=step(tick,hold=tick in holds).speed
                    if tick in holds:assert value==0.
                    speeds.append(value)
                    assert not h.supervisor.state.latched
                assert any(v>0. for v in speeds)
            elif case=='window_periodic':
                # Maximum clear run is four; 25 consecutive clear frames are impossible.
                speeds=[]
                for tick in range(5,56):
                    hold=(tick-5)%5==0
                    value=step(tick,hold=hold).speed
                    if hold:assert value==0.
                    speeds.append(value)
                    assert not h.supervisor.state.latched
                assert any(v>0. for v in speeds)
            elif case in ('persistent_truncated','persistent_sidewalk'):
                for tick in range(5,86):
                    assert step(tick,hold=True).speed==0.
                    assert not h.supervisor.state.latched
                assert h.risk.recovery.active
            elif case=='collision_priority':
                step(5,people=[P.R.person(x=34.)])
                assert step(6,hold=True,speed=4.).emergency
            elif case=='moving_recovery':
                step(5,hold=True)
                for tick in range(6,10):assert step(tick,speed=.2).speed==0.
                recovered=[step(tick).speed for tick in range(10,10+h.risk.recovery_ticks)]
                assert all(v==0. for v in recovered[:-1])
                assert recovered[-1]>0.
            elif case=='actual_loss':
                for tick in range(5,16):
                    h.send(tick,people=None);h.target(tick);h.flush(.02)
                assert h.supervisor.state.latched
                assert step(16).speed==0.
            elif case=='conflict':
                ego=h.ego(5)
                # Conflict arrives before ego; neither version can authorize a hold.
                good=DiagnosticArray(header=deepcopy(ego.header),status=[DiagnosticStatus(name='fusion_tracker',
                    level=DiagnosticStatus.WARN,message='POSITION_UNCONFIRMED',values=[
                    KeyValue(key='tick',value='5'),KeyValue(key='observation_state',value='WITHHELD')])])
                bad=deepcopy(good);bad.header.frame_id='bad'
                pub.publish(good);pub.publish(bad);h.flush(.02)
                h.send(5,people=None);h.target(5);h.flush(.02)
                assert not any(r.tick==5 for r in h.requests)
            elif case=='bad_header':
                step(5,hold=True,corrupt=True)
                assert not any(r.tick==5 for r in h.requests)
            elif case=='past_duplicate':
                step(5,people=[P.R.person()]);step(6,hold=True)
                h.risk.on_ego(h.ego(4));h.risk.on_ego(h.ego(6))
                assert h.risk.core.pedestrians.held
                for tick in range(7,10):assert step(tick).speed==0.
            elif case=='estop':
                from std_msgs.msg import Bool
                estop=h.probe.create_publisher(Bool,'/system/estop',20)
                h.spin(lambda:estop.get_subscription_count()>0)
                estop.publish(Bool(data=True));h.flush(.03)
                assert step(5,hold=True).speed==0.
                assert h.supervisor.state.latched
            else:
                for tick in range(5,12):assert step(tick,hold=True,camera=False).speed==0.
                assert h.supervisor.state.latched
                for tick in range(12,16):assert step(tick).speed==0.
            cases.append(dict(name=case,status='passed',requests=len(h.requests),latched=h.supervisor.state.latched))
            print('OBSERVATION_HOLD_ROS',case,'passed',flush=True)
        finally:h.close()
    # Real Fusion validation error produces explicit hold; malformed input does not.
    h=P.FusionHarness()
    try:
        messages=[]
        h.probe.create_subscription(DiagnosticArray,'/perception/fusion_status',messages.append,20)
        h.send(1,corrupt=lambda p:setattr(p['detections'].detections[1],'y_max',240.+750./51.))
        h.status(1);h.flush(.03)
        assert any(v.key=='observation_state' and v.value=='WITHHELD' for m in messages for s in m.status for v in s.values)
        assert not h.outputs
        cases.append(dict(name='actual_Fusion_withheld_not_empty',status='passed'))
    finally:h.close()
    return dict(status='passed',cases=cases,rule_wrapper=rule,synthetic_inputs=True,raw_sensor_replay=False,CARLA_run=False)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--rule',action='store_true');a=p.parse_args()
    result=run(a.rule);a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
