#!/usr/bin/env python3
"""Repeated response-loss budget with actual Supervisor ROS inputs/outputs."""
import argparse
import json
from pathlib import Path
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from check_supervisor_response_grace import Harness


def run():
    cases=[]
    for method in ('proposed','aeb'):
        for case in ('five', 'repeated', 'duplicate', 'long_burst', 'gap', 'fault', 'reset', 'frozen'):
            h=Harness(method=method,recovery_ticks=5)
            try:
                h.ready();h.missing(5)
                if case=='five':
                    for tick in range(6,10):
                        target,_=h.frame(tick);assert target.speed==3. and not h.node.state.latched
                        assert h.node.grace.count==1 and h.node.grace.healthy_count==tick-5
                        h.spin(lambda:any(d['tick']==tick for d in h.diagnostics))
                        observation=next(d for d in reversed(h.diagnostics) if d['tick']==tick)
                        assert not observation['grace_active'] and observation['recovery_pending']
                    h.frame(10);assert h.node.grace.count==0
                    h.missing(11);assert h.node.grace.count==1
                elif case=='repeated':
                    for tick in range(6,25):
                        if tick%2:h.missing(tick)
                        else:h.frame(tick)
                        assert not h.node.state.latched
                    h.missing(25);assert h.node.state.latched and h.node.grace.count==11
                    target,_=h.frame(26);assert target.speed==0. and target.emergency
                elif case=='duplicate':
                    h.frame(6)
                    for _ in range(5):h.ego_pub.publish(h.ego(6));h.flush(.01)
                    h.inputs(5);h.flush(.02)
                    assert (h.node.grace.count,h.node.grace.healthy_count)==(1,1)
                    h.missing(7);assert (h.node.grace.count,h.node.grace.healthy_count)==(2,0)
                elif case=='long_burst':
                    for tick in range(6,15):h.missing(tick)
                    for tick in range(15,20):h.frame(tick)
                    assert h.node.grace.count==0 and not h.node.state.latched
                elif case=='gap':
                    h.frame(6);target,_=h.frame(8)
                    assert target.emergency and h.node.state.latched
                elif case=='fault':
                    h.frame(6);target,_=h.frame(7,fault=True)
                    assert target.speed==0. and h.node.state.latched
                elif case=='reset':
                    h.frame(6);h.reset_reason('RESET_REJECTED:RESPONSE_GRACE_PENDING_NEXT_FRAME')
                    assert h.node.grace.count==1
                else:
                    assert not h.node.set_parameters([Parameter('response_grace_recovery_ticks',value=1)])[0].successful
                cases.append(dict(method=method,case=case,status='passed',observations=h.result()))
                print('RESPONSE_RECOVERY_ROS',method,case,'passed',flush=True)
            finally:h.close()
    return dict(status='passed',cases=cases,synthetic_inputs=True,actual_ROS_nodes=True,
                recovery_ticks=5,missing_tick_limit=10,burst_seconds=.5,CARLA_closed_loop_run=False)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
