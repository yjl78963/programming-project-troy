#!/usr/bin/env python3
"""Actual ROS Risk/Zone/Health/Supervisor tests with explicit synthetic input."""
import argparse
import json
from pathlib import Path
from rclpy.parameter import Parameter
from pp_planning.presentation_creep_risk import PresentationCreepRisk
import check_presentation_ros as P


def run():
    cases = []
    for case in ('preview', 'disabled', 'child', 'missing', 'emergency', 'frozen', 'rewind'):
        def create(**kwargs):
            return PresentationCreepRisk(parameter_overrides=[
                Parameter('zone_config', value=str(P.ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                Parameter('right_lanes', value=1), Parameter('left_lanes', value=0),
                Parameter('occlusion_creep_speed', value=1.),
                Parameter('occlusion_preview_distance', value=0. if case=='disabled' else 40.)], **kwargs)
        P.R.RiskEvaluator = create
        h = P.RiskHarness()
        try:
            for t in range(1, 4): h.step(t, route_s=0., speed=0.)
            target = h.step(4, route_s=30., speed=3.)
            request = [r for r in h.requests if r.tick==4][-1]
            if case=='disabled':
                assert h.risk.preview.distance==0. and request.reason=='OCCLUSION_STOP_BOUND'
            else:
                assert request.reason=='OCCLUSION_PREVIEW_BOUND' and not request.emergency
                assert target.speed==request.speed < h.risk.core.last_occlusion.stop_cap
            if case=='child':
                target=h.step(5, [P.R.person(x=33., y=0.)], route_s=30., speed=3.)
                assert target.speed==0. and target.emergency
            elif case=='missing':
                target=h.step(5, people=None, route_s=30., speed=3.)
                assert target.speed==0. and target.emergency and not any(r.tick==5 for r in h.requests)
                for m in h.release_statuses:
                    for st in m.status:
                        values={v.key:v.value for v in st.values}
                        if values.get('tick')=='5':assert 'occlusion_preview_bound' not in values
            elif case=='emergency':
                target=h.step(5, route_s=54., speed=1.01)
                assert target.speed==0. and target.emergency
            elif case=='frozen':
                for n,v in (('occlusion_preview_distance',20.),('occlusion_preview_deceleration',2.),('occlusion_preview_step',1.)):
                    assert not h.risk.set_parameters([Parameter(n,value=v)])[0].successful
            elif case=='rewind':
                # A lower tick clears coordinator state; the configured preview must be restored.
                h.send(2, route_s=30., speed=0.);h.flush(.2)
                assert h.risk.core.preview.distance==40.
            assert any(v.key=='occlusion_preview_distance' and v.value==str(h.risk.preview.distance)
                for m in h.release_statuses for st in m.status for v in st.values)
            cases.append(dict(name=case, status='passed', observations=h.result()))
            print('PREVIEW_ROS_CASE',case,'passed',flush=True)
        finally: h.close()
    return dict(status='passed', cases=cases, synthetic_inputs=True, actual_ROS_nodes=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    report=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
