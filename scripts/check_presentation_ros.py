#!/usr/bin/env python3
"""Research-PC trial checks using current team providers and synthetic ROS data."""
import argparse
import array
from copy import deepcopy
from html import escape
import json
from pathlib import Path
import struct
import tempfile
import traceback

from rclpy.parameter import Parameter
from diagnostic_msgs.msg import DiagnosticArray
from pp_msgs.msg import Detection2D
from pp_planning.presentation_risk import PresentationRisk
from pp_planning.supervisor_startup_trial import StartupSupervisor
from pp_tracking.presentation_fusion import PresentationFusion
import check_health_ros as Health
import check_risk_ros as R
import check_fusion_ros as F

ROOT=Path(__file__).resolve().parents[1]
Health.Supervisor=StartupSupervisor


def risk_factory(**kwargs):
    return PresentationRisk(parameter_overrides=[Parameter('zone_config',value=str(ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                            Parameter('right_lanes',value=1),Parameter('left_lanes',value=0)],**kwargs)


R.RiskEvaluator=risk_factory
F.FusionTracker=PresentationFusion


class RiskHarness(R.Harness):
    def __init__(self):
        super().__init__()
        self.release_statuses=[]
        self.probe.create_subscription(DiagnosticArray,'/planning/risk_status',self.release_statuses.append,5)

    def step(self,tick,people=(),**kwargs):
        target=self.frame(tick,people=people,**kwargs)
        self.spin(lambda:self.risk.done==self.risk.last_key)
        self.flush(.03)
        return [m for m in self.targets if m.tick==tick][-1]

    def ready(self):
        for tick in (1,2,3):
            target=self.step(tick,speed=-.0001 if tick==1 else 0.)
            self.spin(lambda:self.supervisor.startup_ready_count==tick)
            assert target.speed==0. and not target.emergency
        target=self.step(4)
        assert target.speed==8. and not target.emergency
        assert self.risk.get_parameter('right_lanes').value==1


class FusionHarness(F.Harness):
    def packet(self,*args,**kwargs):
        packet=super().packet(*args,**kwargs)
        packet['info'].k=[500.,0.,320.,0.,500.,240.,0.,0.,1.]
        packet['detections'].detections=[
            Detection2D(class_name='person',score=.9,x_min=312.5,x_max=327.5,y_min=245.,y_max=315.),
            Detection2D(class_name='person',score=.9,x_min=332.5,x_max=347.5,y_min=242.5,y_max=240.+750./50.2)]
        points=[(9.9,0.,1.),(10.,0.,1.),(10.1,0.,1.),(49.7,-2.,1.),(49.8,-2.,1.),(49.9,-2.,1.)]
        packet['points'].width=len(points);packet['points'].row_step=len(points)*16
        packet['points'].data=array.array('B',b''.join(struct.pack('<ffff',*p,0.) for p in points))
        return packet


def run():
    cases=[]
    def exercise(name,kind,function):
        h=kind()
        try:
            observations=function(h)
            cases.append(dict(name=name,status='passed',observations=observations))
            print('PRESENTATION_CASE='+name+':passed',flush=True)
        finally:h.close()
    def release(h):
        h.ready()
        h.step(5,[R.person(x=45.,y=1.,vy=-1.)])
        h.step(6,[R.person(x=45.,y=-2.,vy=-1.)])
        for tick in range(7,26):
            target=h.step(tick)
            assert target.speed==0.
        target=h.step(26)
        assert target.speed==8. and not target.emergency
        assert not h.supervisor.state.latched
        assert not h.risk.core.pedestrians.held
        assert any(v.key=='released_track_ids' and v.value=='7'
                   for msg in h.release_statuses for item in msg.status for v in item.values)
        return h.result()
    exercise('current_team_providers_P0_and_one_second_lost_track_release',RiskHarness,release)
    def missing(h):
        h.ready();h.step(5,[R.person(x=45.,y=1.,vy=-1.)]);h.step(6,[R.person(x=45.,y=-2.,vy=-1.)])
        for tick in range(7,20):h.step(tick)
        h.step(20,people=None)
        for tick in range(21,40):
            h.step(tick)
            assert h.risk.core.pedestrians.held
        return h.result()
    exercise('missing_ROS_objects_resets_clearance_streak',RiskHarness,missing)
    def range_omit(h):
        for tick in (1,2):
            h.send(tick);h.status(tick)
        msg=h.output(2)
        assert len(msg.objects)==1 and msg.objects[0].age>=2
        status=[s for s in h.statuses if s['tick']==2][-1]
        assert status['values']['range_excluded_count']=='1'
        assert status['values']['range_excluded_reason']=='VALIDATED_POSITION_OUTSIDE_RANGE'
        return dict(output_tick=msg.tick,objects=len(msg.objects),status=status)
    exercise('actual_Fusion_omits_only_validated_outside_range_and_publishes_child',FusionHarness,range_omit)
    def disagreement(h):
        h.send(1,corrupt=lambda p:setattr(p['detections'].detections[1],'y_max',240.+750./51.))
        reason=h.status(1)
        assert 'LIDAR_DEPTH_DISAGREEMENT' in reason
        assert not h.outputs
        return dict(reason=reason)
    exercise('actual_Fusion_other_position_error_still_withholds',FusionHarness,disagreement)
    return dict(status='passed',case_count=len(cases),cases=cases,synthetic_inputs=True,
                current_control_provider_commit='f0494ebe590428d60d75705ca570b2e7653aedd4',
                C3_inference_run=False,CARLA_closed_loop_run=False,research_PC_results_independently_verified=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/presentation_fixes')
    args=parser.parse_args();args.output_root.mkdir(parents=True,exist_ok=True);out=Path(tempfile.mkdtemp(prefix='presentation_ros_',dir=args.output_root))
    try:result=run();code=0
    except Exception as error:result=dict(status='error',error=str(error),traceback=traceback.format_exc());code=1
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    (out/'index.html').write_text('<meta charset="utf-8"><h1>발표 전 3개 수정 연결 검사</h1><pre>'+escape(json.dumps({k:v for k,v in result.items() if k!='cases'},ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+('PRESENTATION_FIXES_CHECK_PASS' if code==0 else 'PRESENTATION_FIXES_CHECK_FAIL'),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
