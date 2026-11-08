#!/usr/bin/env python3
"""D46: actual ROS nodes, pinned integration providers, explicitly synthetic inputs."""
import argparse
from copy import deepcopy
import hashlib
from html import escape
import json
from pathlib import Path
import tempfile
import traceback

from diagnostic_msgs.msg import DiagnosticArray
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from pp_planning.risk_context_trial import ContextSpeedToleranceRisk
from pp_planning.risk_speed_trial import SpeedToleranceRisk
from pp_planning.supervisor_startup_trial import StartupSupervisor
from pp_planning._integration_reference.risk_ctx import RiskEvaluatorCtx
import check_health_ros as Health
import check_risk_ros as Risk

ROOT=Path(__file__).resolve().parents[1]
Health.Supervisor=StartupSupervisor


def make_risk(**kwargs):
    return ContextSpeedToleranceRisk(parameter_overrides=[
        Parameter('zone_config',value=str(ROOT/'src/pp_bringup/config/zone_manager.yaml')),
        Parameter('lane_width',value=3.5),Parameter('left_lanes',value=1)],**kwargs)


Risk.RiskEvaluator=make_risk


class Harness(Risk.Harness):
    def __init__(self):
        super().__init__()
        self.statuses=[]
        self.normalizations=[]
        self.probe.create_subscription(DiagnosticArray,'/planning/risk_status',self.statuses.append,5)
        self.probe.create_subscription(String,'/planning/ego_speed_normalization',
                                       lambda m:self.normalizations.append(json.loads(m.data)),5)
        self.estop_pub=self.probe.create_publisher(Bool,'/system/estop',5)
        self.spin(lambda:self.risk.status_pub.get_subscription_count()>=1 and
                  self.risk.speed_pub.get_subscription_count()>=1 and
                  self.estop_pub.get_subscription_count()>=1)
        assert isinstance(self.risk,RiskEvaluatorCtx) and isinstance(self.risk,SpeedToleranceRisk)
        assert isinstance(self.supervisor,StartupSupervisor)

    def outcome(self,tick):
        self.spin(lambda:self.risk.last_key is not None and self.risk.last_key[0]==tick and
                  self.risk.done==self.risk.last_key and any(m.header==self.ego(tick).header for m in self.statuses))
        self.target(tick)
        self.flush(.025)

    def step(self,tick,**kwargs):
        self.send(tick,route_s=90.,**kwargs)
        self.outcome(tick)
        return [m for m in self.targets if m.tick==tick][-1]

    def ready(self):
        for tick in (1,2,3):
            t=self.step(tick,speed=(-.0001 if tick==1 else -.05 if tick==2 else 0.))
            self.spin(lambda:self.supervisor.startup_ready_count==tick)
            assert t.speed==0. and not t.emergency
        assert self.supervisor.startup_phase=='RUNNING'
        t=self.step(4,speed=.01)
        assert t.speed==12. and not t.emergency

    def result(self):
        result=super().result()
        result.update(startup_phase=self.supervisor.startup_phase,
                      startup_ready_count=self.supervisor.startup_ready_count,
                      supervisor_latched=self.supervisor.state.latched,
                      speed_normalizations=self.risk.speed_normalizations,
                      normalization_diagnostics=self.normalizations,
                      risk_statuses=[{'tick':m.status[0].values[0].value,
                                      'reason':m.status[0].message} for m in self.statuses])
        return result

def run(args,out):
    source_paths=[Path(__file__).resolve()]
    source_paths += [ROOT/p for p in (
        'scripts/check_risk_ros.py','scripts/check_health_ros.py',
        'src/pp_planning/pp_planning/risk_context_trial.py',
        'src/pp_planning/pp_planning/risk_speed_trial.py',
        'src/pp_planning/pp_planning/supervisor_startup_trial.py',
        'src/pp_planning/pp_planning/supervisor_node.py',
        'src/pp_planning/pp_planning/risk_node.py',
        'src/pp_planning/pp_planning/_integration_reference/context.py',
        'src/pp_planning/pp_planning/_integration_reference/risk_ctx.py',
        'src/pp_planning/pp_planning/_integration_reference/reference.json',
        'src/pp_bringup/config/risk_evaluator.yaml',
        'src/pp_bringup/config/zone_manager.yaml','src/pp_msgs/msg/Object.msg')]
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    watched={str(p):sha(p) for p in source_paths}
    reference=json.loads((ROOT/'src/pp_planning/pp_planning/_integration_reference/reference.json').read_text())
    for name,info in reference['files'].items():
        assert sha(ROOT/'src/pp_planning/pp_planning/_integration_reference'/name)==info['sha256']
    cases=[]
    def exercise(name,func):
        h=Harness()
        try:
            func(h)
            cases.append(dict(name=name,status='passed',details=h.result()))
            print('P0_CONTEXT_CASE='+name+':passed',flush=True)
        finally:
            h.close()
    def combined(h):
        h.ready()
        h.spin(lambda:len(h.normalizations)==2)
        assert [m['raw_speed'] for m in h.normalizations]==[-.0001,-.05]
        assert [m['used_speed'] for m in h.normalizations]==[0.,0.]
        assert all(s.status[0].message=='PUBLISHED' for s in h.statuses)
        assert not h.supervisor.state.latched
    exercise('context_normalization_and_three_tick_startup_together',combined)
    def invalid_start(h):
        t=h.step(1,speed=-.050000001)
        assert not h.requests and h.risk.speed_normalizations==0
        assert t.speed==0. and not t.emergency and not h.supervisor.state.latched
        assert h.supervisor.startup_phase=='WAITING' and h.supervisor.startup_ready_count==0
        assert any('INVALID_EGO' in m.status[0].message for m in h.statuses)
    exercise('invalid_initial_speed_cannot_complete_readiness',invalid_start)
    def gap(h):
        h.step(1);h.spin(lambda:h.supervisor.startup_ready_count==1)
        h.step(2,people=None)
        assert not any(m.tick==2 for m in h.requests)
        for tick in (3,4,5):
            h.step(tick)
            h.spin(lambda:h.supervisor.startup_ready_count==tick-2)
        assert h.supervisor.startup_phase=='RUNNING'
        assert h.step(6).speed==12.
    exercise('missing_objects_breaks_streak_and_fresh_context_recovers',gap)
    def runtime(h):
        h.ready();h.step(5,speed=-.050000001)
        h.spin(lambda:h.supervisor.state.latched and any(m.tick==5 and m.emergency for m in h.targets)
               and any(m.tick==5 and 'INPUT_MISSING:risk' in m.reason for m in h.modes),2.)
        assert not any(m.tick==5 for m in h.requests)
    exercise('runtime_invalid_speed_withheld_and_supervisor_latches',runtime)
    def pedestrian(h):
        h.ready();assert h.step(5,people=[Risk.person(x=105.)]).speed==0.
        assert h.step(6,people=[]).speed==0.
        h.spin(lambda:any(m.tick==6 and 'TRACK_NOT_REOBSERVED' in m.reason for m in h.risks))
        assert not h.supervisor.state.latched
    exercise('existing_missing_pedestrian_hold_not_auto_released',pedestrian)
    def estop(h):
        h.estop_pub.publish(Bool(data=True));h.flush();h.estop_pub.publish(Bool(data=False));h.flush()
        h.step(1)
        h.spin(lambda:any(m.tick==1 and m.emergency for m in h.targets)
               and any(m.tick==1 and 'ESTOP' in m.reason for m in h.modes))
        assert h.supervisor.state.latched
    exercise('context_requests_cannot_clear_estop_latch',estop)
    def sensor(h):
        h.ready()
        for tick in range(5,11):h.step(tick,camera=False,people=None)
        h.spin(lambda:h.supervisor.state.latched and any(m.tick==10 and 'SENSOR_FAULT' in m.reason for m in h.modes))
        assert h.targets[-1].speed==0. and not h.targets[-1].emergency
    exercise('actual_health_fault_stays_latched_with_context',sensor)
    assert all(sha(Path(p))==value for p,value in watched.items())
    result=dict(status='passed',case_count=len(cases),cases=cases,source_sha256=watched,
                provider_reference_commit=reference['upstream_commit'],
                actual_ROS_nodes=True,synthetic_inputs=True,C3_inference_run=False,
                original_MCAP_replayed=False,CARLA_closed_loop_run=False,
                production_launch_changed=False,ground_or_feet_policy_changed=False)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day46')
    args=parser.parse_args();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='p0_context_',dir=args.output_root))
    try:
        result=run(args,out);code=0;marker='INTEGRATION_P0_CONTEXT_CHECK_PASS'
    except Exception as error:
        result=dict(status='error',error=str(error),traceback=traceback.format_exc())
        traceback.print_exc();code=1;marker='INTEGRATION_P0_CONTEXT_CHECK_FAIL'
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    rows=''.join('<tr><td>'+escape(c['name'])+'</td><td>'+c['status']+'</td></tr>' for c in result.get('cases',[]))
    page='<meta charset="utf-8"><h1>D46 P0 제공자 결합 검사</h1><p>팀원 제공자 참조와 Supervisor/Risk를 합성 ROS 입력으로 함께 검사합니다. 실제 C3 추론·MCAP 재생·CARLA 폐루프는 별도입니다. 기존 launch와 메시지를 바꾸지 않습니다.</p>'
    page+='<p>결과: '+escape(result['status'])+'</p><table border="1"><tr><th>검사</th><th>결과</th></tr>'+rows+'</table>'
    if result.get('error'):page+='<pre>'+escape(result['traceback'])+'</pre>'
    (out/'index.html').write_text(page)
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+marker,flush=True)
    return code


if __name__=='__main__':
    raise SystemExit(main())
