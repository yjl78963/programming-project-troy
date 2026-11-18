#!/usr/bin/env python3
"""Actual ROS checks for the opt-in bounded response-loss Supervisor."""
import argparse
from copy import deepcopy
import hashlib
from html import escape
import json
from pathlib import Path
import tempfile
import time
import traceback

import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import Bool,String
from pp_msgs.msg import SpeedRequest,SensorHealth,SensorStatus,ZoneInfo
from pp_planning.supervisor_response_grace import ResponseGraceSupervisor
import check_supervisor_ros as S

ROOT=Path(__file__).resolve().parents[1]


class Harness(S.Harness):
    def __init__(self, method='proposed', deadline=.12, startup_timeout=5., recovery_ticks=1):
        def factory(**kwargs):
            overrides=kwargs.pop('parameter_overrides',[])
            return ResponseGraceSupervisor(parameter_overrides=[*overrides,
                Parameter('reply_timeout',value=deadline),Parameter('startup_timeout',value=startup_timeout),
                Parameter('response_grace_recovery_ticks',value=recovery_ticks)],**kwargs)
        S.Supervisor=factory
        super().__init__(method)
        self.diagnostics=[]
        self.probe.create_subscription(String,'/system/supervisor_response_grace',
                                       lambda m:self.diagnostics.append(json.loads(m.data)),5)

    def ego(self,tick,speed=0.):
        msg=super().ego(tick,speed)
        ns=100_000_000_000+tick*50_000_000
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(ns,1_000_000_000)
        return msg

    def inputs(self,tick,requests=None,health=True,fault=False,incomplete=False,bad_stamp=False):
        if requests is None:
            sources={'proposed':('zone','risk'),'aeb':('zone','aeb_baseline'),'fixed_slow':('zone',)}[self.node.method]
            requests={s:(3.,False) for s in sources}
        header=deepcopy(self.ego(tick).header)
        for source,(speed,emergency) in requests.items():
            msg=SpeedRequest(header=deepcopy(header),tick=tick,source=source,speed=float(speed),emergency=emergency)
            if bad_stamp and source!='zone':msg.header.stamp.nanosec+=1
            self.req_pub.publish(msg)
        if health:
            msg=SensorHealth(header=header,tick=tick,ego_state_ok=True)
            for name in (('camera_front',) if incomplete else ('camera_front','lidar_top')):
                msg.sensors.append(SensorStatus(name=name,ok=not(fault and name=='camera_front')))
            self.health_pub.publish(msg)
        self.zone_pub.publish(ZoneInfo(header=header,tick=tick,zone_type=0))

    def ready(self):
        for tick in (1,2,3):
            target,_=self.frame(tick);assert target.speed==0 and not target.emergency
        self.spin(lambda:self.node.startup_phase=='RUNNING')
        target,_=self.frame(4);assert target.speed==({'fixed_slow':2.}.get(self.node.method,3.))

    def missing(self,tick):
        target,mode=self.frame(tick,requests={'zone':(3.,False)})
        assert target.speed==0 and target.emergency
        return target,mode

    def result(self):
        return dict(super().result(),latched=self.node.state.latched,missing_count=self.node.grace.count,
                    grace_status=self.node.grace.status,diagnostics=self.diagnostics,
                    reply_timeout=self.node.timeout)


def run():
    cases=[]
    watched={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in (
        'src/pp_planning/pp_planning/supervisor_core.py','src/pp_planning/pp_planning/supervisor_state.py',
        'src/pp_planning/pp_planning/supervisor_node.py','src/pp_planning/pp_planning/supervisor_startup_trial.py',
        'src/pp_planning/pp_planning/response_grace.py','src/pp_planning/pp_planning/supervisor_response_grace.py',
        'scripts/check_supervisor_response_grace.py','src/pp_msgs/msg/Object.msg',
        'scripts/check_p0_aeb_ros.py','scripts/check_supervisor_ros.py',
        'scripts/check_health_ros.py','scripts/check_zone_ros.py','scripts/check_zone_info_ros.py',
        'src/pp_safety/pp_safety/aeb_speed_trial.py','src/pp_safety/pp_safety/aeb_node.py',
        'src/pp_safety/pp_safety/aeb_core.py','src/pp_safety/pp_safety/health_node.py',
        'src/pp_planning/pp_planning/zone_info_node.py','src/pp_bringup/config/aeb_baseline.yaml',
        'src/pp_bringup/config/zone_manager.yaml')}
    def exercise(name,function,method='proposed',**options):
        h=None
        try:
            h=Harness(method,**options);function(h)
            cases.append(dict(name=name,status='passed',observations=h.result()))
            print('RESPONSE_GRACE_CASE='+name+':passed',flush=True)
        finally:
            if h is not None:h.close()
            elif rclpy.ok():rclpy.shutdown()
    def transient(h):
        h.ready();started=time.monotonic();_,mode=h.missing(5)
        assert not h.node.state.latched and 'INPUT_MISSING_GRACE' in mode.reason
        assert time.monotonic()-started>=h.node.timeout
        target,mode=h.frame(6)
        assert target.speed==3. and not target.emergency and not h.node.state.latched
        assert 'RESPONSE_RECOVERED' in mode.reason
    exercise('proposed_default_deadline_stop_and_next_frame_recovery',transient,deadline=.8)
    exercise('aeb_response_loss_and_recovery',transient,method='aeb')
    def persistent(h):
        h.ready()
        for tick in range(5,15):
            h.missing(tick);assert not h.node.state.latched and h.node.grace.count==tick-4
        h.missing(15);assert h.node.state.latched and h.node.grace.count==11
        target,_=h.frame(16);assert target.speed==0 and target.emergency and h.node.state.latched
    exercise('ten_missing_frames_hold_eleventh_latches_and_does_not_auto_release',persistent)
    def runs(h):
        h.ready();h.missing(5);h.frame(6);h.missing(7)
        assert h.node.grace.count==1 and not h.node.state.latched
    exercise('valid_frame_breaks_consecutive_loss_streak',runs)
    def duplicate(h):
        h.ready();h.missing(5);count=len(h.targets)
        for _ in range(3):h.ego_pub.publish(h.ego(5));h.flush(.01)
        h.inputs(5);h.flush(.01)
        assert len(h.targets)==count and h.node.grace.count==1
        h.missing(6);assert h.node.grace.count==2 and not h.node.state.latched
        target,_=h.frame(7);assert target.speed==3. and not h.node.state.latched
    exercise('duplicates_and_late_same_frame_do_not_count_or_clear',duplicate)
    def health_missing(h):
        h.ready();target,_=h.frame(5,health=False)
        assert target.speed==0 and target.emergency and h.node.state.latched and h.node.grace.count==0
    exercise('missing_health_still_latches',health_missing)
    def zone_missing(h):
        h.ready();target,_=h.frame(5,requests={})
        assert target.speed==0 and target.emergency and h.node.state.latched and h.node.grace.count==0
    exercise('missing_zone_has_no_response_grace',zone_missing)
    def fault(h):
        h.ready();h.missing(5);target,_=h.frame(6,fault=True)
        assert target.speed==0 and not target.emergency and h.node.state.latched
    exercise('sensor_fault_during_grace_retains_soft_latch',fault)
    def invalid_health(h):
        h.ready();target,_=h.frame(5,incomplete=True)
        assert target.emergency and h.node.state.latched
    exercise('invalid_health_retains_immediate_hard_latch',invalid_health)
    def estop(h):
        h.ready();h.missing(5);h.event(h.estop_pub,Bool(data=True))
        assert h.targets[-1].speed==0 and h.targets[-1].emergency and h.node.state.latched
    exercise('estop_during_grace_still_latches',estop)
    def urgent_partial(h):
        h.ready();target,_=h.frame(5,requests={'zone':(0.,True)})
        assert target.emergency and h.node.state.latched and h.node.grace.count==0
    exercise('known_urgent_request_is_not_downgraded_by_missing_peer',urgent_partial)
    def urgent_recovery(h):
        h.ready();h.missing(5);target,_=h.frame(6,requests={'zone':(3.,False),'risk':(0.,True)})
        assert target.speed==0 and target.emergency and not h.node.state.latched and h.node.grace.count==0
    exercise('recovered_urgent_response_remains_stopped',urgent_recovery)
    def header(h):
        h.ready();h.missing(5);target,_=h.frame(6,bad_stamp=True)
        assert target.emergency and h.node.state.latched
    exercise('wrong_recovery_header_cannot_clear_hold',header)
    def gap(h):
        h.ready();h.missing(5);target,_=h.frame(7)
        assert target.speed==0 and target.emergency and h.node.state.latched
    exercise('skipped_ego_tick_does_not_reset_budget',gap)
    def reset(h):
        h.ready();h.missing(5);h.reset_reason('RESET_REJECTED:RESPONSE_GRACE_PENDING_NEXT_FRAME')
        assert h.node.grace.count==1 and not h.node.state.latched
    exercise('reset_cannot_erase_transient_budget',reset)
    def frozen(h):
        h.ready();h.missing(5)
        for name in ('response_grace_ticks','response_grace_seconds'):
            value=2 if name.endswith('ticks') else .2
            assert not h.node.set_parameters([Parameter(name,value=value)])[0].successful
    exercise('runtime_policy_is_frozen',frozen)
    def startup(h):
        target,_=h.frame(1,requests={'zone':(3.,False)})
        assert target.speed==0 and not target.emergency and h.node.grace.count==0
        h.spin(lambda:h.node.state.latched and h.targets[-1].emergency,2.)
        assert h.node.startup_phase=='FAILED'
    exercise('startup_timeout_does_not_use_runtime_grace',startup,startup_timeout=.3)
    def reverse(h):
        h.ready();target,_=h.frame(5,speed=-.051)
        assert target.emergency and h.node.state.latched
    exercise('actual_reverse_has_no_grace',reverse)
    def fixed(h):
        h.ready();target,_=h.frame(5,requests={})
        assert target.emergency and h.node.state.latched
    exercise('fixed_slow_missing_zone_is_unchanged',fixed,method='fixed_slow')
    import check_p0_aeb_ros as A
    def actual_supervisor(**kwargs):
        overrides=kwargs.pop('parameter_overrides',[])
        return ResponseGraceSupervisor(parameter_overrides=[*overrides,
            Parameter('method',value='aeb')],**kwargs)
    A.Health.Supervisor=actual_supervisor
    h=None
    try:
        h=A.Harness();h.ready()
        target,_=h.step(5,speed=5.,people=[(7.3,0.,0.,0.,1)])
        assert target.speed==0 and target.emergency and not h.supervisor.state.latched
        assert h.supervisor.grace.count==1 and not any(m.tick==5 for m in h.requests)
        assert any('PERSON_OBSERVATION_UNCONFIRMED' in item.message
                   for msg in h.statuses for item in msg.status)
        target,_=h.step(6,speed=5.,people=[(7.3,0.,0.,0.,2)])
        assert target.speed==0 and target.emergency and not h.supervisor.state.latched
        assert h.supervisor.grace.count==0
        assert any(m.tick==6 and m.reason=='AEB_TTC' and m.emergency for m in h.requests)
        target,_=h.step(7)
        assert target.speed==8. and not target.emergency and not h.supervisor.state.latched
        name='actual_AEB_Health_Zone_first_observation_hold_then_TTC_then_clear'
        cases.append(dict(name=name,status='passed',observations=h.result()))
        print('RESPONSE_GRACE_CASE='+name+':passed',flush=True)
    finally:
        if h is not None:h.close()
        elif rclpy.ok():rclpy.shutdown()
    assert all(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==value for name,value in watched.items())
    return dict(status='passed',case_count=len(cases),cases=cases,source_sha256=watched,
                synthetic_inputs=True,CARLA_started=False,legacy_defaults_changed=False,
                max_missing_frames=10,max_sim_seconds=.5,
                scope='19 direct synthetic request/health cases plus one actual AEB/Health/Zone/Supervisor connection; synthetic objects/maps/sensors; no Fusion/C3/CARLA')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/supervisor_response_grace')
    args=parser.parse_args();args.output_root=args.output_root.expanduser();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='response_grace_',dir=args.output_root))
    try:result=run();code=0
    except Exception as error:result=dict(status='error',error=str(error),traceback=traceback.format_exc());code=1
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    page='<meta charset="utf-8"><h1>Supervisor 일시 응답 누락 시험</h1><p>누락 틱의 목표 0/emergency는 유지합니다. 실제 CARLA 재시험은 별도입니다.</p><pre>'
    (out/'index.html').write_text(page+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+
          ('SUPERVISOR_RESPONSE_GRACE_CHECK_PASS' if code==0 else 'SUPERVISOR_RESPONSE_GRACE_CHECK_FAIL'),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
