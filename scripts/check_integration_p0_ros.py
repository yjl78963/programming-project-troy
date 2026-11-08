#!/usr/bin/env python3
"""P0 opt-in Supervisor/Risk checks with real ROS nodes and synthetic inputs."""
import argparse
from collections import Counter
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import tempfile
import time
import traceback
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import Bool,Empty,String
from pp_msgs.msg import SpeedRequest,SensorHealth,SensorStatus,ZoneInfo,DrivingMode
from pp_planning.supervisor_startup_trial import StartupSupervisor
from pp_planning.risk_speed_trial import SpeedToleranceRisk,normalize_speed
import check_supervisor_ros as S
import check_risk_ros as R

S.Supervisor=StartupSupervisor;R.RiskEvaluator=SpeedToleranceRisk


class Harness(S.Harness):
    def inputs(self,tick,requests=None,fault=False,school=False,incomplete=False,stamp_offset=0):
        if requests is None:requests={s:(3.,False) for s in {'proposed':('zone','risk'),'aeb':('zone','aeb_baseline'),'fixed_slow':('zone',)}[self.node.method]}
        header=deepcopy(self.ego(tick).header);header.stamp.nanosec+=stamp_offset
        for source,(speed,emergency) in requests.items():
            self.req_pub.publish(SpeedRequest(header=header,tick=tick,source=source,speed=float(speed),emergency=emergency))
        health=SensorHealth(header=header,tick=tick,ego_state_ok=True)
        for name in (('camera_front',) if incomplete else ('camera_front','lidar_top')):health.sensors.append(SensorStatus(name=name,ok=not(fault and name=='camera_front')))
        self.health_pub.publish(health);self.zone_pub.publish(ZoneInfo(header=header,tick=tick,zone_type=1 if school else 0))
    def ready(self):
        for tick in (1,2,3):
            target,_=self.frame(tick);assert target.speed==0 and not target.emergency
        self.spin(lambda:self.node.startup_phase=='RUNNING');return self.frame(4)


def run(args):
    out=Path(tempfile.mkdtemp(prefix='integration_p0_',dir=args.output_root));args.result_dir=out;cases=[]
    watched={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__).resolve(),*[Path(S.__file__).resolve().parents[1]/p for p in ('src/pp_planning/pp_planning/supervisor_node.py','src/pp_planning/pp_planning/supervisor_startup_trial.py','src/pp_planning/pp_planning/risk_node.py','src/pp_planning/pp_planning/risk_speed_trial.py','src/pp_msgs/msg/Object.msg')]]}
    def passed(name,details=None):cases.append(dict(name=name,status='passed',details=details));print('INTEGRATION_P0_CASE='+name+':passed',flush=True)
    def exercise(name,func,method='proposed'):
        h=Harness(method)
        try:func(h);passed(name,h.result())
        finally:h.close()
    if args.part in ('supervisor','all'):
        for method in ('proposed','aeb','fixed_slow'):
            def good(h):
                target,_=h.ready();assert target.speed==({'fixed_slow':2.}.get(h.node.method,3.)) and not target.emergency
                assert Counter(m.tick for m in h.targets)=={1:1,2:1,3:1,4:1}
            exercise('startup_three_ticks_and_release_'+method,good,method)
        def late(h):
            h.ego_pub.publish(h.ego(1));h.wait_frame(1);assert h.targets[-1].speed==0 and not h.targets[-1].emergency
            h.inputs(1);h.spin(lambda:h.node.startup_ready_count==1)
            for _ in range(3):h.ego_pub.publish(h.ego(1));h.inputs(1);h.flush(.02)
            assert h.node.startup_ready_count==1 and sum(m.tick==1 for m in h.targets)==1
            h.frame(2);h.frame(3);h.spin(lambda:h.node.startup_phase=='RUNNING');assert not h.node.state.latched
        exercise('late_inputs_and_duplicate_tick_do_not_stall_or_double_count',late)
        def gap(h):
            h.frame(1);h.frame(2,requests={'zone':(3.,False)});h.frame(3);h.flush();assert h.node.startup_ready_count==1 and h.node.startup_phase=='WAITING'
        exercise('missing_intervening_tick_breaks_streak',gap)
        def stale(h):
            h.inputs(1);h.flush(.9);h.ego_pub.publish(h.ego(1));h.wait_frame(1);h.flush();assert h.node.startup_ready_count==0 and not h.node.state.latched
        exercise('stale_receipts_do_not_count_as_ready',stale)
        def deadline(h):
            h.ego_pub.publish(h.ego(1));h.wait_frame(1);started=h.node.startup_started
            h.spin(lambda:h.node.state.latched and h.targets[-1].emergency and h.modes[-1].reason=='STARTUP_TIMEOUT',6.)
            assert time.monotonic()-started>=5. and h.targets[-1].emergency and h.modes[-1].reason=='STARTUP_TIMEOUT' and h.node.get_clock().now().nanoseconds==0
            h.frame(2);assert h.node.state.latched
        exercise('steady_5s_timeout_with_frozen_sim_clock_and_no_auto_release',deadline)
        for name,kwargs in [('sensor_fault',dict(fault=True,requests={'zone':(3.,False)})),('invalid_health',dict(incomplete=True)),('emergency_request',dict(requests={'zone':(3.,False),'risk':(0.,True)})),('wrong_stamp',dict(stamp_offset=1))]:
            def fault(h,k=kwargs,n=name):
                h.frame(1,**k);h.spin(lambda:h.node.state.latched and h.targets[-1].emergency is (n!='sensor_fault'));assert h.targets[-1].speed==0
            exercise('startup_'+name+'_not_masked',fault)
        def estop(h):
            h.event(h.estop_pub,Bool(data=True));h.event(h.estop_pub,Bool(data=False));target,_=h.frame(1);assert target.emergency and h.node.state.latched
        exercise('estop_before_first_ego_remains_latched',estop)
        def reset_wait(h):
            h.ego_pub.publish(h.ego(1));h.wait_frame(1);h.reset_reason('RESET_REJECTED:STARTUP_NOT_COMPLETE');assert not h.node.state.latched
        exercise('startup_reset_rejected_without_accidental_latch',reset_wait)
        def reset_fault(h):
            for tick in range(1,6):h.frame(tick,fault=True,requests={'zone':(3.,False)})
            h.frame(6);assert h.node.state.mode=='MRC';h.reset_reason('RESET_ACCEPTED');assert h.targets[-1].speed==0 and h.node.startup_phase=='RUNNING'
            target,_=h.frame(7);assert target.speed==3. and not target.emergency
        exercise('real_fault_reset_requires_stop_and_fresh_inputs',reset_fault)
        def runtime_missing(h):
            h.ready();h.inputs(5,requests={'zone':(3.,False)});h.ego_pub.publish(h.ego(5));h.spin(lambda:h.node.state.latched and h.targets[-1].tick==5 and h.targets[-1].emergency and any(m.tick==5 and 'INPUT_MISSING:risk' in m.reason for m in h.modes),2.)
            assert h.targets[-1].emergency and 'INPUT_MISSING:risk' in h.modes[-1].reason
        exercise('runtime_missing_risk_keeps_legacy_deadline_and_latch',runtime_missing)
        def immutable(h):
            r=h.node.set_parameters([Parameter('startup_timeout',value=10.)]);assert not r[0].successful
        exercise('startup_policy_not_mutable_while_running',immutable)
        def moving(h):
            h.inputs(1);h.flush();h.ego_pub.publish(h.ego(1,.11));h.spin(lambda:any(m.reason=='STARTUP_MOVING' for m in h.modes));assert h.node.state.latched and h.targets[-1].speed==0
        exercise('moving_initial_ego_cannot_use_grace',moving)
        def frozen(h):
            h.frame(1);ego=h.ego(2);ego.header=deepcopy(h.ego(1).header);h.ego_pub.publish(ego)
            h.spin(lambda:any('STARTUP_SESSION_OR_STAMP_CHANGED' in m.reason for m in h.modes) and h.targets[-1].tick==2 and h.targets[-1].emergency);assert h.node.state.latched
        exercise('nonadvancing_stamp_cannot_enter_ready',frozen)
        def partial_emergency(h):
            h.frame(1,requests={'risk':(0.,True)})
            h.spin(lambda:h.targets[-1].emergency and any(m.reason=='STARTUP_EMERGENCY_REQUEST' for m in h.modes))
            assert h.node.state.latched
        exercise('emergency_request_not_masked_by_other_missing_input',partial_emergency)
    if args.part in ('risk','all'):
        h=R.Harness()
        try:
            observations=[];sub=h.probe.create_subscription(String,'/planning/ego_speed_normalization',lambda m:observations.append(json.loads(m.data)),5)
            for tick,value in enumerate((-.0001,-.05,0.,.01),1):
                raw=h.send(tick,90.,speed=value);h.spin(lambda:any(m.tick==tick for m in h.requests));assert raw.speed==value and h.risk.pending[0].speed==max(0.,value)
            h.flush();assert [v['raw_speed'] for v in observations]==[-.0001,-.05] and h.risk.speed_normalizations==2
            assert all(m.speed==12. for m in h.requests);passed('risk_negative_boundary_raw_copy_diagnostics_and_real_output',h.result())
        finally:h.close()
        h=R.Harness()
        try:
            for tick,value in enumerate((-.050000001,float('nan'),float('inf')),1):
                h.send(tick,90.,speed=value);h.spin(lambda:h.risk.last_key is not None and h.risk.last_key[0]==tick and h.risk.done==h.risk.last_key);assert not any(m.tick==tick for m in h.requests)
            assert h.risk.speed_normalizations==0;passed('risk_reverse_and_nonfinite_inputs_still_withheld',h.result())
        finally:h.close()
        h=R.Harness(profile=False)
        try:
            h.withheld(1,route_s=90.,speed=-.0001);assert h.risk.speed_normalizations==1 and not h.requests;passed('risk_speed_correction_does_not_create_missing_context',h.result())
        finally:h.close()
        h=R.Harness()
        try:
            h.send(1,90.,speed=-.0001);h.spin(lambda:any(m.tick==1 for m in h.requests))
            count=h.risk.speed_normalizations;h.send(1,90.,speed=-.0001);h.flush()
            assert h.risk.speed_normalizations==count==1
            result=h.risk.set_parameters([Parameter('ego_speed_negative_tolerance',value=.06)])
            assert not result[0].successful
            passed('risk_duplicate_does_not_recount_and_tolerance_is_immutable',h.result())
        finally:h.close()
        h=R.Harness()
        try:
            h.send(1,-.01,speed=-.0001);h.spin(lambda:h.risk.last_key is not None and h.risk.last_key[0]==1 and h.risk.done==h.risk.last_key)
            assert h.risk.speed_normalizations==1 and not h.requests
            passed('risk_negative_route_s_still_rejected',h.result())
        finally:h.close()
        assert normalize_speed(-.05)==0 and normalize_speed(-.050000001)==-.050000001 and normalize_speed(.02)==.02
        passed('normalizer_exact_inclusive_boundary')
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==v for p,v in watched.items())
    result=dict(status='passed',part=args.part,case_count=len(cases),cases=cases,source_sha256=watched,real_ROS_nodes_exercised=True,synthetic_inputs=True,actual_CARLA_run=False,user_laptop_D45_run=False,legacy_default_nodes_changed=False)
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n');print('RESULT_DIR='+str(out)+'\nINTEGRATION_P0_ROS_CHECK_PASS',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--part',choices=('supervisor','risk','all'),default='all');p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/integration_p0');args=p.parse_args();args.output_root.mkdir(parents=True,exist_ok=True)
    try:run(args)
    except Exception as e:
        failure=dict(status='error',error=str(e),traceback=traceback.format_exc())
        if hasattr(args,'result_dir'):
            (args.result_dir/'summary.json').write_text(json.dumps(failure,indent=2)+'\n');print('RESULT_DIR='+str(args.result_dir))
        traceback.print_exc();print('INTEGRATION_P0_ROS_CHECK_FAIL',flush=True);raise SystemExit(1)
