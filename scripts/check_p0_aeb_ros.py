#!/usr/bin/env python3
"""D51: actual AEB, startup Supervisor, Health and Zone; synthetic inputs only."""
import argparse
from copy import deepcopy
import hashlib
from html import escape
import json
from pathlib import Path
import tempfile
import traceback
from types import SimpleNamespace

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from pp_msgs.msg import Object, ObjectArray, SpeedRequest
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String

from pp_safety.aeb_speed_trial import SpeedToleranceAeb
from pp_planning.supervisor_startup_trial import StartupSupervisor
import check_health_ros as Health
from check_zone_info_ros import Harness as MapHarness

ROOT = Path(__file__).resolve().parents[1]


def make_supervisor(**kwargs):
    overrides = kwargs.pop('parameter_overrides', [])
    return StartupSupervisor(parameter_overrides=[*overrides, Parameter('method', value='aeb')], **kwargs)


Health.Supervisor = make_supervisor


class Harness(MapHarness):
    def __init__(self, aeb_profile=None):
        super().__init__()
        self.probe.destroy_publisher(self.req_pub)  # Only actual Zone and AEB send requests.
        aeb_args = ['--ros-args', '--params-file', str(ROOT/'src/pp_bringup/config/aeb_baseline.yaml')]
        if aeb_profile is not None:
            aeb_args += ['--params-file', str(aeb_profile)]
        self.aeb = SpeedToleranceAeb(cli_args=aeb_args)
        self.executor.add_node(self.aeb)
        self.objects_pub = self.probe.create_publisher(ObjectArray, '/perception/objects', 5)
        self.estop_pub = self.probe.create_publisher(Bool, '/system/estop', 5)
        self.requests, self.statuses, self.normalizations = [], [], []
        self.probe.create_subscription(SpeedRequest, '/planning/speed_requests',
            lambda m: self.requests.append(m) if m.source == 'aeb_baseline' else None, 5)
        self.probe.create_subscription(DiagnosticArray, '/planning/aeb_status', self.statuses.append, 5)
        self.probe.create_subscription(String, '/planning/aeb_ego_speed_normalization',
            lambda m: self.normalizations.append(json.loads(m.data)), 5)
        self.spin(lambda: self.objects_pub.get_subscription_count() == 1
                  and self.aeb.status_pub.get_subscription_count() >= 1
                  and self.ego_pub.get_subscription_count() == 4
                  and self.estop_pub.get_subscription_count() == 1)
        for topic in ('/clock', '/ego/state', '/planning/zone_info', '/system/health',
                      '/control/target_speed', '/perception/objects'):
            assert self.probe.count_publishers(topic) == 1, 'DUPLICATE_PUBLISHER:' + topic
        assert self.probe.count_publishers('/planning/speed_requests') == 2
        assert not any('/sim/' in sub.topic_name for sub in self.aeb.subscriptions)

    def step(self, tick, speed=0., people=(), camera=True, corrupt=None, mutate_ego=None):
        ego = self.ego(tick)
        ego.speed, ego.route_s = float(speed), 30.
        ego.pose.position.x = 30.
        if mutate_ego is not None:
            mutate_ego(ego)
        self.clock(ego)
        self.sensors(ego, camera=camera)
        self.ego_pub.publish(ego)
        if people is not None:
            objects = ObjectArray(header=deepcopy(ego.header), tick=tick)
            for i, (x,y,vx,vy,age) in enumerate(people, 1):
                objects.objects.append(Object(track_id=i,class_name='person',age=age,
                    distance=float((x*x+y*y)**.5),confidence=.9,num_points=8))
                obj = objects.objects[-1]
                obj.position.x, obj.position.y = ego.pose.position.x+x, y
                obj.velocity.x, obj.velocity.y = vx, vy
            if corrupt:
                corrupt(objects)
            self.objects_pub.publish(objects)
        self.spin(lambda: any(any(v.key == 'tick' and v.value == str(tick) for v in item.values)
                                 for msg in self.statuses for item in msg.status))
        self.target(tick)
        self.flush(.03)
        return [m for m in self.targets if m.tick == tick][-1], ego

    def ready(self):
        for tick in (1,2,3):
            target,_ = self.step(tick)
            self.spin(lambda: self.supervisor.startup_ready_count == tick)
            assert target.speed == 0. and not target.emergency
        assert self.supervisor.startup_phase == 'RUNNING'
        target,_ = self.step(4)
        assert target.speed == 8. and not target.emergency

    def denied(self, tick, reason):
        self.spin(lambda: any(m.tick == tick and m.emergency for m in self.targets))
        assert not any(m.tick == tick for m in self.requests)
        assert self.supervisor.state.latched
        assert any(reason in item.message and any(v.key == 'tick' and v.value == str(tick) for v in item.values)
                   for msg in self.statuses for item in msg.status)

    def result(self):
        value = super().result()
        value.update(startup_phase=self.supervisor.startup_phase,
            startup_ready_count=self.supervisor.startup_ready_count,
            supervisor_latched=self.supervisor.state.latched,
            aeb_requests=[dict(tick=m.tick,speed=m.speed,emergency=m.emergency,reason=m.reason,
                              frame=m.header.frame_id,stamp_ns=self.aeb.stamp(m)) for m in self.requests],
            aeb_statuses=[dict((v.key,v.value) for v in item.values) for msg in self.statuses for item in msg.status],
            speed_normalizations=self.normalizations)
        return value

    def close(self):
        self.executor.remove_node(self.aeb)
        self.aeb.destroy_node()
        super().close()


def run(out):
    manifest = ROOT/'scripts/p0_aeb_baseline.json'
    expected = json.loads(manifest.read_text())['required_source_sha256']
    for path,digest in expected.items():
        actual = ROOT/path
        if actual.is_symlink() or not actual.is_file() or hashlib.sha256(actual.read_bytes()).hexdigest() != digest:
            raise ValueError('AEB_BASELINE_CHANGED:' + path)
    paths = [Path(__file__).resolve(), *[ROOT/p for p in (
        'src/pp_safety/pp_safety/aeb_node.py','src/pp_safety/pp_safety/aeb_core.py',
        'src/pp_safety/pp_safety/aeb_speed_trial.py','src/pp_safety/pp_safety/health_node.py',
        'src/pp_planning/pp_planning/supervisor_startup_trial.py','src/pp_planning/pp_planning/supervisor_node.py',
        'src/pp_planning/pp_planning/zone_info_node.py','src/pp_bringup/config/aeb_baseline.yaml',
        'src/pp_bringup/config/zone_manager.yaml','src/pp_msgs/msg/Object.msg',
        'src/pp_bringup/launch/p0_aeb_trial.launch.py','scripts/check_health_ros.py',
        'scripts/check_zone_ros.py','scripts/check_zone_info_ros.py','scripts/p0_aeb_baseline.json')]]
    sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    watched = {str(p):sha(p) for p in paths}
    cases = []
    def exercise(name, function):
        h = None
        try:
            h = Harness()
            function(h)
            cases.append(dict(name=name,status='passed',observations=h.result()))
            print('P0_AEB_CASE=' + name + ':passed', flush=True)
        finally:
            if h is not None:
                h.close()
            elif rclpy.ok():
                rclpy.shutdown()

    exercise('actual_four_nodes_three_tick_startup_and_release', lambda h:h.ready())
    def small_negative(h):
        for tick,speed in ((1,-.0001),(2,-.05),(3,-0.)):
            target,ego = h.step(tick,speed=speed)
            h.spin(lambda: h.supervisor.startup_ready_count == tick)
            assert ego.speed == speed and target.speed == 0. and not target.emergency
            h.ego_pub.publish(ego)
            h.flush(.01)
        assert h.aeb.speed_normalizations == 3
        assert [n['raw_speed'] for n in h.normalizations] == [-.0001,-.05,-0.]
        assert all(n['used_speed'] == 0. for n in h.normalizations)
        target,_=h.step(4)
        assert target.speed == 8. and not target.emergency
    exercise('tiny_negative_boundary_copy_and_duplicate',small_negative)
    urgent = [(7.3,0.,0.,0.,2)]
    def ttc(h):
        h.ready()
        target,ego = h.step(5,speed=5.,people=urgent)
        assert target.speed == 0. and target.emergency and not h.supervisor.state.latched
        request = [m for m in h.requests if m.tick == 5][-1]
        assert request.header == ego.header and request.reason == 'AEB_TTC'
    exercise('confirmed_TTC_reaches_actual_supervisor',ttc)
    def first_urgent(h):
        target,_ = h.step(1,people=[(0.,0.,0.,0.,2)])
        h.spin(lambda: h.supervisor.state.latched)
        assert h.supervisor.startup_phase == 'FAILED'
        assert any(m.tick == 1 and m.emergency and m.speed == 0. for m in h.targets)
    exercise('urgent_during_startup_is_not_hidden',first_urgent)
    def missing(h):
        h.ready();h.step(5,people=None);h.denied(5,'REPLY_DEADLINE')
        target,_ = h.step(6)
        assert target.speed == 0. and target.emergency
    exercise('missing_objects_latches_and_recovery_does_not_release',missing)
    def wrong_header(h):
        h.ready();h.step(5,corrupt=lambda msg:setattr(msg.header,'frame_id','base_link'))
        h.denied(5,'INPUT_HEADER_MISMATCH')
    exercise('mismatched_objects_never_become_clear',wrong_header)
    def invalid(h,value):
        h.ready();h.step(5,speed=value);h.denied(5,'INVALID_EGO_POSE_OR_SPEED')
        assert h.aeb.speed_normalizations == 0
    exercise('actual_reverse_remains_rejected',lambda h:invalid(h,-.050000001))
    exercise('nonfinite_speed_remains_rejected',lambda h:invalid(h,float('nan')))
    def uncertain(h):
        h.ready();h.step(5,speed=5.,people=[(7.3,0.,0.,0.,1)])
        h.denied(5,'PERSON_OBSERVATION_UNCONFIRMED')
    exercise('first_observation_uncertainty_not_zero_velocity',uncertain)
    def mixed(h):
        h.ready();target,_ = h.step(5,speed=5.,people=[*urgent,(20.,0.,0.,0.,1)])
        assert target.speed == 0. and target.emergency
        assert [m for m in h.requests if m.tick == 5][-1].reason == 'AEB_TTC_WITH_UNCONFIRMED_INPUTS'
    exercise('known_urgent_not_masked_by_uncertain_person',mixed)
    def estop(h):
        h.ready();h.estop_pub.publish(Bool(data=True));h.flush(.03)
        target,_=h.step(5)
        assert target.speed == 0. and target.emergency and h.supervisor.state.latched
    exercise('estop_retains_priority',estop)
    def camera_loss(h):
        h.ready()
        for tick in range(5,11):
            target,_ = h.step(tick,camera=False)
        assert target.speed == 0. and not target.emergency and h.supervisor.state.latched
        assert not all(s.ok for s in h.health[-1].sensors)
    exercise('actual_health_camera_loss_is_not_hidden',camera_loss)
    def quality_flag(h):
        ego=h.ego(1)
        obj=Object(track_id=1,class_name='person',age=2,confidence=.9,num_points=8,distance=20.)
        obj.position.x=20.
        values={k:getattr(obj,k) for k in obj.get_fields_and_field_types()}
        values['velocity_unknown']=True
        proxy=SimpleNamespace(**values)
        people=h.aeb.people(ego,SimpleNamespace(objects=[proxy]))
        assert people[0].relative_vx is None and not people[0].reliable
        from pp_safety.aeb_core import evaluate
        result=evaluate(people,12.,frame_id='base_link')
        assert not result.request_ready and result.reason == 'PERSON_OBSERVATION_UNCONFIRMED'
        assert not h.aeb.set_parameters([Parameter('ego_speed_negative_tolerance',value=.04)])[0].successful
    exercise('explicit_unknown_velocity_guard_and_frozen_policy',quality_flag)
    assert all(sha(Path(p)) == value for p,value in watched.items())
    return dict(status='passed',case_count=len(cases),cases=cases,input_sha256=watched,
        method='aeb',actual_ROS_nodes=['StartupSupervisor','SpeedToleranceAeb','HealthMonitor','ZoneInfoManager'],
        synthetic_inputs=True,shared_interface_modified=False,GT_read=False,
        user_D50_bag_replayed=False,C3_inference_run=False,Fusion_started=False,
        whole_pipeline_20hz_validated=False,CARLA_closed_loop_run=False,
        scope='TTC comparison AEB plus P0 startup; synthetic objects, sensors and maps; four actual nodes in one ROS executor')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day51')
    args=parser.parse_args();args.output_root=args.output_root.expanduser();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='p0_aeb_',dir=args.output_root))
    try:
        result=run(out);code=0;marker='P0_AEB_INTEGRATION_CHECK_PASS'
    except Exception as error:
        result=dict(status='error',error=str(error),traceback=traceback.format_exc());code=1;marker='P0_AEB_INTEGRATION_CHECK_FAIL'
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    page='<meta charset="utf-8"><h1>D51 AEB·P0 연결 검사</h1><p>TTC 비교용 AEB와 실제 Supervisor·Health·Zone을 합성 입력으로 검사합니다. 실제 C3/Fusion 입력 재생·CARLA 제동·20Hz 검증은 포함하지 않습니다.</p><p>상태: '+escape(result['status'])+'</p><pre>'
    page+=escape(json.dumps({k:result[k] for k in ('method','case_count','scope')} if code==0 else result,ensure_ascii=False,indent=2))+'</pre>'
    (out/'index.html').write_text(page)
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+marker,flush=True)
    return code


if __name__=='__main__':
    raise SystemExit(main())
