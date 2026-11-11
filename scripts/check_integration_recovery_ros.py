#!/usr/bin/env python3
"""PR 6767739105 recovery checks with real ROS nodes and synthetic sensor packets."""
import argparse
from copy import deepcopy
from html import escape
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import traceback
import rclpy
from rclpy.parameter import Parameter
from pp_msgs.msg import SensorHealth,SensorStatus,SpeedRequest,ZoneInfo,TargetSpeed,EgoState
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import Bool
from pp_planning.supervisor_response_grace import ResponseGraceSupervisor
from pp_planning.presentation_creep_risk import PresentationCreepRisk
from pp_safety.partial_aeb_trial import PartialObservationAeb
from pp_tracking.partial_fusion import PartialObservationFusion
import check_supervisor_response_grace as S
import check_p0_aeb_ros as A
import check_occlusion_trials_ros as L
import check_presentation_ros as P
import check_fusion_ros as F

ROOT=Path(__file__).resolve().parents[1]
ORIGINAL_SUPERVISOR=ResponseGraceSupervisor
ORIGINAL_LIDAR=L.LidarZoneInfoManager


def supervisor(**kwargs):
    overrides=kwargs.pop('parameter_overrides',[])
    return ORIGINAL_SUPERVISOR(parameter_overrides=[*overrides,
        Parameter('response_grace_negative_tolerance',value=.2)],**kwargs)


def aeb(**kwargs):
    overrides=kwargs.pop('parameter_overrides',[])
    return PartialObservationAeb(parameter_overrides=[*overrides,
        Parameter('ego_speed_negative_tolerance',value=.2),Parameter('max_tilt',value=.05),
        Parameter('max_yaw_rate',value=.05)],**kwargs)


def lidar(**kwargs):
    overrides=kwargs.pop('parameter_overrides',[])
    return ORIGINAL_LIDAR(parameter_overrides=[*overrides,Parameter('lidar_sparse_recovery',value=True)],**kwargs)


def aeb_harness():
    A.SpeedToleranceAeb=aeb
    def create(**kwargs):
        overrides=kwargs.pop('parameter_overrides',[])
        return supervisor(parameter_overrides=[*overrides,Parameter('method',value='aeb')],**kwargs)
    A.Health.Supervisor=create
    return A.Harness()


def risk_harness():
    def risk(**kwargs):
        overrides=kwargs.pop('parameter_overrides',[])
        return PresentationCreepRisk(parameter_overrides=[*overrides,
            Parameter('ego_speed_negative_tolerance',value=.2),Parameter('zone_config',value=str(ROOT/'src/pp_bringup/config/zone_manager.yaml')),
            Parameter('right_lanes',value=1),Parameter('left_lanes',value=0)],**kwargs)
    P.R.RiskEvaluator=risk;P.Health.Supervisor=supervisor
    return P.RiskHarness()


def rear_step(h,tick,shift=0.):
    # Publish the synthetic sensor before the ego tick's 25 ms publication
    # budget. The old helper waited 50 ms before supplying any LiDAR input.
    ego=EgoState(tick=tick,speed=0.,route_s=30.)
    ego.header.frame_id='map';ego.header.stamp.sec=100;ego.header.stamp.nanosec=tick*50_000_000
    ego.pose.position.x=30.;ego.pose.orientation.w=1.
    h.clock_pub.publish(Clock(clock=deepcopy(ego.header.stamp)))
    h.spin(lambda:h.node.get_clock().now().nanoseconds==h.node.stamp_ns(ego))
    points=[(22.+shift,y,z-1.6) for y in (-2.2,-1.8,-1.4,-1.) for z in (.3,1.8)]
    msg=PointCloud2(header=deepcopy(ego.header),height=1,width=len(points),point_step=12,row_step=len(points)*12)
    msg.header.frame_id='lidar_top'
    msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
    msg.data=b''.join(struct.pack('<fff',*p) for p in points)
    h.cloud_pub.publish(msg);h.ego_pub.publish(ego);h.flush(.05)
    return ego


class FullChain(F.Harness):
    def __init__(self):
        F.FusionTracker=PartialObservationFusion
        super().__init__()
        self.aeb=aeb(parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.supervisor=supervisor(parameter_overrides=[Parameter('method',value='aeb'),Parameter('use_sim_time',value=True)])
        self.executor.add_node(self.aeb);self.executor.add_node(self.supervisor)
        self.zone_pub=self.probe.create_publisher(ZoneInfo,'/planning/zone_info',20)
        self.health_pub=self.probe.create_publisher(SensorHealth,'/system/health',20)
        self.zone_req_pub=self.probe.create_publisher(SpeedRequest,'/planning/speed_requests',20)
        self.targets=[];self.requests=[]
        self.probe.create_subscription(TargetSpeed,'/control/target_speed',self.targets.append,20)
        self.probe.create_subscription(SpeedRequest,'/planning/speed_requests',self.requests.append,20)
        self.spin(lambda:self.aeb.request_pub.get_subscription_count()>=2
            and self.zone_pub.get_subscription_count()>=2 and self.health_pub.get_subscription_count()>=1)
    def step(self,tick,**kwargs):
        ego=self.packet(tick)['ego']
        self.zone_pub.publish(ZoneInfo(header=deepcopy(ego.header),tick=tick,zone_type=0,speed_limit=8.))
        self.zone_req_pub.publish(SpeedRequest(header=deepcopy(ego.header),tick=tick,source='zone',speed=8.))
        health=SensorHealth(header=deepcopy(ego.header),tick=tick,ego_state_ok=True,
            sensors=[SensorStatus(name=n,ok=True) for n in ('camera_front','lidar_top')])
        self.health_pub.publish(health)
        self.send(tick,**kwargs)
        self.spin(lambda:any(m.tick==tick for m in self.targets));self.flush(.02)
        return [m for m in self.targets if m.tick==tick][-1]
    def close(self):
        for node in (self.aeb,self.supervisor):self.executor.remove_node(node);node.destroy_node()
        super().close()


def run():
    names=('src/pp_planning/pp_planning/supervisor_response_grace.py',
        'src/pp_planning/pp_planning/risk_speed_trial.py','src/pp_safety/pp_safety/aeb_speed_trial.py',
        'src/pp_safety/pp_safety/partial_aeb_trial.py','src/pp_planning/pp_planning/lidar_occluder_core.py',
        'src/pp_planning/pp_planning/lidar_zone_trial.py','src/pp_tracking/pp_tracking/partial_position_core.py',
        'src/pp_tracking/pp_tracking/partial_fusion.py','scripts/check_integration_recovery_ros.py')
    hashes={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names}
    providers={n:Path(sys.modules[n].__file__) for n in ('pp_tracking.fusion_node','pp_integration.context','pp_integration.fusion_ctx','pp_integration.risk_ctx')}
    provider_hashes={n:hashlib.sha256(p.read_bytes()).hexdigest() for n,p in providers.items()}
    cases=[]
    def exercise(name,factory,test):
        h=None
        try:
            h=factory();test(h);cases.append(dict(name=name,status='passed'))
            print('INTEGRATION_RECOVERY_CASE='+name+':passed',flush=True)
        finally:
            if h is not None:h.close()
            elif rclpy.ok():rclpy.shutdown()
    S.ResponseGraceSupervisor=supervisor
    def rebound(h):
        h.ready()
        for tick,value in enumerate((-.052,-.2,-0.,-.00001),5):
            target,_=h.frame(tick,speed=value);assert target.speed==3. and not h.node.state.latched
            assert h.node.last_ego.speed==0.
        assert h.node.speed_observation['raw_speed']==-.00001
    exercise('Supervisor_rebound_inclusive_point_two_and_raw_copy',S.Harness,rebound)
    def reverse(h):
        h.ready();target,mode=h.frame(5,speed=-.200001)
        assert target.speed==0. and h.node.state.latched and 'INVALID_EGO' in mode.reason
    exercise('Supervisor_true_reverse_still_latches',S.Harness,reverse)
    def recover(h):
        h.ready();h.missing(5);target,_=h.frame(6,speed=-.052)
        assert target.speed==3. and not h.node.state.latched and h.node.grace.count==0
        assert not h.node.set_parameters([Parameter('response_grace_negative_tolerance',value=.1)])[0].successful
    exercise('rebound_recovers_after_transient_loss_and_policy_is_frozen',S.Harness,recover)
    def estop(h):
        h.ready();h.estop_pub.publish(Bool(data=True));h.flush(.03);target,_=h.frame(5,speed=-.052)
        assert target.speed==0. and target.emergency and h.node.state.latched
    exercise('estop_is_not_released_by_rebound_normalization',S.Harness,estop)
    def risk_speed(h):
        h.ready();target=h.step(5,speed=-.2)
        assert target.speed==8. and h.risk.last_speed_observation['used_speed']==0.
        assert not h.supervisor.state.latched
    exercise('Risk_and_Supervisor_share_rebound_boundary',risk_harness,risk_speed)
    def tilt(h):
        h.ready()
        def pitch(ego):ego.pose.orientation.y=math.sin(.0303/2);ego.pose.orientation.w=math.cos(.0303/2)
        target,raw=h.step(5,speed=-.052,mutate_ego=pitch)
        assert raw.speed==-.052 and target.speed==8. and not h.supervisor.state.latched
        assert any(m.tick==5 for m in h.requests)
    exercise('AEB_point_0303_pitch_and_rebound_now_publish',aeb_harness,tilt)
    def too_tilted(h):
        h.ready()
        def pitch(ego):ego.pose.orientation.y=math.sin(.0501/2);ego.pose.orientation.w=math.cos(.0501/2)
        target,_=h.step(5,mutate_ego=pitch)
        assert target.speed==0. and not any(m.tick==5 for m in h.requests)
        assert any('PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED'==i.message for m in h.statuses for i in m.status)
    exercise('AEB_pitch_above_point_05_still_withheld',aeb_harness,too_tilted)
    def uncertain(h):
        h.ready();target,_=h.step(5,people=[(10.,0.,0.,0.,1)])
        assert target.speed==0. and target.emergency and not h.supervisor.state.latched
        assert any(m.tick==5 and m.reason=='AEB_UNCONFIRMED_OBJECT_STOP' for m in h.requests)
    exercise('AEB_first_observation_uncertainty_returns_stop_not_missing',aeb_harness,uncertain)
    L.LidarZoneInfoManager=lidar
    def rear(h):
        for tick in range(1,6):
            rear_step(h,tick);h.spin(lambda:any(m.tick==tick for m in h.infos))
        assert all(len(m.occlusions)==1 and not m.occlusions[0].cleared for m in h.infos)
        assert len({m.occlusions[0].obstacle_id for m in h.infos})==1
        assert h.infos[-1].occlusions[0].s_end>=58.
        assert not h.node.set_parameters([Parameter('lidar_sparse_recovery',value=False)])[0].successful
    exercise('rear_face_provisional_ZoneInfo_every_tick_then_same_confirmed_ID',L.LidarHarness,rear)
    def moving(h):
        for tick in range(1,8):rear_step(h,tick,shift=tick*.15)
        assert len(h.infos)==7 and all(m.occlusions for m in h.infos)
        assert not h.node.detector.tracks[1]['candidate']
    exercise('moving_clusters_publish_provisional_without_claiming_stationary',L.LidarHarness,moving)
    def no_cloud(h):
        h.step(1,cloud=False)
        assert len(h.infos)==1 and h.infos[0].speed_limit==0. and not h.infos[0].occlusions
    exercise('missing_sensor_publishes_unknown_stop_not_free_ZoneInfo',L.LidarHarness,no_cloud)
    def invalid_cloud(h):
        h.step(1,bad=True)
        assert len(h.infos)==1 and h.infos[0].speed_limit==0. and not h.infos[0].occlusions
    exercise('malformed_sensor_publishes_unknown_stop_not_free_ZoneInfo',L.LidarHarness,invalid_cloud)
    def sensor_chain(h):
        infos=[];h.probe.create_subscription(ZoneInfo,'/planning/zone_info',infos.append,20)
        for tick in range(1,8):
            target=h.step(tick)
            if tick<=3:assert target.speed==0.
            else:assert target.speed>0. and not target.emergency
        assert h.supervisor.startup_phase=='RUNNING' and not h.supervisor.state.latched
        assert all(any(m.tick==tick and m.occlusions for m in infos) for tick in range(1,8))
        target=h.step(8,route_s=51.,speed=1.);assert target.speed==1. and not target.emergency
        target=h.step(9,[P.R.person(x=54.,y=0.)],route_s=51.,speed=1.)
        assert target.speed==0. and target.emergency and not h.supervisor.state.latched
    exercise('provisional_LiDAR_Risk_Supervisor_no_response_gap_and_child_priority',L.SensorRiskHarness,sensor_chain)
    def chain(h):
        for tick in (1,2,3):assert h.step(tick,empty=True).speed==0.
        assert h.supervisor.startup_phase=='RUNNING'
        assert h.step(4,empty=True).speed==8.
        assert h.step(5).speed==0.  # First measured position, velocity still unknown.
        h.step(6)
        first=h.outputs[-1].objects[0];identity=first.track_id
        def hidden(packet):packet['detections'].detections[0].y_max=479.
        for tick in (7,8,9):
            target=h.step(tick,empty=True) if tick==7 else h.step(tick,corrupt=hidden)
            assert target.speed==0. and target.emergency
            output=[m for m in h.outputs if m.tick==tick][-1]
            assert len(output.objects)==1 and output.objects[0].track_id==identity
            assert output.objects[0].confidence==0. and output.objects[0].num_points==0
            assert any(m.tick==tick and m.reason=='AEB_UNCONFIRMED_OBJECT_STOP' for m in h.requests)
        assert not h.supervisor.state.latched and h.supervisor.grace.count==0
        assert all(any(m.tick==tick for m in h.outputs) for tick in range(1,10))
        h.step(10);assert h.step(11).speed==8. and not h.supervisor.state.latched
    exercise('Fusion_to_AEB_to_Supervisor_partial_hold_and_recovery',FullChain,chain)
    assert all(hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in hashes.items())
    assert all(hashlib.sha256(providers[n].read_bytes()).hexdigest()==h for n,h in provider_hashes.items())
    return dict(status='passed',case_count=len(cases),cases=cases,synthetic_inputs=True,
        CARLA_started=False,actual_reported_scenes_replayed=False,control_reference='bf12c9e',
        source_sha256=hashes,integration_provider_sha256=provider_hashes)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/integration_recovery')
    args=p.parse_args();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='integration_recovery_',dir=args.output_root))
    try:result=run();code=0
    except Exception as error:result=dict(status='error',error=str(error),traceback=traceback.format_exc());code=1
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    (out/'index.html').write_text('<meta charset="utf-8"><h1>Integration recovery trial</h1><pre>'+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+('INTEGRATION_RECOVERY_CHECK_PASS' if code==0 else 'INTEGRATION_RECOVERY_CHECK_FAIL'),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
