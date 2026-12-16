#!/usr/bin/env python3
"""Synthetic ROS connections for creep first, then sensor-only occluder candidates."""
import argparse
from copy import deepcopy
import hashlib
from html import escape
import json
from pathlib import Path
import struct
import tempfile
import time
import traceback
import sys

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path as RoutePath
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage
from pp_msgs.msg import EgoState, ZoneInfo, SpeedRequest, ZoneMap

from pp_planning.presentation_creep_risk import PresentationCreepRisk
from pp_planning.lidar_zone_trial import LidarZoneInfoManager
from pp_planning.supervisor_response_grace import ResponseGraceSupervisor
import check_presentation_ros as P
from check_zone_ros import make_map
from check_zone_info_ros import route_map, obstacle_map

ROOT = Path(__file__).resolve().parents[1]


class LidarHarness:
    def __init__(self, tf=True, route=True):
        rclpy.init(args=[])
        self.node=LidarZoneInfoManager(parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.probe=rclpy.create_node('occluder_probe');self.executor=SingleThreadedExecutor()
        self.executor.add_node(self.node);self.executor.add_node(self.probe)
        q=QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE)
        latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ego_pub=self.probe.create_publisher(EgoState,'/ego/state',q)
        self.cloud_pub=self.probe.create_publisher(PointCloud2,'/ego/lidar/points',q)
        self.clock_pub=self.probe.create_publisher(Clock,'/clock',q)
        self.map_pub=self.probe.create_publisher(ZoneMap,'/map/zones',latched)
        self.route_pub=self.probe.create_publisher(RoutePath,'/map/route',latched)
        self.tf_pub=self.probe.create_publisher(TFMessage,'/tf_static',latched)
        self.infos=[];self.requests=[];self.statuses=[]
        self.probe.create_subscription(ZoneInfo,'/planning/zone_info',self.infos.append,q)
        self.probe.create_subscription(SpeedRequest,'/planning/speed_requests',self.requests.append,q)
        self.probe.create_subscription(DiagnosticArray,'/planning/occluder_status',self.statuses.append,q)
        self.spin(lambda:self.ego_pub.get_subscription_count()==1 and self.cloud_pub.get_subscription_count()==1
                  and self.node.info_pub.get_subscription_count()==1)
        assert not any(s.topic_name.startswith('/sim/') or s.topic_name=='/map/static_obstacles' for s in self.node.subscriptions)
        assert self.probe.count_publishers('/planning/zone_info')==1
        self.map_pub.publish(make_map())
        if route:self.route_pub.publish(route_map())
        if tf:
            t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id='lidar_top'
            t.transform.rotation.w=1.;t.transform.translation.z=1.6
            self.tf_pub.publish(TFMessage(transforms=[t]))
        self.flush(.04)

    def spin(self,predicate,timeout=2.):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            self.executor.spin_once(timeout_sec=.005)
            if predicate():return
        raise RuntimeError('ROS_WAIT_TIMEOUT')

    def flush(self,seconds=.03):
        end=time.monotonic()+seconds
        while time.monotonic()<end:self.executor.spin_once(timeout_sec=.002)

    def step(self,tick,dx=0.,cloud=True,bad=False,wrong_stamp=False):
        ego=EgoState(tick=tick,speed=0.,route_s=30.)
        ego.header.frame_id='map';ego.header.stamp.sec=100;ego.header.stamp.nanosec=tick*50_000_000
        ego.pose.position.x=30.;ego.pose.orientation.w=1.
        clock=Clock();clock.clock=deepcopy(ego.header.stamp);self.clock_pub.publish(clock)
        self.spin(lambda:self.node.get_clock().now().nanoseconds==self.node.stamp_ns(ego))
        if cloud:
            points=[(17.+x+dx,y,z-1.6) for x in np.arange(0,6.01,.25) for y in (-2.,-2.2) for z in (.3,2.)]
            msg=PointCloud2(header=deepcopy(ego.header),height=1,width=len(points),point_step=12,row_step=len(points)*12)
            msg.header.frame_id='lidar_top'
            if wrong_stamp:msg.header.stamp.nanosec+=1
            msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
            msg.data=b''.join(struct.pack('<fff',*p) for p in points)
            if bad:msg.row_step-=1
            self.cloud_pub.publish(msg)
        self.ego_pub.publish(ego);self.flush(.05)
        return ego

    def result(self):
        return dict(infos=[dict(tick=m.tick,occlusions=[dict(id=c.obstacle_id,s_start=c.s_start,s_end=c.s_end,lateral_gap=c.lateral_gap) for c in m.occlusions]) for m in self.infos],
            requests=[dict(tick=m.tick,speed=m.speed,reason=m.reason) for m in self.requests],
            statuses=[s.message for m in self.statuses for s in m.status],
            subscriptions=[s.topic_name for s in self.node.subscriptions])

    def close(self):
        self.executor.shutdown();self.node.destroy_node();self.probe.destroy_node()
        if rclpy.ok():rclpy.shutdown()


class SensorRiskHarness(P.RiskHarness):
    def __init__(self):
        def supervisor(**kwargs):
            return ResponseGraceSupervisor(**kwargs)
        def risk(**kwargs):
            return PresentationCreepRisk(parameter_overrides=[
                Parameter('zone_config',value=str(ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                Parameter('left_lanes',value=1),Parameter('right_lanes',value=0),
                Parameter('occlusion_creep_speed',value=1.)],**kwargs)
        P.Health.Supervisor=supervisor;P.R.RiskEvaluator=risk
        super().__init__()
        self.executor.remove_node(self.zone);self.zone.destroy_node()
        self.zone=LidarZoneInfoManager(parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.executor.add_node(self.zone)
        q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_pub=self.probe.create_publisher(TFMessage,'/tf_static',q)
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id='lidar_top'
        t.transform.rotation.w=1.;t.transform.translation.z=1.6
        self.tf_pub.publish(TFMessage(transforms=[t]))
        self.spin(lambda:self.zone.route_msg is not None and self.zone.map_msg is not None)

    def sensors(self,ego,camera=True,lidar=True):
        super().sensors(ego,camera=camera,lidar=False)
        if lidar:
            points=[(47.+x-ego.pose.position.x,y,z-1.6) for x in np.arange(0,6.01,.25)
                    for y in (-2.,-2.2) for z in (.3,2.)]
            msg=PointCloud2(header=deepcopy(ego.header),height=1,width=len(points),point_step=12,row_step=len(points)*12)
            msg.header.frame_id='lidar_top'
            msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
            msg.data=b''.join(struct.pack('<fff',*p) for p in points)
            self.lidar_pub.publish(msg)


def run():
    source_names = (
        'src/pp_planning/pp_planning/occlusion_creep.py','src/pp_planning/pp_planning/presentation_creep_risk.py',
        'src/pp_planning/pp_planning/lidar_occluder_core.py','src/pp_planning/pp_planning/lidar_zone_trial.py',
        'src/pp_planning/pp_planning/risk_core.py','src/pp_planning/pp_planning/risk_integration.py',
        'src/pp_planning/pp_planning/risk_node.py','src/pp_planning/pp_planning/presentation_risk.py',
        'src/pp_planning/pp_planning/zone_node.py','src/pp_planning/pp_planning/zone_info_node.py',
        'src/pp_tracking/pp_tracking/fusion_ros_adapter.py','scripts/check_occlusion_trials_ros.py')
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    watched = {name: sha(ROOT/name) for name in source_names}
    providers = {name: Path(sys.modules[name].__file__) for name in ('pp_integration.risk_ctx','pp_integration.context')}
    provider_hashes = {name: sha(path) for name,path in providers.items()}
    cases=[]
    def exercise(name,factory,function):
        h=None
        try:
            h=factory();function(h);cases.append(dict(name=name,status='passed',observations=h.result()))
            print('OCCLUSION_TRIAL_CASE='+name+':passed',flush=True)
        finally:
            if h is not None:h.close()
            elif rclpy.ok():rclpy.shutdown()
    def risk_factory(speed=1.):
        def create(**kwargs):
            overrides=kwargs.pop('parameter_overrides',[])
            return PresentationCreepRisk(parameter_overrides=[*overrides,
                Parameter('zone_config',value=str(ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                Parameter('right_lanes',value=1),Parameter('left_lanes',value=0),
                Parameter('occlusion_creep_speed',value=speed)],**kwargs)
        P.R.RiskEvaluator=create
        return P.RiskHarness()
    def creep(h):
        h.ready();target=h.step(5,route_s=51.,speed=1.)
        assert target.speed==1. and not target.emergency
        assert any(r.tick==5 and r.reason=='OCCLUSION_CREEP_BOUND' for r in h.requests)
    exercise('creep_at_side_end_with_current_providers',risk_factory,creep)
    def child(h):
        h.ready();target=h.step(5,[P.R.person(x=54.,y=0.)],route_s=51.,speed=1.)
        assert target.speed==0. and target.emergency
        target=h.step(6,route_s=51.,speed=0.)
        assert target.speed==0. and h.risk.core.pedestrians.held
    exercise('visible_child_and_unreobserved_child_override_creep',risk_factory,child)
    def strict(h):
        h.ready();target=h.step(5,route_s=51.,speed=1.2)
        assert target.speed==0. and target.emergency
    exercise('above_creep_still_enforces_stopping_envelope',risk_factory,strict)
    def missing(h):
        h.ready();target=h.step(5,people=None,route_s=51.)
        assert target.speed==0. and target.emergency and not any(r.tick==5 for r in h.requests)
    exercise('missing_objects_do_not_enable_creep',risk_factory,missing)
    def default(h):
        h.ready();target=h.step(5,route_s=51.);assert target.speed==0.
    exercise('zero_creep_retains_original_stop',lambda:risk_factory(0.),default)
    def frozen(h):
        assert not h.risk.set_parameters([Parameter('occlusion_creep_speed',value=.5)])[0].successful
    exercise('creep_parameter_frozen_at_runtime',risk_factory,frozen)
    def blocked(h):
        h.ready();msg=obstacle_map();msg.obstacles[0].pose.position.y=0.
        h.obstacle_pub.publish(msg);h.flush(.03)
        target=h.step(5,route_s=46.,speed=1.);assert target.speed==0.
    exercise('corridor_obstacle_is_not_crept_through',risk_factory,blocked)

    def stationary(h):
        for tick in range(1,5):
            h.step(tick);assert len(h.infos)==tick and not h.infos[-1].occlusions and h.infos[-1].speed_limit==0.
        h.step(5);h.spin(lambda:len(h.infos)==5)
        c=h.infos[-1].occlusions[0]
        assert abs(c.s_start-47.)<=1 and abs(c.s_end-53.)<=1 and abs(c.lateral_gap-1.)<=1
        assert h.requests[-1].reason.startswith('lidar:')
    exercise('sensor_TF_to_map_five_frames_candidate_matches_fixture_map',LidarHarness,stationary)
    def moving(h):
        for tick in range(1,7):h.step(tick,dx=tick*.15)
        assert len(h.infos)==6 and all(not m.occlusions and m.speed_limit==0. for m in h.infos)
    exercise('moving_cluster_never_published_as_stationary',LidarHarness,moving)
    def missing_cloud(h):
        for tick in range(1,7):h.step(tick,cloud=False)
        assert len(h.infos)==6 and all(not m.occlusions and m.speed_limit==0. for m in h.infos)
        assert all(m.speed==0. for m in h.requests)
    exercise('missing_LiDAR_does_not_fall_back_to_map',LidarHarness,missing_cloud)
    def malformed(h):
        h.step(1,bad=True);assert len(h.infos)==1 and h.infos[0].speed_limit==0.
        assert any('INVALID_POINTCLOUD_LAYOUT' in v.value for m in h.statuses for s in m.status for v in s.values)
    exercise('invalid_sensor_layout_is_unknown',LidarHarness,malformed)
    def wrong_stamp(h):
        h.step(1,wrong_stamp=True);assert len(h.infos)==1 and not h.infos[0].occlusions and h.infos[0].speed_limit==0.
    exercise('wrong_sensor_stamp_does_not_match_ego',LidarHarness,wrong_stamp)
    def no_tf(h):
        for tick in range(1,7):h.step(tick)
        assert len(h.infos)==6 and all(not m.occlusions and m.speed_limit==0. for m in h.infos)
    exercise('no_TF_means_no_sensor_candidate',lambda:LidarHarness(tf=False),no_tf)
    exercise('no_route_means_no_sensor_candidate',lambda:LidarHarness(route=False),no_tf)
    def gap(h):
        h.step(1);h.step(2);h.step(4);h.step(5);h.step(6);h.step(7)
        assert all(not m.occlusions for m in h.infos)
        h.step(8);h.spin(lambda:bool(h.infos[-1].occlusions));assert h.infos[-1].tick==8
    exercise('missing_tick_restarts_stationarity_evidence',LidarHarness,gap)
    def connected(h):
        for tick in range(1,8):
            target=h.step(tick);assert not target.emergency
            current=[m for m in h.infos if m.tick==tick]
            assert len(current)==1
            if tick<5:assert target.speed==0. and current[0].speed_limit==0.
            else:assert current[0].occlusions and 0.<=target.speed<=8.
        assert h.supervisor.startup_phase=='RUNNING'
        target=h.step(8,route_s=51.,speed=1.)
        assert target.speed==1. and not target.emergency and not h.supervisor.state.latched
        target=h.step(9,[P.R.person(x=54.,y=0.)],route_s=51.,speed=1.)
        assert target.speed==0. and target.emergency and not h.supervisor.state.latched
    exercise('LiDAR_zone_Risk_Health_Supervisor_startup_creep_and_child_stop',SensorRiskHarness,connected)
    assert all(sha(ROOT/name)==digest for name,digest in watched.items())
    assert all(sha(providers[name])==digest for name,digest in provider_hashes.items())
    return dict(status='passed',case_count=len(cases),cases=cases,synthetic_inputs=True,
                source_sha256=watched,integration_provider_sha256=provider_hashes,
                CARLA_started=False,actual_scene_map_lidar_one_metre_match_verified=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/occlusion_trials')
    args=p.parse_args();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='occlusion_trials_',dir=args.output_root))
    try:result=run();code=0
    except Exception as error:result=dict(status='error',error=str(error),traceback=traceback.format_exc());code=1
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    (out/'index.html').write_text('<meta charset="utf-8"><h1>Occlusion opt-in trials</h1><pre>'+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+
          ('OCCLUSION_TRIAL_CHECK_PASS' if code==0 else 'OCCLUSION_TRIAL_CHECK_FAIL'),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
