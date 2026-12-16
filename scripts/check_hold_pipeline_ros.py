#!/usr/bin/env python3
"""Same synthetic sensor tick through real Fusion, Risk, Health, Zone, Supervisor."""
import argparse,json
import array,struct
from copy import deepcopy
from pathlib import Path
from rclpy.qos import QoSProfile,ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster
from sensor_msgs.msg import Image,CameraInfo,PointCloud2
from pp_msgs.msg import Detection2DArray
from pp_planning.supervisor_response_grace import ResponseGraceSupervisor
import check_presentation_ros as P


def run(partial=False, rule=False, failure="disagreement", continuation=False, restart=False):
    if failure != "disagreement" and not partial:raise ValueError("PARTIAL_REQUIRED")
    P.Health.Supervisor=ResponseGraceSupervisor
    from rclpy.parameter import Parameter
    if rule or continuation:
        from pp_integration.rule_risk import make_class
        base=make_class(P.PresentationRisk) if rule else P.PresentationRisk
        def factory(**kwargs):
            return base(parameter_overrides=[Parameter('zone_config',value=str(P.ROOT/'src/pp_bringup/config/zone_manager.yaml')),
                Parameter('right_lanes',value=1),Parameter('left_lanes',value=0),
                Parameter('lidar_continuation_enabled',value=continuation)],**kwargs)
        P.R.RiskEvaluator=factory
    if partial:
        from pp_tracking.partial_fusion import PartialObservationFusion
        fusion_class=PartialObservationFusion
    else:
        fusion_class=P.PresentationFusion
    h=P.RiskHarness();fusion=None
    try:
        # Fixture startup uses synthetic ObjectArrays before Fusion exists.
        h.risk.lidar_continuation_enabled=False
        h.ready()
        fusion_kwargs=dict(parameter_overrides=[Parameter('lidar_continuation_enabled',value=continuation)] if partial else [],cli_args=['--ros-args','--params-file',str(P.ROOT/'src/pp_bringup/config/fusion_tracker.yaml')],ground_provider=lambda ego:P.F.Plane((0.,0.,1.),0.),feet_provider=lambda e,d:None,scope='synthetic_pipeline')
        fusion=fusion_class(**fusion_kwargs)
        h.executor.add_node(fusion)
        f=P.FusionHarness.__new__(P.FusionHarness)
        f.node,f.probe,f.executor=fusion,h.probe,h.executor
        f.tf=StaticTransformBroadcaster(h.probe);f.publish_tf()
        h.spin(lambda:fusion.buffer.can_transform('camera_front_optical','lidar_top',P.F.rclpy.time.Time()))
        q=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT)
        pubs={name:h.probe.create_publisher(kind,topic,q if name!='detections' else 20) for name,kind,topic in (
            ('image',Image,'/ego/camera/front/image_raw'),('info',CameraInfo,'/ego/camera/front/camera_info'),
            ('points',PointCloud2,'/ego/lidar/points'),('detections',Detection2DArray,'/perception/detections'))}
        h.spin(lambda:all(pub.get_subscription_count()>0 for pub in pubs.values()))
        def sensors(ego,**kwargs):
            packet=f.packet(ego.tick)
            packet['detections'].detections[1].y_max=240.+750./51.
            if failure == 'overlap':
                packet['detections'].detections[1]=deepcopy(packet['detections'].detections[0])
            elif failure != 'disagreement':
                box=packet['detections'].detections[1]
                box.x_min=0. if failure=='truncated' else 50.
                box.x_max=100.;box.y_min=245.;box.y_max=315.
                points=[(x,0.,1.) for x in (9.9,10.,10.1)]
                points.extend((x,5.,1.) for x in ((9.9,10.,10.1) if failure=='truncated' else (9.9,10.2,10.6)))
                packet['points'].width=len(points);packet['points'].row_step=len(points)*16
                packet['points'].data=array.array('B',b''.join(struct.pack('<ffff',*p,0.) for p in points))
            for name,pub in pubs.items():
                packet[name].header.stamp=deepcopy(ego.header.stamp);pub.publish(packet[name])
        h.sensors=sensors
        h.risk.lidar_continuation_enabled=continuation
        # Verify input callbacks can finish complete frames without a timer poll.
        h.risk.timer.cancel()
        for timer in fusion.timers:timer.cancel()
        rows=[]
        for tick in range(5,21):
            ego=h.send(tick,people=None)
            target=h.target(tick);h.flush(.01)
            req=[r for r in h.requests if r.tick==tick][-1]
            prefix='FUSION_OBJECT_CONSTRAINT:' if partial and failure!='overlap' else 'FUSION_OBSERVATION_HOLD:'
            assert req.header==ego.header and req.reason.startswith(prefix)
            assert target.speed==0. and not h.supervisor.state.latched
            if failure == 'overlap':
                assert 'OVERLAPPING_BOXES' in req.reason
                assert req.speed==0.
            elif failure != 'disagreement':
                expected='TRUNCATED_BOX' if failure=='truncated' else 'DEPTH_SPREAD_TOO_LARGE'
                assert expected in req.reason
                assert fusion.core.partial_info['withheld_only_box_indices']==[1]
                assert not fusion.core.output_ready
                assert len(fusion.core.output_tracks)==1
                assert fusion.core.anchors[1]['position_tick']==tick
                if tick>=6:
                    # The other current person reaches Risk despite the unresolved box.
                    assert 1 in h.risk.core.pedestrians.held
            rows.append(dict(tick=tick,stamp_ns=ego.header.stamp.sec*10**9+ego.header.stamp.nanosec,reason=req.reason))
        restart_rows=[]
        if restart:
            assert partial and continuation
            assert h.risk.core.pedestrians.held
            prior=set(h.risk.core.pedestrians.held)
            previous_stream=h.risk.lidar_continuation_stream
            h.executor.remove_node(fusion);fusion.destroy_node()
            fusion=fusion_class(**fusion_kwargs);h.executor.add_node(fusion);f.node=fusion
            h.spin(lambda:all(pub.get_subscription_count()>0 for pub in pubs.values()))
            h.spin(lambda:fusion.buffer.can_transform('camera_front_optical','lidar_top',P.F.rclpy.time.Time()))
            for tick in range(21,33):
                h.send(tick,people=None);target=h.target(tick);h.flush(.01)
                assert target.speed==0.
                assert prior<=set(h.risk.core.pedestrians.held)
                restart_rows.append(dict(tick=tick,target_speed=target.speed,mode=h.supervisor.state.mode))
            assert h.risk.lidar_continuation_stream_fault
            assert h.risk.lidar_continuation_stream==previous_stream
            assert h.supervisor.state.latched
        return dict(status='passed',same_tick_pipeline=rows,restart_reused_numeric_id=restart_rows,partial_fusion=partial,rule_wrapper=rule,
            failure=failure,continuation_enabled=continuation,timers_disabled=True,synthetic_sensors=True,raw_replay=False,CARLA_run=False)
    finally:
        if fusion is not None:h.executor.remove_node(fusion);fusion.destroy_node()
        h.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--partial',action='store_true');p.add_argument('--rule',action='store_true');p.add_argument('--failure',choices=['disagreement','spread','truncated','overlap'],default='disagreement');p.add_argument('--continuation',action='store_true');p.add_argument('--restart',action='store_true');a=p.parse_args()
    r=run(a.partial,a.rule,a.failure,a.continuation,a.restart);a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(r,indent=2)+'\n')
