"""Bounded ZoneInfo publication; sensor calculation never blocks the ROS executor."""
from concurrent.futures import ThreadPoolExecutor
from pp_tracking.pipeline_timing import measure
import hashlib
import json
import math
import sys
import time
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from rclpy.serialization import serialize_message
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from pp_msgs.msg import ZoneInfo, Occlusion, SpeedRequest
from tf2_ros import Buffer, TransformListener
from pp_tracking.fusion_ros_adapter import transform, xyz_array
from .zone_node import ZoneManager
from .lidar_visibility import RayClearance
from .zone_info_node import route_points
from .zone_core import Zone, evaluate_zone
from .lidar_occluder_core import LidarOccluders, project_points, exclude_ego_body, PROJECTION_BACKEND


class LidarZoneInfoManager(ZoneManager):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        defaults=dict(occluder_source='lidar',lane_width=3.5,left_lanes=1,right_lanes=0,
            ego_half_width=1.,occlusion_margin=0.,occlusion_rear_buffer=3.,
            lidar_sparse_recovery=False,lidar_adjacent_lane_band=True,lidar_publish_budget_ms=25.,positive_clearance=False,ego_lateral_offset=0.,python_switch_interval_ms=1.)
        for name,value in defaults.items():self.declare_parameter(name,value)
        p=lambda name:self.get_parameter(name).value
        if p('occluder_source')!='lidar' or p('occlusion_margin')!=0.:
            raise ValueError('LiDAR trial requires lidar source and zero margin')
        switch=p('python_switch_interval_ms')
        if not math.isfinite(switch) or not .1<=switch<=5.:raise ValueError('INVALID_PYTHON_SWITCH_INTERVAL')
        self.original_switch_interval=sys.getswitchinterval()
        sys.setswitchinterval(switch/1000.)
        self.budget=p('lidar_publish_budget_ms')/1000.
        if not math.isfinite(self.budget) or not 0<self.budget<=.05 or self.budget>=self.timeout:
            raise ValueError('LiDAR publish budget must be <=50ms and below reply timeout')
        self.geometry=dict(ego_lateral_offset=p('ego_lateral_offset'),lane_width=p('lane_width'),left_lanes=p('left_lanes'),right_lanes=p('right_lanes'),
            ego_half_width=p('ego_half_width'),rear_buffer=p('occlusion_rear_buffer'),recovery=p('lidar_sparse_recovery'),
            adjacent_lane_band=p('lidar_adjacent_lane_band'))
        self.detector=LidarOccluders(**self.geometry)
        self.detector.clearance=RayClearance()
        self.positive_clearance=bool(p('positive_clearance'))
        self.worker=ThreadPoolExecutor(max_workers=1,thread_name_prefix='lidar_calculation')
        self.future=None;self.job=None;self.completed=None;self.generation=0
        self.confirmed=();self.confirmed_tick=None;self.frame_context=None;self.frame_reports={}
        self.route_msg=None;self.route_digest=None;self.route=None;self.route_length=None;self.clouds={};self.processed=None
        reliable=QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE)
        latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.destroy_publisher(self.pub)
        self.pub=self.create_publisher(SpeedRequest,'/planning/speed_requests',reliable)
        self.info_pub=self.create_publisher(ZoneInfo,'/planning/zone_info',reliable)
        self.status_pub=self.create_publisher(DiagnosticArray,'/planning/occluder_status',reliable)
        self.create_subscription(Path,'/map/route',self.on_route,latched)
        self.create_subscription(PointCloud2,'/ego/lidar/points',self.on_points,
            QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.buffer=Buffer(node=self);self.listener=TransformListener(self.buffer,self,spin_thread=False)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.timer=self.create_timer(.002,self.emit,clock=self.steady)
        self.add_on_set_parameters_callback(lambda values:SetParametersResult(
            successful=not any(p.name in defaults for p in values),reason='Restart to change LiDAR geometry/budget'))

    def reset_calculation(self):
        # An old worker owns its detector. Never reset it from the executor thread.
        self.generation+=1;self.detector=LidarOccluders(**self.geometry);self.detector.clearance=RayClearance()
        self.confirmed=();self.confirmed_tick=None;self.completed=None;self.frame_context=None;self.processed=None

    def on_map(self,msg):
        self.frame_context=None
        super().on_map(msg)

    def on_route(self,msg):
        digest=hashlib.sha256(serialize_message(msg)).hexdigest()
        if digest!=self.route_digest:
            self.reset_calculation();self.route_digest=digest
            self.route=route_points(msg)
            self.route_length=float(np.linalg.norm(np.diff(np.asarray(self.route),axis=0),axis=1).sum())
        self.route_msg=msg;self.emit()

    def on_points(self,msg):
        self.clouds.setdefault(self.stamp_ns(msg),msg)
        while len(self.clouds)>8:del self.clouds[min(self.clouds)]
        self.emit()

    def on_ego(self,msg):
        key=msg.tick,self.stamp_ns(msg)
        if key==self.key:return
        rewind=self.key and (key[0]<=self.key[0] or key[1]<=self.key[1])
        if self.ego is not None and self.sent!=self.key and not rewind:
            self.emit(force=True)  # Finish the previous tick once, before advancing.
        if rewind:self.reset_calculation();self.clouds.clear()
        self.frame_context=None
        super().on_ego(msg)

    def report(self,reason,*,ego=None,**values):
        ego=self.ego if ego is None else ego
        if ego is None:return
        state=DiagnosticStatus(name='lidar_occluders',message=reason,
            level=DiagnosticStatus.OK if reason=='PUBLISHED' else DiagnosticStatus.WARN,
            values=[KeyValue(key=k,value=str(v)) for k,v in dict(tick=ego.tick,source='lidar',
                ground_model='FLAT_BASE_PLANE',projection_backend=PROJECTION_BACKEND,**values).items()])
        self.status_pub.publish(DiagnosticArray(header=ego.header,status=[state]))

    def reject(self,reason):
        changed=getattr(self,'last_reason',None)!=reason
        super().reject(reason)
        if changed and hasattr(self,'status_pub'):self.report(reason)

    @staticmethod
    @measure('zone.worker')
    def calculate(detector,ego,cloud,route,lidar_to_base,base_to_map,positive_clearance=False):
        started=time.perf_counter();cpu_started=time.thread_time()
        def measured(result,error):
            elapsed=(time.perf_counter()-started)*1000.
            cpu=(time.thread_time()-cpu_started)*1000.
            return dict(result=result,error=error,processing_ms=elapsed,thread_cpu_ms=cpu,
                        wall_minus_thread_cpu_ms=max(0.,elapsed-cpu))
        try:
            points=xyz_array(cloud,100000)
            if not len(points):raise ValueError('EMPTY_LIDAR_UNUSABLE')
            points=np.einsum('ij,kj->ik',points,np.asarray(lidar_to_base.rotation))+lidar_to_base.translation
            if not np.isfinite(points).all(axis=1).any():raise ValueError('NO_FINITE_LIDAR_POINTS')
            ray_points=points if positive_clearance else None
            points,removed=exclude_ego_body(points)
            # Coarse sensor-front ROI before route projection; the core then
            # applies the exact route 0–60 m, road band and world-height ROI.
            points=points[np.isfinite(points).all(axis=1)&(points[:,0]>=0.)&(points[:,0]<=60.)]
            filtered_empty=not len(points)
            points=np.einsum('ij,kj->ik',points,np.asarray(base_to_map.rotation))+base_to_map.translation
            result=detector.update(int(ego.tick),ZoneManager.stamp_ns(ego),route,points,
                ego.route_s,ego.pose.position.z,filtered_empty=filtered_empty)
            result['ego_points_removed']=removed
            result['cleared_ids']=[];result['clearance_evidence']={}
            if positive_clearance:
                if result['ready'] and result['candidates']:
                    world=np.einsum('ij,kj->ik',ray_points,np.asarray(base_to_map.rotation))+base_to_map.translation
                    ray_origin=np.asarray(base_to_map.rotation)@np.asarray(lidar_to_base.translation)+base_to_map.translation
                    identities,evidence=detector.clearance.step(int(ego.tick),ZoneManager.stamp_ns(ego),route,
                        result['candidates'],world,ray_origin,ego.route_s,ego.pose.position.z,detector.half_width,detector.ego_lateral_offset)
                    result['cleared_ids']=sorted(identities);result['clearance_evidence']=evidence
                else:detector.clearance.reset()
            return measured(result,None)
        except Exception as error:
            return measured(None,type(error).__name__+':'+str(error))

    def harvest(self):
        if self.future is None or not self.future.done():return
        value=self.future.result();job=self.job
        self.future=None;self.job=None
        if job['generation']!=self.generation:return
        self.completed=(job['key'],value)
        result=value['result']
        if result is not None and result['candidates']:
            self.confirmed=tuple(result['candidates']);self.confirmed_tick=job['key'][0]
        # Late empty results cannot clear a confirmed snapshot for a newer tick.
        previous=self.frame_reports.get(job['key'])
        if previous is not None:
            values=dict(previous,processing_ms=value['processing_ms'],thread_cpu_ms=value.get('thread_cpu_ms'),
                        wall_minus_thread_cpu_ms=value.get('wall_minus_thread_cpu_ms'),calculation_error=value['error'],
                        event='COMPUTE_COMPLETED',compute_finished_after_publish=True)
            self.report('PUBLISHED',ego=job['ego'],**values)

    def frame_limits(self):
        if self.frame_context is not None:return self.frame_context
        ego=self.ego
        if self.map_msg is None or self.route_msg is None:raise ValueError('MAP_OR_ROUTE_NOT_RECEIVED')
        if any(m.header.frame_id!='map' or not self.valid_stamp(m) or self.stamp_ns(m)>self.stamp_ns(ego)
               for m in (ego,self.map_msg,self.route_msg)):raise ValueError('INVALID_FRAME_OR_STAMP')
        now=self.get_clock().now().nanoseconds
        if self.stamp_ns(ego)<=0 or now<self.stamp_ns(ego):raise ValueError('CLOCK_NOT_READY')
        if now-self.stamp_ns(ego)>300_000_000:raise ValueError('EGO_STAMP_DELAY')
        along,_=project_points(self.route,[[ego.pose.position.x,ego.pose.position.y,ego.pose.position.z]])
        if not math.isfinite(ego.route_s) or abs(along[0]-ego.route_s)>.5:raise ValueError('EGO_ROUTE_MISMATCH')
        limits=evaluate_zone(ego.route_s,tuple(Zone(z.type,z.s_start,z.s_end,z.speed_limit) for z in self.map_msg.zones),**self.policy)
        if not limits.valid:raise ValueError(limits.reason)
        self.frame_context=limits
        return limits

    def publish_frame(self,limits,result,mode,error,processing_ms=None,thread_cpu_ms=None):
        if self.sent==self.key:return
        ego=self.ego
        fresh=result is not None
        if fresh:
            candidates=(*result['candidates'],*result['provisional_candidates'])
            confirmed=set(result['candidates'])
            unknown=not result['ready'] and not candidates
            if result['ready']:
                self.confirmed=tuple(result['candidates']);self.confirmed_tick=int(ego.tick)
        else:
            candidates=self.confirmed;confirmed=set(candidates);unknown=not candidates
        # ZoneInfo has no uncertainty flag. Unknown startup/context explicitly
        # carries a zero limit and known stop, without inventing/clearing a box.
        info=ZoneInfo(header=ego.header,tick=ego.tick,zone_type=limits.zone_type if limits else 0,
            speed_limit=0. if unknown or limits is None else float(limits.speed_limit),
            next_speed_limit=0. if unknown or limits is None else float(limits.next_speed_limit),
            dist_to_next_zone=float(limits.dist_to_next_zone) if limits and limits.dist_to_next_zone is not None else math.inf)
        for c in candidates:
            info.occlusions.append(Occlusion(obstacle_id=c.obstacle_id,s_start=c.s_start,s_end=c.s_end,
                                            lateral_gap=c.lateral_gap,cleared=bool(self.positive_clearance and fresh and c.obstacle_id in result.get('cleared_ids',[]))))
        blocked=any(c.lateral_gap==0 for c in candidates)
        stop=unknown or limits is None or blocked
        request=SpeedRequest(header=ego.header,tick=ego.tick,source='zone',
            speed=0. if stop else float(limits.requested_speed),emergency=False,
            reason='LIDAR_UNKNOWN_STOP' if unknown or limits is None else 'LIDAR_CORRIDOR_BLOCKED' if blocked else 'lidar:'+limits.reason)
        self.info_pub.publish(info);self.pub.publish(request);self.sent=self.key
        values=dict(candidates=json.dumps([dict(id=c.obstacle_id,s_start=c.s_start,s_end=c.s_end,
            lateral_gap=c.lateral_gap,stationary_confirmed=c in confirmed,cleared=bool(self.positive_clearance and fresh and c.obstacle_id in result.get('cleared_ids',[]))) for c in candidates]),
            positive_clearance_enabled=self.positive_clearance,
            candidate_diagnostics=json.dumps({k:result.get(k) for k in
                ('rejection_counts','rejection_examples','finite_points','height_points',
                 'support_cells','lane_band_left_m','lane_band_right_m','adjacent_right_band_center_m')}) if fresh else '{}',
            clearance_evidence=json.dumps(result.get('clearance_evidence',{})) if fresh else '{}',
            filtered_points=result['filtered_points'] if fresh else 0,roi_points=result['roi_points'] if fresh else 0,
            pending=result['pending_count'] if fresh else 0,sparse_recovery=self.detector.recovery,
            assumed_minimum_length=6. if self.detector.recovery else 0.,
            ego_points_removed=result['ego_points_removed'] if fresh else None,ego_mask_frame='base_link',
            ego_mask_x='[-2.6,2.6]',ego_mask_abs_y=1.2,voxel_size_m=.5,
            zone_source=mode,reused_confirmed=not fresh and bool(candidates),confirmed_source_tick=self.confirmed_tick,
            confirmed_age_ticks=int(ego.tick)-self.confirmed_tick if self.confirmed_tick is not None else None,
            ego_route_s=float(ego.route_s),route_length_m=self.route_length,
            distance_to_route_end_m=self.route_length-float(ego.route_s) if self.route_length is not None else None,
            zone_request_reason=request.reason,
            unknown_stop=unknown or limits is None,processing_ms=processing_ms,thread_cpu_ms=thread_cpu_ms,
            wall_minus_thread_cpu_ms=max(0.,processing_ms-thread_cpu_ms) if processing_ms is not None and thread_cpu_ms is not None else None,
            publish_latency_ms=(time.monotonic()-self.received)*1000.,calculation_error=error,event='ZONE_PUBLISHED',
            compute_finished_after_publish=False)
        self.frame_reports[self.key]=values
        while len(self.frame_reports)>32:del self.frame_reports[next(iter(self.frame_reports))]
        self.report('PUBLISHED',**values)

    def emit(self,force=False):
        if not hasattr(self,'worker'):return
        self.harvest()
        if self.ego is None:return
        published=self.sent==self.key
        limits=None;error=None
        try:limits=self.frame_limits()
        except Exception as e:error=type(e).__name__+':'+str(e)
        if self.completed is not None and self.completed[0]==self.key:
            value=self.completed[1]
            if value['result'] is not None and limits is not None and not published:
                self.publish_frame(limits,value['result'],'CURRENT_CALCULATION',None,value['processing_ms'],value.get('thread_cpu_ms'));return
            error=value['error'] or error
        if self.future is None and limits is not None and self.processed!=self.key:
            try:
                ego=self.ego;cloud=self.clouds.get(self.stamp_ns(ego))
                if cloud is None:raise ValueError('LIDAR_NOT_CURRENT')
                if cloud.header.frame_id!='lidar_top' or not self.valid_stamp(cloud):raise ValueError('INVALID_LIDAR_HEADER')
                raw=self.buffer.lookup_transform('base_link','lidar_top',Time.from_msg(ego.header.stamp)).transform
                a=transform('lidar_top','base_link',raw.translation,raw.rotation)
                b=transform('base_link','map',ego.pose.position,ego.pose.orientation)
                self.job=dict(key=self.key,ego=ego,generation=self.generation)
                self.future=self.worker.submit(self.calculate,self.detector,ego,cloud,self.route,a,b,self.positive_clearance)
                self.processed=self.key
            except Exception as e:error=type(e).__name__+':'+str(e)
        if not published and (force or time.monotonic()-self.received>=self.budget):
            self.publish_frame(limits,None,'PREVIOUS_CONFIRMED' if self.confirmed else 'UNKNOWN_STOP',error)

    def destroy_node(self):
        self.worker.shutdown(wait=True,cancel_futures=True)
        sys.setswitchinterval(self.original_switch_interval)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args);node=None
    try:node=LidarZoneInfoManager();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
