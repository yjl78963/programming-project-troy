"""Explicit recovery trial; standard Object wire schema and protected parent stay intact."""
from copy import deepcopy
import json
import math
import rclpy
from diagnostic_msgs.msg import KeyValue
from rcl_interfaces.msg import SetParametersResult
from pp_msgs.msg import Object,ObjectArray
from pp_integration.context import flat_ground
from .fusion_ros_adapter import stamp_ns
from .presentation_fusion import PresentationFusion
from .partial_position_core import PartialPositionFusion
from .uncertainty_contract import load_contract
from .lidar_continuation import Policy as ContinuationPolicy


class PartialStatus:
    def __init__(self,pub,node):self.pub,self.node=pub,node
    def __getattr__(self,name):return getattr(self.pub,name)
    def publish(self,msg):
        core=self.node.core
        for item in msg.status:
            tick=next((int(v.value) for v in item.values if v.key=='tick'),None)
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if core.partial_key==(tick,stamp) and core.partial_info:
                item.values.extend(KeyValue(key=k,value=json.dumps(v,allow_nan=False)) for k,v in core.partial_info.items())
                item.values.append(KeyValue(key='object_publish_allowed',value=str(core.output_ready)))
        self.pub.publish(msg)


class PartialObservationFusion(PresentationFusion):
    def __init__(self,**kwargs):
        super().__init__(**kwargs);original=self.core
        self.declare_parameter('uncertainty_bounds_contract','')
        self.declare_parameter('lidar_continuation_enabled',False)
        self.declare_parameter('lidar_continuation_body_radius',.3)
        self.declare_parameter('lidar_continuation_ground_error',.05)
        self.declare_parameter('lidar_continuation_ground_points',10)
        self.core=PartialPositionFusion(original.distance_policy,original.position_policy,original.tracker.policy,
            bounds_contract=load_contract(self.get_parameter('uncertainty_bounds_contract').value),
            continuation_policy=ContinuationPolicy(*(self.get_parameter('lidar_continuation_'+n).value
                for n in ('enabled','body_radius','ground_error','ground_points'))))
        self.add_on_set_parameters_callback(lambda values:SetParametersResult(
            successful=not any(p.name=='uncertainty_bounds_contract' or p.name.startswith('lidar_continuation_') for p in values),
            reason='Restart fusion_tracker to change metric-bound evidence'))
        self.status_pub=PartialStatus(self.status_pub,self)

    def finish(self,ego,reason,output=None,*,preserve=False,observation_hold=False):
        core=self.core
        if reason.startswith(('UNLOCALIZED_DETECTIONS_WITHHELD','UNLOCALIZED_DETECTION_GAP_WITHHELD')):
            # Keep valid measurements used to update the tracker; don't poison it with
            # a second, conflicting update(None) for this same frame.
            return super().finish(ego,reason,None,preserve=True,observation_hold=True)
        if (core.output_ready and core.partial_key==(ego.tick,stamp_ns(ego))
                and reason in ('PUBLISHED','EMPTY_DETECTIONS','VELOCITY_UNCONFIRMED')):
            output=ObjectArray(header=deepcopy(ego.header),tick=ego.tick)
            info=core.partial_info;held=set(info['position_unconfirmed_ids'])
            continued={t['track_id'] for t in info['lidar_continuation']['tracks']}
            unknown=set(info['velocity_unconfirmed_ids'])|held
            for track in core.output_tracks:
                obj=Object(track_id=track.track_id,class_name=track.class_name,confidence=float(track.confidence),
                           age=track.age,num_points=track.num_points)
                if track.track_id in unknown|continued:
                    # Legacy Object has no velocity_unknown field.
                    obj.confidence=0.;obj.num_points=0
                velocity=track.velocity if track.velocity is not None else (0.,0.,0.)
                for axis,p,v in zip(('x','y','z'),track.position,velocity):
                    setattr(obj.position,axis,float(p));setattr(obj.velocity,axis,float(v))
                distance=math.dist(track.position,(ego.pose.position.x,ego.pose.position.y,ego.pose.position.z))
                if not math.isfinite(distance) or distance>3.4028234e38:
                    return super().finish(ego,'INVALID_OBJECT_DISTANCE')
                obj.distance=float(distance)
                if hasattr(obj,'position_unconfirmed'):obj.position_unconfirmed=track.track_id in held
                if hasattr(obj,'velocity_unknown'):obj.velocity_unknown=track.track_id in unknown
                output.objects.append(obj)
            if info['partial_issues'] or unknown:reason='PUBLISHED_PARTIAL_OBJECTS'
            elif not core.output_tracks:reason='EMPTY_DETECTIONS' if info['empty_detection_frame'] else 'UNLOCALIZED_BOXES_EXCLUDED'
            else:reason='PUBLISHED'
        return super().finish(ego,reason,output,preserve=preserve,observation_hold=observation_hold)


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=PartialObservationFusion(ground_provider=flat_ground(0.),feet_provider=lambda e,d:None,
            scope='presentation_partial_position_trial');rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
