"""Optional bounded-turn/attitude adapter; standard schema, hold and input guards."""
import math
import rclpy
from rcl_interfaces.msg import SetParametersResult
from diagnostic_msgs.msg import KeyValue
from .partial_aeb_trial import PartialObservationAeb
from .swept_aeb_core import SweptPerson,evaluate_swept

class SweptAeb(PartialObservationAeb):
    def __init__(self,**kwargs):
        super().__init__(**kwargs)
        self.declare_parameter('path_model','swept')
        self.declare_parameter('swept_max_yaw_rate',.5)
        self.declare_parameter('swept_max_tilt',.15)
        if self.get_parameter('path_model').value!='swept':raise ValueError('INVALID_PATH_MODEL')
        if not .05<=self.get_parameter('swept_max_yaw_rate').value<=.5 or not .05<=self.get_parameter('swept_max_tilt').value<=.15:raise ValueError('INVALID_SWEPT_BOUNDS')
        self.curve_info={}
        self.add_on_set_parameters_callback(lambda values:SetParametersResult(
            successful=not any(v.name in ('path_model','swept_max_yaw_rate','swept_max_tilt') for v in values),
            reason='Restart to change swept model bounds'))

    def evaluate_people(self,ego,objects,zone):
        q=ego.pose.orientation
        values=(q.x,q.y,q.z,q.w,ego.speed,ego.yaw_rate,ego.pose.position.x,ego.pose.position.y,ego.pose.position.z)
        if not all(math.isfinite(v) for v in values) or ego.speed<0:raise ValueError('INVALID_EGO_POSE_OR_SPEED')
        norm=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if abs(norm-1.)>1e-3:raise ValueError('INVALID_EGO_QUATERNION')
        x,y,z,w=(v/norm for v in (q.x,q.y,q.z,q.w))
        roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))
        pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
        if abs(ego.yaw_rate)<=self.p['max_yaw_rate'] and max(abs(roll),abs(pitch))<=self.p['max_tilt']:
            self.curve_info={'path_model_used':'legacy_straight'}
            return super().evaluate_people(ego,objects,zone)
        if abs(ego.yaw_rate)>self.get_parameter('swept_max_yaw_rate').value or max(abs(roll),abs(pitch))>self.get_parameter('swept_max_tilt').value:
            raise ValueError('SWEPT_MODEL_BOUND_EXCEEDED')
        if len(objects.objects)>64:raise ValueError('TOO_MANY_OBJECTS')
        forward=(1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y))
        left=(2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x))
        dot=lambda a,b:sum(u*v for u,v in zip(a,b))
        people=[]
        for obj in objects.objects:
            if obj.class_name!='person':
                if obj.class_name not in ('car','bus','truck','bicycle','motorcycle','sports ball'):raise ValueError('UNKNOWN_OBJECT_CLASS')
                continue
            p=(obj.position.x-ego.pose.position.x,obj.position.y-ego.pose.position.y,obj.position.z-ego.pose.position.z)
            v=(obj.velocity.x,obj.velocity.y,obj.velocity.z)
            reliable=(all(math.isfinite(k) for k in (*p,*v,obj.distance,obj.confidence))
                and obj.distance>=0 and self.p['min_confidence']<=obj.confidence<=1 and obj.num_points>=self.p['min_points']
                and obj.age>=self.p['min_age'] and abs(p[2])<=self.p['max_height_difference']
                and not getattr(obj,'velocity_unknown',False))
            people.append(SweptPerson(obj.track_id,dot(p,forward),dot(p,left),dot(v,forward),dot(v,left),reliable))
        self.curve_info=dict(path_model_used='bounded_swept',swept_yaw_rate=ego.yaw_rate,
            swept_roll=roll,swept_pitch=pitch,swept_step_s=.025,swept_TTC_scope='lower_bound_on_expanded_swept_collision')
        return evaluate_swept(ego.speed,ego.yaw_rate,people,zone.speed_limit,self.policy)

    def status(self,ego,reason,result=None):
        self.brake_info.update(self.curve_info)
        super().status(ego,reason,result)

def main(args=None):
    rclpy.init(args=args);node=None
    try:node=SweptAeb();rclpy.spin(node)
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
