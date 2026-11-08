"""Opt-in Risk adapter: normalize only tiny negative speed in an EgoState copy."""
from copy import deepcopy
import math
import json
import rclpy
from std_msgs.msg import String
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import QoSProfile,ReliabilityPolicy
from .risk_node import RiskEvaluator
from .risk_ros_adapter import stamp_ns


def normalize_speed(value,tolerance=.05):
    if type(tolerance) not in (int,float) or not math.isfinite(tolerance) or not 0<=tolerance<=.05:raise ValueError('INVALID_SPEED_TOLERANCE')
    return 0. if type(value) in (int,float) and math.isfinite(value) and -tolerance<=value<0 else value


class SpeedToleranceRisk(RiskEvaluator):
    def __init__(self,**kwargs):
        super().__init__(**kwargs);self.declare_parameter('ego_speed_negative_tolerance',.05)
        self.speed_tolerance=self.get_parameter('ego_speed_negative_tolerance').value;normalize_speed(0.,self.speed_tolerance)
        self.speed_normalizations=0;self.last_speed_observation=None
        self.speed_pub=self.create_publisher(String,'/planning/ego_speed_normalization',QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE))
        self.add_on_set_parameters_callback(lambda values:SetParametersResult(successful=not any(p.name=='ego_speed_negative_tolerance' for p in values),reason='Restart to change speed tolerance'))

    def on_ego(self,msg):
        if (msg.tick,stamp_ns(msg))==self.last_key:return
        value=normalize_speed(msg.speed,self.speed_tolerance);clamped=value!=msg.speed and math.isfinite(msg.speed)
        self.last_speed_observation=dict(tick=msg.tick,raw_speed=msg.speed,used_speed=value,normalized=clamped)
        if clamped:
            self.speed_normalizations+=1;copied=deepcopy(msg);copied.speed=value
            self.speed_pub.publish(String(data=json.dumps(dict(reason='EGO_SPEED_NORMALIZED',**self.last_speed_observation),allow_nan=False)));msg=copied
        super().on_ego(msg)


def main(args=None):
    rclpy.init(args=args);node=None
    try:node=SpeedToleranceRisk();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
