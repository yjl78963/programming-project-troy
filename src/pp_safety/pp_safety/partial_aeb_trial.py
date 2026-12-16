"""Explicit partial-object trial: uncertain objects give a known stop, never free speed."""
from dataclasses import replace
import math
import rclpy
from diagnostic_msgs.msg import KeyValue
from pp_msgs.msg import SpeedRequest
from .aeb_core import Result
from .aeb_brake_hold import BrakeHold
from .aeb_speed_trial import SpeedToleranceAeb


class StagedRequests:
    """Base AEB publishes before status(); defer so an unsafe free request cannot escape."""
    def __init__(self,pub):self.pub=pub;self.pending={}
    def __getattr__(self,name):return getattr(self.pub,name)
    def publish(self,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        self.pending[(msg.tick,stamp)]=msg
        while len(self.pending)>64:del self.pending[next(iter(self.pending))]


class HoldStatus:
    def __init__(self,pub,node):self.pub,self.node=pub,node
    def __getattr__(self,name):return getattr(self.pub,name)
    def publish(self,msg):
        for item in msg.status:
            item.values.extend(KeyValue(key=k,value=str(v)) for k,v in {**self.node.brake_info,**getattr(self.node,'curve_info',{})}.items())
        self.pub.publish(msg)


class PartialObservationAeb(SpeedToleranceAeb):
    def __init__(self,**kwargs):
        super().__init__(**kwargs)
        self.brake_hold=BrakeHold();self.brake_info={}
        self.request_pub=StagedRequests(self.request_pub)
        self.status_pub=HoldStatus(self.status_pub,self)
        self.raw_ego_speeds={}

    def on_ego(self,msg):
        # The parent normalizes rebound for the planar TTC model. Stopped/hold
        # release must still use the magnitude of the original measured speed.
        key=(msg.tick,self.stamp(msg))
        self.raw_ego_speeds.setdefault(key,float(msg.speed))
        while len(self.raw_ego_speeds)>64:
            del self.raw_ego_speeds[next(iter(self.raw_ego_speeds))]
        super().on_ego(msg)

    def status(self, ego, reason, result=None):
        raw_reason=reason
        key=(ego.tick,self.stamp(ego))
        self.request_pub.pending.pop(key,None)
        # Empty arrays and uncertain/missing inputs are not positive safe TTC evidence.
        safe=bool(result and result.inputs_complete and result.request_ready
                  and not result.emergency and reason=='NO_TTC_TRIGGER'
                  and result.min_ttc is not None and math.isfinite(result.min_ttc)
                  and result.min_ttc>self.policy.ttc_threshold)
        raw_ttc=result.min_ttc if result is not None else None
        raw_speed=self.raw_ego_speeds.get(key,float(ego.speed))
        hold=self.brake_hold.step(ego.tick,key[1],raw_speed,
            trigger=bool(result and reason.startswith('AEB_TTC')),safe=safe,retain_stopped=True)
        if hold.active:
            reason=('AEB_STOPPED_HOLD:' if self.brake_hold.stopped else 'AEB_BRAKE_HOLD:')+raw_reason
            result=(replace(result,request_ready=True,speed=0.,emergency=True,reason=reason)
                    if result is not None else Result(True,False,0.,True,None,None,reason))
        if result is not None and not result.request_ready and reason=='PERSON_OBSERVATION_UNCONFIRMED':
            # Model/header/freshness validation already succeeded in AebNode.drain.
            # Do not turn an unknown velocity or held position into measured motion.
            result=replace(result,request_ready=True,speed=0.,emergency=True,
                           reason='AEB_UNCONFIRMED_OBJECT_STOP')
            reason=result.reason
        if result is not None and result.request_ready:
            self.request_pub.pub.publish(SpeedRequest(header=ego.header,tick=ego.tick,source=result.source,
                speed=float(result.speed),emergency=result.emergency,reason=reason))
        self.brake_info=dict(brake_hold_active=hold.active,brake_hold_safe_count=hold.safe_count,
            brake_hold_stop_latched=self.brake_hold.stopped,
            brake_hold_transition=hold.reason,raw_aeb_reason=raw_reason,
            brake_hold_empty_is_not_safe=True,brake_hold_raw_ego_speed=raw_speed,
            brake_hold_min_ttc=raw_ttc,
            brake_hold_stop_speed_magnitude=.1)
        super().status(ego,reason,result)


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=PartialObservationAeb();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
