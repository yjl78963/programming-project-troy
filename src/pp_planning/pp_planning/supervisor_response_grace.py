"""Explicit trial: stop on missing risk/AEB response; latch only after a bounded loss."""
from collections import OrderedDict
from copy import deepcopy
from dataclasses import replace
import json
import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String

from .response_grace import ResponseGrace
from .supervisor_core import Decision
from .supervisor_startup_trial import REQUIRED, StartupSupervisor


class ResponseGraceSupervisor(StartupSupervisor):
    def __init__(self, **kwargs):
        self.receipt_headers = OrderedDict()
        super().__init__(**kwargs)
        self.declare_parameter('response_grace_ticks',10)
        self.declare_parameter('response_grace_seconds',.5)
        self.declare_parameter('response_grace_recovery_ticks',1)
        self.declare_parameter('response_grace_negative_tolerance',.05)
        self.negative_tolerance=self.get_parameter('response_grace_negative_tolerance').value
        if (type(self.negative_tolerance) not in (int,float) or not math.isfinite(self.negative_tolerance)
                or not 0 <= self.negative_tolerance <= .2):
            raise ValueError('INVALID_RESPONSE_GRACE_NEGATIVE_TOLERANCE')
        self.speed_observation=None
        self.grace = ResponseGrace(self.get_parameter('response_grace_ticks').value,
            self.get_parameter('response_grace_seconds').value,self.state.max_sample_gap,
            self.get_parameter('response_grace_recovery_ticks').value)
        self.grace_pub = self.create_publisher(String,'/system/supervisor_response_grace',5)
        self.last_grace_reason = ''
        self.add_on_set_parameters_callback(lambda values:SetParametersResult(
            successful=not any(p.name in ('response_grace_ticks','response_grace_seconds','response_grace_recovery_ticks','response_grace_negative_tolerance') for p in values),
            reason='Restart supervisor to change response grace'))

    def record_header(self, kind, msg, source=''):
        key=kind,msg.tick,source
        value=self.stamp_ns(msg),msg.header.frame_id
        old=self.receipt_headers.get(key)
        conflict=bool(old and (old[:2]!=value or old[2]))
        self.receipt_headers[key]=(*value,conflict)
        while len(self.receipt_headers)>256:
            self.receipt_headers.popitem(last=False)

    def on_request(self, msg):
        if msg.source in REQUIRED[self.method]:
            self.record_header('request',msg,msg.source)
        super().on_request(msg)

    def on_health(self, msg):
        self.record_header('health',msg)
        super().on_health(msg)

    def on_ego(self, msg):
        key=msg.tick,self.stamp_ns(msg)
        self.speed_observation=dict(tick=msg.tick,stamp_ns=key[1],raw_speed=msg.speed,used_speed=msg.speed)
        if math.isfinite(msg.speed) and -self.negative_tolerance <= msg.speed < 0:
            msg=deepcopy(msg);msg.speed=0.
            self.speed_observation['used_speed']=0.
        if self.last_seen and key!=self.last_seen and (key[0]<=self.last_seen[0] or key[1]<self.last_seen[1]):
            self.receipt_headers.clear()
            self.grace.reset()
        super().on_ego(msg)

    @staticmethod
    def invalid(reason):
        return Decision(0.,True,'supervisor','input_invalid',reason)

    def candidate(self, ego, elapsed):
        if self.startup_phase!='RUNNING':
            return super().candidate(ego,elapsed)
        stamp=self.stamp_ns(ego)
        if ego.header.frame_id!='map' or stamp<=0 or not math.isfinite(ego.speed) or ego.speed < -self.negative_tolerance:
            return self.invalid('RESPONSE_GRACE_INVALID_EGO')
        if (self.last_ego is not None and ego.tick>self.last_ego.tick
                and stamp<=self.stamp_ns(self.last_ego)):
            return self.invalid('RESPONSE_GRACE_CLOCK_NOT_ADVANCED')
        keys=[('request',ego.tick,s) for s in REQUIRED[self.method]]+[('health',ego.tick,'')]
        for key in keys:
            meta=self.receipt_headers.get(key)
            if meta and (meta[0]!=stamp or meta[1]!='map' or meta[2]):
                return self.invalid('RESPONSE_GRACE_INPUT_HEADER_MISMATCH')
        current=self.requests.get(ego.tick,{})
        incomplete=any(name not in current for name in REQUIRED[self.method]) or ego.tick not in self.health
        decision=super().candidate(ego,elapsed)
        if decision is None or self.state.latched or ego.tick not in self.pending:
            return decision
        if (decision.kind=='timeout' and incomplete
                and any(current[s].emergency for s in REQUIRED[self.method] if s in current)):
            return self.invalid('EMERGENCY_WITH_INCOMPLETE_INPUTS')
        selected={'proposed':'risk','aeb':'aeb_baseline'}.get(self.method)
        if self.grace.last_key is None and self.last_ego is not None and self.last_ego.tick<ego.tick:
            self.grace.ready(self.last_ego.tick,self.stamp_ns(self.last_ego))
        if (selected and decision.kind=='timeout' and decision.reason=='INPUT_MISSING:'+selected):
            status=self.grace.missing(ego.tick,stamp)
            if status=='hold':
                self.last_grace_reason=f'INPUT_MISSING_GRACE:{selected};count={self.grace.count}'
                return Decision(0.,True,'supervisor','normal',self.last_grace_reason)
            return self.invalid(f'INPUT_MISSING_LATCH:{selected};count={self.grace.count};budget={status}')
        if decision.kind=='normal':
            status=self.grace.ready(ego.tick,stamp)
            if status in ('invalid','expired'):
                return self.invalid('RESPONSE_GRACE_RECOVERY_'+status.upper())
            if status=='hold':
                return Decision(0.,True,'supervisor','normal',self.last_grace_reason)
            if status=='recovering':
                return replace(decision,reason=f'RESPONSE_RECOVERING:{selected};healthy={self.grace.healthy_count}/{self.grace.recovery_ticks}')
            if status=='recovered':
                return replace(decision,reason='RESPONSE_RECOVERED:'+str(selected))
        return decision

    def publish(self, output, ego):
        reason=output.target.reason if output.target is not None else output.reason
        if reason.startswith(('INPUT_MISSING_GRACE:','RESPONSE_RECOVERED:','RESPONSE_RECOVERING:')) and not self.state.latched:
            output=replace(output,reason=reason)
        super().publish(output,ego)
        if self.startup_phase=='RUNNING' and ego is not None:
            stamp=self.stamp_ns(ego)
            data=dict(tick=ego.tick,stamp_ns=stamp,method=self.method,
                missing_count=self.grace.count,limit_ticks=self.grace.limit,
                healthy_count=self.grace.healthy_count,recovery_ticks=self.grace.recovery_ticks,
                elapsed_sim_ns=0 if self.grace.first_ns is None else max(0,stamp-self.grace.first_ns),
                grace_active=bool(self.grace.status=='hold' and not self.state.latched),
                recovery_pending=bool(self.grace.status=='recovering' and not self.state.latched),
                latched=self.state.latched,reason=output.reason)
            if self.speed_observation and self.speed_observation['tick']==ego.tick:
                data.update(ego_speed_normalization={k:v for k,v in self.speed_observation.items()
                    if not isinstance(v,float) or math.isfinite(v)},negative_tolerance=self.negative_tolerance)
            self.grace_pub.publish(String(data=json.dumps(data,allow_nan=False)))

    def publish_mode(self, ego, mode, reason):
        if (reason=='ZONE_INFO_UPDATED' and self.grace.status=='hold' and not self.state.latched):
            reason=self.last_grace_reason+'; ZONE_INFO_UPDATED'
        super().publish_mode(ego,mode,reason)

    def on_reset(self, msg):
        if self.grace.count and not self.state.latched:
            self.publish_mode(self.last_ego,self.state.mode,'RESET_REJECTED:RESPONSE_GRACE_PENDING_NEXT_FRAME')
            return
        was_latched=self.state.latched
        super().on_reset(msg)
        if was_latched and not self.state.latched:
            self.grace.reset()


def main(args=None):
    rclpy.init(args=args)
    node=None
    try:
        node=ResponseGraceSupervisor();rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
