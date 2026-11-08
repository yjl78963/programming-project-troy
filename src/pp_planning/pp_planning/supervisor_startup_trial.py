"""Opt-in startup Supervisor. Select this module explicitly; legacy node is unchanged."""
from collections import OrderedDict
from dataclasses import replace
import math
import time
import rclpy
from rcl_interfaces.msg import SetParametersResult
from .supervisor_core import Decision
from .supervisor_node import Supervisor

REQUIRED={'proposed':('zone','risk'),'aeb':('zone','aeb_baseline'),'fixed_slow':('zone',)}


class StartupSupervisor(Supervisor):
    def __init__(self,**kwargs):
        self.startup_phase='WAITING';self.startup_started=None;self.startup_current=None
        self.startup_ready_count=0;self.startup_credited=False;self.startup_receipts=OrderedDict()
        super().__init__(**kwargs)
        self.declare_parameter('startup_ready_ticks',3);self.declare_parameter('startup_timeout',5.)
        self.startup_needed=self.get_parameter('startup_ready_ticks').value
        self.startup_timeout=self.get_parameter('startup_timeout').value
        if type(self.startup_needed) is not int or not 1<=self.startup_needed<=100 or type(self.startup_timeout) not in (int,float) or not math.isfinite(self.startup_timeout) or self.startup_timeout<=0:
            raise ValueError('INVALID_STARTUP_POLICY')
        self.startup_v_stop=self.state.v_stop
        self.add_on_set_parameters_callback(lambda values:SetParametersResult(successful=not any(p.name in ('startup_ready_ticks','startup_timeout','use_sim_time') for p in values),reason='Restart to change startup policy'))

    def remember(self,kind,msg,source=''):
        if self.startup_phase!='WAITING':return
        key=kind,msg.tick,source;stamp=self.stamp_ns(msg);frame=msg.header.frame_id;previous=self.startup_receipts.get(key)
        self.startup_receipts[key]=(stamp,frame,previous[2] if previous else time.monotonic(),bool(previous and (previous[0]!=stamp or previous[1]!=frame or previous[3])))
        while len(self.startup_receipts)>256:self.startup_receipts.popitem(last=False)

    def on_request(self,msg):
        if msg.source in REQUIRED[self.method]:self.remember('request',msg,msg.source)
        super().on_request(msg)

    def on_health(self,msg):
        self.remember('health',msg);super().on_health(msg)

    def on_ego(self,msg):
        if self.startup_phase!='WAITING':return super().on_ego(msg)
        key=msg.tick,self.stamp_ns(msg)
        if key==self.last_seen:return
        invalid=(msg.header.frame_id!='map' or key[1]<=0 or not math.isfinite(msg.speed))
        reversed_key=self.last_seen is not None and (key[0]<=self.last_seen[0] or key[1]<=self.last_seen[1])
        if invalid or reversed_key or self.state.latched:
            if not self.state.latched:self.abort_startup(msg,Decision(0.,True,'supervisor','input_invalid','STARTUP_INVALID_EGO' if invalid else 'STARTUP_SESSION_OR_STAMP_CHANGED'))
            self.startup_phase='FAILED';return super().on_ego(msg)
        now=time.monotonic()
        if self.startup_started is None:self.startup_started=now
        if self.last_seen is not None and (key[0]!=self.last_seen[0]+1 or not self.startup_credited):self.startup_ready_count=0
        self.startup_credited=False;self.last_seen=key;self.last_received=now;self.last_ego=msg;self.startup_current=(msg,now)
        if abs(msg.speed)>self.startup_v_stop:return self.abort_startup(msg,Decision(0.,True,'supervisor','input_invalid','STARTUP_MOVING'))
        if now-self.startup_started>=self.startup_timeout:return self.abort_startup(msg,Decision(0.,True,'supervisor','timeout','STARTUP_TIMEOUT'))
        hold=Decision(0.,False,'supervisor','normal','STARTUP_WAIT_INPUTS')
        output=self.state.update(hold,speed=msg.speed,sim_time=key[1]/1e9,estop=self.estop,normal_mode=self.normal_mode(msg))
        self.publish(replace(output,reason='STARTUP_WAIT_INPUTS'),msg);self.drain()

    def abort_startup(self,ego,decision):
        self.startup_phase='FAILED'
        output=self.state.update(decision,speed=ego.speed,sim_time=self.stamp_ns(ego)/1e9,estop=self.estop,normal_mode=self.normal_mode(ego))
        self.publish(output,ego)

    def startup_fresh(self,ego,now):
        keys=[('request',ego.tick,s) for s in REQUIRED[self.method]]+[('health',ego.tick,'')]
        values=[self.startup_receipts.get(k) for k in keys]
        if any(v is not None and (v[0]!=self.stamp_ns(ego) or v[1]!='map' or v[3]) for v in values):
            self.abort_startup(ego,Decision(0.,True,'supervisor','input_invalid','STARTUP_INPUT_HEADER_MISMATCH'));return False
        return all(v is not None and 0<=now-v[2]<self.timeout for v in values)

    def drain(self,forced=None):
        if self.startup_phase!='WAITING':return super().drain(forced)
        if self.startup_current is None:return
        ego,received=self.startup_current;now=time.monotonic()
        if forced is not None:return self.abort_startup(ego,forced)
        decision=self.candidate(ego,now-received)
        if decision is not None and decision.kind in ('estop','input_invalid','sensor_fault'):
            return self.abort_startup(ego,decision)
        requests=self.requests.get(ego.tick,{})
        if any(source in requests and requests[source].emergency for source in REQUIRED[self.method]):
            return self.abort_startup(ego,Decision(0.,True,'supervisor','input_invalid','STARTUP_EMERGENCY_REQUEST'))
        if now-self.startup_started>=self.startup_timeout:
            return self.abort_startup(ego,Decision(0.,True,'supervisor','timeout','STARTUP_TIMEOUT'))
        if not self.startup_fresh(ego,now):return
        if decision is not None and decision.kind=='normal' and not self.startup_credited:
            self.startup_credited=True;self.startup_ready_count+=1
            if self.startup_ready_count>=self.startup_needed:
                self.startup_phase='RUNNING';self.publish_mode(ego,self.normal_mode(ego),'STARTUP_READY_WAIT_NEXT_TICK')

    def event_stop(self,decision):
        if decision is not None and self.startup_phase=='WAITING':self.startup_phase='FAILED'
        super().event_stop(decision)

    def on_reset(self,msg):
        if self.startup_phase=='WAITING':
            self.publish_mode(self.last_ego,self.state.mode,'RESET_REJECTED:STARTUP_NOT_COMPLETE');return
        latched=self.state.latched;super().on_reset(msg)
        if latched and not self.state.latched:self.startup_phase='RUNNING'


def main(args=None):
    rclpy.init(args=args);node=None
    try:node=StartupSupervisor();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
