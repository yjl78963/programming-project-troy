"""Brake after a TTC trigger until measured stop or three fresh safe TTC frames."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Hold:
    active: bool
    safe_count: int
    reason: str


class BrakeHold:
    def __init__(self):
        self.active=False;self.stopped=False;self.safe_count=0;self.last_key=None;self.last_payload=None
        self.last_result=Hold(False,0,'IDLE')

    def step(self,tick,stamp_ns,speed,*,trigger=False,safe=False,retain_stopped=False):
        key=(tick,stamp_ns);payload=(speed,trigger,safe,retain_stopped)
        def invalid(reason):
            self.safe_count=0;self.last_result=Hold(self.active,0,reason)
            return self.last_result
        if type(tick) is not int or type(stamp_ns) is not int or tick<0 or stamp_ns<=0:
            return invalid('INVALID_FRAME')
        if self.last_key==key:
            if payload==self.last_payload:return self.last_result
            return invalid('DUPLICATE_CHANGED')
        if self.last_key and (tick<=self.last_key[0] or stamp_ns<=self.last_key[1]):
            return invalid('NON_MONOTONIC_FRAME')
        continuous=bool(self.last_key and tick==self.last_key[0]+1 and
                        0<stamp_ns-self.last_key[1]<=250_000_000)
        if not continuous:self.safe_count=0
        finite=type(speed) in (int,float) and math.isfinite(speed)
        stopped=finite and abs(speed)<.1
        if retain_stopped and self.active and stopped:self.stopped=True
        if retain_stopped and self.stopped:
            self.safe_count=self.safe_count+1 if safe and finite and not trigger else 0
            if self.safe_count>=3:
                self.active=False;self.stopped=False;reason='SAFE_TTC_3'
            else:reason='STOPPED_HOLD'
        elif stopped and retain_stopped and trigger:
            self.active=True;self.stopped=True;self.safe_count=0;reason='STOPPED_HOLD'
        elif stopped:
            self.active=False;self.safe_count=0;reason='STOPPED'
        elif trigger:
            self.active=True;self.safe_count=0;reason='TTC_TRIGGERED'
        elif self.active:
            self.safe_count=self.safe_count+1 if safe and finite else 0
            if self.safe_count>=3:
                self.active=False;reason='SAFE_TTC_3'
            else:reason='BRAKING'
        else:reason='IDLE'
        self.last_key=key;self.last_payload=payload
        self.last_result=Hold(self.active,self.safe_count,reason)
        return self.last_result
