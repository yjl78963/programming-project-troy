"""Bounded constant-turn swept footprint, using conservative interval inflation."""
from dataclasses import dataclass
import math
from .aeb_core import Result,validate

@dataclass(frozen=True)
class SweptPerson:
    track_id:int
    x:float
    y:float
    vx:float|None
    vy:float|None
    reliable:bool=True

def evaluate_swept(speed,yaw_rate,people,speed_limit,policy,step=.025):
    validate(policy)
    if (not all(math.isfinite(v) for v in (speed,yaw_rate,speed_limit,step)) or speed<0
        or speed_limit<0 or not 0<step<=.025 or abs(yaw_rate)>.5):raise ValueError('SWEPT_MODEL_BOUND_EXCEEDED')
    if len(people)>64 or len({p.track_id for p in people})!=len(people):raise ValueError('INVALID_SWEPT_TRACK_IDS')
    uncertain=False;hits=[]
    for person in people:
        if not person.reliable or person.vx is None or person.vy is None:
            uncertain=True;continue
        if not all(math.isfinite(v) for v in (person.x,person.y,person.vx,person.vy)):
            uncertain=True;continue
        horizon=policy.ttc_threshold
        samples=math.ceil(horizon/step)
        radius=math.hypot(max(policy.front_offset,policy.rear_offset),policy.ego_half_width)
        # Any continuous collision between samples is inside this expanded
        # sampled footprint: relative translation + footprint rotation bound.
        padding=(speed+math.hypot(person.vx,person.vy)+abs(yaw_rate)*radius)*step
        for i in range(samples+1):
            t=min(i*step,horizon);angle=yaw_rate*t
            if abs(yaw_rate)<1e-9:ex,ey=speed*t,0.
            else:ex,ey=speed/yaw_rate*math.sin(angle),speed/yaw_rate*(1-math.cos(angle))
            dx=person.x+person.vx*t-ex;dy=person.y+person.vy*t-ey
            x=math.cos(angle)*dx+math.sin(angle)*dy
            y=-math.sin(angle)*dx+math.cos(angle)*dy
            lateral=policy.ego_half_width+policy.pedestrian_radius+policy.lateral_margin+padding
            if -policy.rear_offset-policy.pedestrian_radius-padding<=x<=policy.front_offset+policy.pedestrian_radius+padding and abs(y)<=lateral:
                hits.append((max(0.,t-step),person.track_id));break
    if hits:
        t,identity=min(hits)
        return Result(True,not uncertain,0.,True,t,identity,'AEB_TTC_SWEPT')
    if uncertain:return Result(False,False,None,False,None,None,'PERSON_OBSERVATION_UNCONFIRMED')
    # A finite lower bound, not an invented exact collision time.
    return Result(True,True,speed_limit,False,policy.ttc_threshold+step if people else None,None,
                  'NO_TTC_TRIGGER' if people else 'RECEIVED_EMPTY')
