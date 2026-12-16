"""Current LiDAR continuation of an existing measured person, never a foot guess.

Conditional on the existing association/body/ground model. Cannot create a person
ID, retire unknown identity, bridge an observation gap or certify general B.
"""
from collections import Counter
from dataclasses import dataclass
import math
import numpy as np
from .tracking_core import Observation


@dataclass(frozen=True)
class Policy:
    enabled: bool = False
    body_radius: float = .3
    ground_error: float = .05
    ground_points: int = 10
    minimum_vertical_span: float = .3

    def __post_init__(self):
        if (type(self.enabled) is not bool or not .3<=self.body_radius<=1.
                or not 0<self.ground_error<=.05 or type(self.ground_points) is not int
                or self.ground_points<3 or not .2<=self.minimum_vertical_span<=1.):
            raise ValueError('INVALID_CONTINUATION_POLICY')


class Continuation:
    def __init__(self,policy=Policy()):self.policy=policy;self.states={};self.used=[]

    def grounded(self,points,lidar,ground,center):
        a=np.asarray(points,dtype=np.float64)
        if a.ndim!=2 or a.shape[1]!=3:return False
        base=np.column_stack([((0.+r[0]*a[:,0])+r[1]*a[:,1])+r[2]*a[:,2]+t
                              for r,t in zip(lidar.rotation,lidar.translation)])
        heights=sum(n*base[:,i] for i,n in enumerate(ground.normal))+ground.offset
        local=(np.abs(base[:,0]-center[0])<=1.)&(np.abs(base[:,1]-center[1])<=1.)
        values=np.abs(heights[local & np.isfinite(heights) & (np.abs(heights)<=.2)])
        return len(values)>=self.policy.ground_points and float(np.percentile(values,95))<=self.policy.ground_error

    def candidates(self,core,result,ego,boxes,points,ground,geometry):
        self.used=[]
        if not self.policy.enabled:return {},[]
        estimates={e.detection_index:e for e in result.support_estimates};edges={}
        for index,_ in result.issues:
            estimate=estimates.get(index);box=boxes[index];matches=[]
            if (estimate is None or estimate.reason!='SUPPORTED' or estimate.support_center_base is None
                    or estimate.support_extent_base is None):continue
            extent=estimate.support_extent_base
            if (max(extent[:2])>2*self.policy.body_radius+core.position_policy.max_depth_error
                    or extent[2]<self.policy.minimum_vertical_span):continue
            center=ego.data.apply(estimate.support_center_base)
            if not self.grounded(points.data,geometry['lidar_to_base'],ground.data,estimate.support_center_base):continue
            for identity,s in self.states.items():
                dt=(ego.stamp_ns-s['stamp_ns'])/1e9
                if (s['tick']!=ego.tick-1 or not 0<dt<=core.tracker.policy.max_dt
                        or s['class_name']!=box.class_name):continue
                pixel=core.projected(s['body'],ego.data,geometry['base_to_optical'],geometry['camera'])
                # Project a measured torso surface, never the clipped lower edge.
                if pixel is None or not(box.xmin<=pixel[0]<=box.xmax and box.ymin<=pixel[1]<=box.ymax):continue
                if math.dist(center[:2],s['body'][:2])>core.tracker.policy.position_gate+core.tracker.policy.max_speed*dt:continue
                matches.append(identity)
            edges[index]=(matches,center,estimate)
        uses=Counter(i for matches,_,_ in edges.values() for i in matches)
        accepted={};observations=[]
        for index,(matches,center,estimate) in edges.items():
            if len(matches)!=1 or uses[matches[0]]!=1:continue
            identity=matches[0];s=self.states[identity];box=boxes[index]
            xy=tuple(center[i]+s['offset'][i] for i in (0,1))
            # World z comes from the last accepted ground model, not a visible foot claim.
            position=(xy[0],xy[1],s['foot_z'])
            accepted[index]=dict(track_id=identity,position=position,body=center,
                foot_stamp_ns=s['foot_stamp_ns'],offset=s['offset'],class_name=s['class_name'])
            observations.append(Observation(box.class_name,position,box.score,estimate.num_points))
        return accepted,observations

    def refresh(self,core,result,ego,accepted):
        if not self.policy.enabled:return
        self.used=[];new={}
        observed=[t for t in result.tracking.tracks if t.observed]
        for index,record in accepted.items():
            match=[t for t in observed if t.track_id==record['track_id']
                   and math.dist(t.position,record['position'])<1e-6]
            if not match:continue
            s=dict(record,tick=ego.tick,stamp_ns=ego.stamp_ns,foot_z=record['position'][2])
            new[record['track_id']]=s
            self.used.append(dict(index=index,track_id=record['track_id'],
                foot_stamp_ns=record['foot_stamp_ns'],support_stamp_ns=ego.stamp_ns,
                measured_reliable=match[0].reliable,confidence=match[0].confidence,
                num_points=match[0].num_points))
        # Seed only from reliable complete foot measurements and a unique current cluster.
        estimates={e.detection_index:e for e in result.support_estimates}
        if not result.issues:
            for t in observed:
                if not t.reliable or t.track_id in new:continue
                candidates=[e for e in estimates.values() if e.reason=='SUPPORTED'
                    and e.support_center_base is not None
                    and math.dist(ego.data.apply(e.support_center_base)[:2],t.position[:2])
                        <=core.position_policy.max_depth_error+2*self.policy.body_radius]
                if len(candidates)!=1:continue
                body=ego.data.apply(candidates[0].support_center_base)
                new[t.track_id]=dict(tick=ego.tick,stamp_ns=ego.stamp_ns,body=body,
                    offset=tuple(t.position[i]-body[i] for i in (0,1)),foot_z=t.position[2],
                    foot_stamp_ns=ego.stamp_ns,class_name=t.class_name)
        self.states=new
