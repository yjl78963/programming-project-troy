"""Positive ray evidence on a sampled rear-occlusion window; no GT/map obstacles."""
import math
import numpy as np
from .lidar_occluder_core import _native_projection

class RayClearance:
    def __init__(self,frames=5):
        if type(frames) is not int or frames<5:raise ValueError('CLEARANCE_CONFIRMATION_TOO_SHORT')
        self.frames=frames;self.history={};self.last=None

    def reset(self):
        self.history={};self.last=None

    @staticmethod
    def geometry(route,candidate,half_width,ground_z,ego_offset=0.):
        points=np.asarray(route,dtype=float);delta=np.diff(points,axis=0)
        lengths=np.linalg.norm(delta,axis=1)
        if np.any(lengths<=1e-6) or not np.isfinite(points).all():raise ValueError('INVALID_CLEARANCE_ROUTE')
        cumulative=np.r_[0.,np.cumsum(lengths)]
        start=candidate.s_end+.5;end=start+2.
        index=min(len(lengths)-1,max(0,int(np.searchsorted(cumulative,start,side='right')-1)))
        tangent=delta[index]/lengths[index]
        intersect=(cumulative[:-1]<=end)&(cumulative[1:]>=start)
        if np.any((delta[intersect]/lengths[intersect,None])@tangent<math.cos(.02)):
            raise ValueError('CURVED_CLEARANCE_WINDOW_UNSUPPORTED')
        origin=points[index]+(start-cumulative[index])*tangent
        normal=np.array([-tangent[1],tangent[0]])
        # 0.25m lattice: covering radius sqrt(3)*.125=.217m. A ray must
        # pass within .05m of every site; the model assumes pedestrian radius>=.3m.
        targets=np.array([(x,y,z) for x in np.linspace(0.,2.,9)
            for y in np.arange(-half_width-.5+ego_offset,half_width+.501+ego_offset,.25)
            for z in np.arange(.3,1.801,.25)])
        return origin,tangent,normal,targets

    def step(self,tick,stamp,route,candidates,cloud,ray_origin,ego_s,ground_z,half_width,ego_offset=0.):
        if self.last is not None and (tick!=self.last[0]+1 or not 0<stamp-self.last[1]<=250_000_000):self.reset()
        self.last=(tick,stamp)
        cloud=np.asarray(cloud,dtype=float);ray_origin=np.asarray(ray_origin,dtype=float)
        reports={};cleared=set();next_history={}
        if (cloud.ndim!=2 or cloud.shape[1]!=3 or not 0<len(cloud)<=100000
            or ray_origin.shape!=(3,) or not np.isfinite(cloud).all() or not np.isfinite(ray_origin).all()):
            self.history={};return cleared,{'reason':'UNUSABLE_RAY_CLOUD'}
        # A budget overflow leaves all candidates uncleared, never subsamples evidence.
        if not all(math.isfinite(v) for v in (ego_s,ground_z,half_width)) or not 0<half_width<=3.:
            self.history={};return cleared,{'reason':'INVALID_CLEARANCE_CONTEXT'}
        selected=sorted(candidates,key=lambda c:abs(c.s_end-ego_s))[:2]
        for c in selected:
            key=(c.obstacle_id,c.s_start,c.s_end,c.lateral_gap)
            report=dict(id=c.obstacle_id,cleared=False,consecutive=0,coverage=0.)
            reports[str(c.obstacle_id)]=report
            if c.lateral_gap<=0 or not 0<c.s_end+.5-ego_s<=60:
                report['reason']='CORRIDOR_OR_BEHIND';continue
            try:origin,tangent,normal,targets=self.geometry(route,c,half_width,ground_z,ego_offset)
            except ValueError as error:report['reason']=str(error);continue
            xy=cloud[:,:2]-origin
            points=np.column_stack((xy[:,0]*tangent[0]+xy[:,1]*tangent[1],xy[:,0]*normal[0]+xy[:,1]*normal[1],cloud[:,2]-ground_z))
            xy0=ray_origin[:2]-origin
            emitter=np.array([xy0@tangent,xy0@normal,ray_origin[2]-ground_z])
            if _native_projection is not None and hasattr(_native_projection,'visible_window'):
                covered,count,occupied,budget=_native_projection.visible_window(points,emitter,targets)
                report.update(coverage=covered/len(targets),samples=len(targets),ray_count=count)
                if occupied:report['reason']='RETURN_IN_WINDOW';continue
                if budget:report['reason']='WORK_BUDGET';continue
                if covered!=len(targets):report['reason']='INCOMPLETE_POSITIVE_COVERAGE';continue
                count=self.history.get(key,0)+1;next_history[key]=count
                report.update(consecutive=count,cleared=count>=self.frames,reason='POSITIVE_RAY_WINDOW')
                if count>=self.frames:cleared.add(c.obstacle_id)
                continue
            low=targets.min(axis=0);high=targets.max(axis=0)
            occupied=np.all((points>=low-.3)&(points<=high+.3),axis=1)&(points[:,2]>.1)
            if occupied.any():report['reason']='RETURN_IN_WINDOW';continue
            direction=points-emitter
            norm2=np.einsum('ij,ij->i',direction,direction)
            valid=norm2>1.
            # Slab-intersection culling preserves every potentially relevant ray.
            unit=np.zeros_like(direction);np.divide(1.,direction,out=unit,where=direction!=0.)
            a=(low-.1-emitter)*unit;b=(high+.1-emitter)*unit
            entry=np.minimum(a,b);exit=np.maximum(a,b)
            parallel=direction==0.
            outside=(emitter<low-.1)|(emitter>high+.1)
            entry[parallel]=-np.inf;exit[parallel]=np.inf
            valid &= ~np.any(parallel&outside,axis=1)
            valid &= np.maximum(0.,entry.max(axis=1))<=np.minimum(1.,exit.min(axis=1))
            direction=direction[valid];norm2=norm2[valid]
            if not len(direction) or len(direction)*len(targets)>2_000_000:
                report['reason']='NO_RAYS_OR_WORK_BUDGET';continue
            covered=0
            for start in range(0,len(targets),32):
                rel=targets[start:start+32]-emitter
                fractions=(rel[:,0,None]*direction[None,:,0]+rel[:,1,None]*direction[None,:,1]+rel[:,2,None]*direction[None,:,2])/norm2[None,:]
                distance2=np.sum((rel[:,None,:]-fractions[:,:,None]*direction[None,:,:])**2,axis=2)
                # Endpoint must lie >=0.5m beyond the supported sample.
                beyond=(1.-fractions)*np.sqrt(norm2)[None,:]
                supported=(fractions>0.)&(fractions<1.)&(beyond>=.5)&(distance2<=.05**2+1e-12)
                covered+=int(np.any(supported,axis=1).sum())
            report.update(coverage=covered/len(targets),samples=len(targets),ray_count=len(direction))
            if covered!=len(targets):report['reason']='INCOMPLETE_POSITIVE_COVERAGE';continue
            count=self.history.get(key,0)+1;next_history[key]=count
            report.update(consecutive=count,cleared=count>=self.frames,reason='POSITIVE_RAY_WINDOW')
            if count>=self.frames:cleared.add(c.obstacle_id)
        self.history=next_history
        return cleared,reports
