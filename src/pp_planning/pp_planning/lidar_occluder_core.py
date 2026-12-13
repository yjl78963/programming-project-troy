"""Sensor-only stationary clusters in route coordinates. No map obstacles or GT."""
from dataclasses import dataclass
import math
import hashlib
from pathlib import Path
import numpy as np

from .occlusion_core import Candidate

try:
    from . import _lidar_projection as _native_projection
    if _native_projection.SOURCE_SHA256 != hashlib.sha256(Path(__file__).with_name('_lidar_projection.c').read_bytes()).hexdigest():
        _native_projection = None  # Stale builds cannot silently change projection.
except (ImportError, OSError):
    _native_projection = None

PROJECTION_BACKEND = 'native_verified' if _native_projection is not None else 'numpy_fallback'



def exclude_ego_body(points):
    """Apply the requested body envelope in base_link, before any map projection."""
    points=np.asarray(points,dtype=float)
    if points.ndim!=2 or points.shape[1]!=3:raise ValueError('INVALID_BASE_POINTS')
    body=(np.isfinite(points).all(axis=1)&(points[:,0]>=-2.6)&(points[:,0]<=2.6)
          &(np.abs(points[:,1])<=1.2))
    return points[~body],int(body.sum())


def project_points(route, xyz):
    route = np.asarray(route, dtype=float)
    points = np.asarray(xyz, dtype=float)
    if (route.ndim != 2 or route.shape[1] != 2 or len(route) < 2
            or not np.isfinite(route).all() or points.ndim != 2 or points.shape[1] != 3):
        raise ValueError('INVALID_ROUTE_OR_POINTS')
    delta = np.diff(route, axis=0); lengths = np.linalg.norm(delta, axis=1)
    if np.any(lengths <= 1e-6): raise ValueError('INVALID_ROUTE')
    if _native_projection is not None:
        along = np.zeros(len(points)); lateral = along.copy()
        _native_projection.project(route, points, delta/lengths[:,None], lengths, along, lateral)
        return along, lateral
    best = np.full(len(points), np.inf); along = np.zeros(len(points)); lateral = along.copy()
    offset = 0.
    for index, (origin, d, length) in enumerate(zip(route[:-1], delta, lengths)):
        tangent = d / length
        dx,dy=points[:,0]-origin[0],points[:,1]-origin[1]
        # Two-coordinate arithmetic avoids a BLAS thread fan-out per segment
        # and the Nx2 temporary/reduction for each point in a large cloud.
        raw=dx*tangent[0]+dy*tangent[1]
        # Direct ufuncs avoid the per-segment np.clip dispatch stack.
        clipped=np.maximum(raw,0.);np.minimum(clipped,length,out=clipped)
        distance=(dx-clipped*tangent[0])**2+(dy-clipped*tangent[1])**2
        select = distance < best
        if not np.any(select):
            offset += length
            continue
        # Match bridge.Route.project and Risk RouteProjector: extend only
        # before the first / after the last segment, never past an internal
        # vertex. Segment selection still uses distance to finite segments.
        # Distance already consumed clipped; reuse its buffer for endpoint extension.
        projected = clipped
        if index == 0: projected[raw < 0] = raw[raw < 0]
        if index == len(lengths)-1: projected[raw > length] = raw[raw > length]
        best[select] = distance[select]; along[select] = offset + projected[select]
        lateral[select] = (-dx*tangent[1] + dy*tangent[0])[select]
        offset += length
    return along, lateral


@dataclass(frozen=True)
class Cluster:
    start: float
    end: float
    lateral_min: float
    lateral_max: float
    height: float
    points: int

    @property
    def center(self):
        # The far edge stays fixed when the 0 m forward ROI clips the near edge.
        return (self.end, (self.lateral_min+self.lateral_max)/2)


def voxel_extrema(points, ground_z):
    """0.5 m voxels, retaining real extrema rather than moving the vehicle edge.

    At most six actual samples per voxel preserve XYZ bounds. Split at 1.5 m
    so low surfaces cannot replace the high support used by recovery.
    """
    if not len(points): return points
    cells = np.floor((points-np.array([0., 0., ground_z]))/.5).astype(np.int64)
    cells-=cells.min(axis=0)
    shape=cells.max(axis=0)+1
    codes=(cells[:,0]*shape[1]+cells[:,1])*shape[2]+cells[:,2]
    _, inverse = np.unique(codes, return_inverse=True)
    # unique labels are contiguous; counts give the same group boundaries.
    starts = np.r_[0, np.cumsum(np.bincount(inverse))[:-1]]
    # Lexicographic sorts select actual samples at each coordinate extremum.
    selected=[]
    for axis in range(3):
        sorted_indices=np.lexsort((points[:,axis],inverse))
        selected.extend((sorted_indices[starts],sorted_indices[np.r_[starts[1:]-1,len(points)-1]]))
    return points[np.unique(np.concatenate(selected))]


class LidarOccluders:
    def __init__(self, *, lane_width=3.5, left_lanes=1, right_lanes=0, ego_half_width=1., rear_buffer=3., recovery=False,ego_lateral_offset=0.,adjacent_lane_band=True):
        if (not 2 <= lane_width <= 5 or type(left_lanes) is not int or left_lanes < 0
                or type(right_lanes) is not int or right_lanes < 0
                or not math.isfinite(ego_half_width) or ego_half_width <= 0
                or not math.isfinite(rear_buffer) or rear_buffer < 0 or type(recovery) is not bool
                or type(adjacent_lane_band) is not bool):
            raise ValueError('INVALID_ROAD_GEOMETRY')
        if not math.isfinite(ego_lateral_offset) or abs(ego_lateral_offset)>lane_width/2-ego_half_width:raise ValueError('INVALID_EGO_LATERAL_OFFSET')
        self.ego_lateral_offset=ego_lateral_offset
        self.left = (left_lanes+.5)*lane_width
        self.right = (right_lanes+.5)*lane_width
        self.adjacent_right = lane_width if recovery and right_lanes>0 and adjacent_lane_band else None
        self.half_width = ego_half_width
        self.rear_buffer = rear_buffer
        self.recovery = recovery
        self.reset()

    def reset(self):
        self.tracks = {}; self.next_id = 1; self.last = None; self.frames = 0

    def update(self, tick, stamp_ns, route, xyz, ego_s, ground_z, *, filtered_empty=False):
        if (type(tick) is not int or tick < 0 or type(stamp_ns) is not int or stamp_ns <= 0
                or not all(math.isfinite(v) for v in (ego_s, ground_z))):
            raise ValueError('INVALID_FRAME')
        key = tick, stamp_ns
        if self.last == key: raise ValueError('DUPLICATE_LIDAR_FRAME')
        if self.last and (tick != self.last[0]+1 or not 0 < stamp_ns-self.last[1] <= 250_000_000):
            self.reset()
        points = np.asarray(xyz, dtype=float)
        if (type(filtered_empty) is not bool or points.ndim != 2 or points.shape[1] != 3
                or len(points)>100000 or (not len(points) and not filtered_empty)):
            raise ValueError('EMPTY_OR_OVERSIZED_LIDAR')
        points = points[np.isfinite(points).all(axis=1)]
        finite_points = len(points)
        if not len(points) and not filtered_empty: raise ValueError('NO_FINITE_LIDAR_POINTS')
        height = points[:, 2] - ground_z
        points = points[(height >= .3) & (height <= 2.5)]
        height_points = len(points)
        s, lateral = project_points(route, points)
        band = (((lateral >= self.left-1.5) & (lateral <= self.left+.5)) |
                ((lateral >= -self.right-.5) & (lateral <= -self.right+1.5)))
        if self.adjacent_right is not None:
            # A visible near/rear surface in the adjacent right driving lane
            # must not be cropped to the outer curb's narrow corner. Preserve
            # the original edge band; all shape/stationarity gates still apply.
            band |= (lateral >= -self.adjacent_right-.5) & (lateral <= -self.adjacent_right+1.5)
        select = band & (s-ego_s >= 0) & (s-ego_s <= 60)
        p = np.column_stack((s[select], lateral[select], points[select, 2]))
        roi_points = len(p)
        p = voxel_extrema(p, ground_z)
        cells = {}
        for i, xy in enumerate(p[:, :2]):
            cell = tuple(np.floor(xy/.5).astype(int)); cells.setdefault(cell, []).append(i)
        # The 2 m sparse-rear recovery must connect vehicle-height structure,
        # not use a child's low returns as bridges/extensions of a parked car.
        # 1.5 m is the existing .3 m floor + required 1.2 m vertical extent.
        support = ({cell:[i for i in indices if p[i,2]-ground_z>=1.5]
                    for cell,indices in cells.items()} if self.recovery else cells)
        support = {cell:indices for cell,indices in support.items() if indices}
        clusters = []; remaining = set(support)
        rejected = dict(shape=0, height=0, points=0)
        rejected_examples = []
        while remaining:
            seed = min(remaining); remaining.remove(seed); stack = [seed]; indices = []; component=[]
            while stack:
                x, y = stack.pop(); component.append((x,y)); indices.extend(support[(x, y)])
                for dx in range(-4 if self.recovery else -1, 5 if self.recovery else 2):
                    for dy in (-1, 0, 1):
                        adjacent = x+dx, y+dy
                        if adjacent in remaining:
                            if self.recovery:
                                pairs=np.abs(p[support[(x,y)],:2,None]-p[support[adjacent],:2].T[None,:,:])
                                if not np.any(np.all(pairs<=np.array([2.,.5])[None,:,None]+1e-9,axis=1)):continue
                            remaining.remove(adjacent); stack.append(adjacent)
            if self.recovery:
                # Restore lower surfaces locally; low-only returns cannot grow
                # the 2 m graph or pull an established vehicle toward a person.
                nearby=set();members=set(component)
                for x,y in component:
                    for dx in (-1,0,1):
                        for dy in (-1,0,1):
                            if (x+dx,y+dy) in cells:nearby.add((x+dx,y+dy))
                indices=[]
                for x,y in sorted(nearby):
                    refs=[i for dx in (-1,0,1) for dy in (-1,0,1)
                          if (x+dx,y+dy) in members for i in support[(x+dx,y+dy)]]
                    if not refs:continue
                    high_xy=p[refs,:2]
                    local=cells[(x,y)]
                    for offset in range(0,len(local),64):
                        batch=local[offset:offset+64]
                        match=np.any(np.all(np.abs(p[batch,:2,None]-high_xy.T[None,:,:])
                            <=.5+1e-9,axis=1),axis=1)
                        indices.extend(i for i,ok in zip(batch,match) if ok)
            group = p[indices]; low = group.min(axis=0); high = group.max(axis=0)
            shape = high[0]-low[0] >= 2. or (self.recovery and high[1]-low[1] >= 1.)
            rejected['shape'] += int(not shape)
            rejected['height'] += int(high[2]-low[2] < 1.2)
            rejected['points'] += int(len(group) < 6)
            if (not shape or high[2]-low[2] < 1.2 or len(group) < 6) and len(rejected_examples)<8:
                rejected_examples.append(dict(s_min=float(low[0]),s_max=float(high[0]),
                    lateral_min=float(low[1]),lateral_max=float(high[1]),
                    height=float(high[2]-low[2]),points=len(group)))
            if shape and high[2]-low[2] >= 1.2 and len(group) >= 6:
                clusters.append(Cluster(float(low[0]), float(high[0]), float(low[1]), float(high[1]),
                                        float(high[2]-low[2]), len(group)))
        if len(clusters) > 128: raise ValueError('OCCLUDER_CLUSTER_OVERFLOW')
        tracks = {}; unassigned = set(self.tracks); candidates = []; provisional = []; pending = 0
        for cluster in sorted(clusters, key=lambda c: c.center):
            # The outer/rear surface can disappear from the forward ROI as ego
            # passes it. Track the corridor-facing edge, not the shrinking
            # visible-width midpoint; real displacement of that edge still
            # invalidates stationarity at the existing .3 m threshold.
            near_lateral=min((cluster.lateral_min,cluster.lateral_max),key=abs)
            center = (cluster.start,near_lateral) if self.recovery else cluster.center
            def prior_center(identity):
                value=self.tracks[identity]['center']
                if self.recovery and self.tracks[identity].get('candidate') is not None:
                    return max(value[0],ego_s),value[1]
                return value
            nearby = [(math.dist(center, prior_center(i)), i) for i in unassigned]
            nearby = [item for item in nearby if item[0] < 1.]
            if nearby:
                _, identity = min(nearby); unassigned.remove(identity)
                old = self.tracks[identity]
                if self.recovery and old.get('candidate') is not None and old['anchor'][0] < ego_s:
                    center=old['anchor'][0],center[1]
                history = old['history'][-4:] + [center]
            else:
                identity = self.next_id; self.next_id += 1; history = [center]; old = {}
            stationary = len(history) == 5 and max(math.dist(a, b) for a in history for b in history) < .3
            candidate = old.get('candidate')
            if candidate is not None and math.dist(center, old['anchor']) >= .3:
                candidate = None; history = [center]; stationary = False
            gap = max(0., min(abs(cluster.lateral_min-self.ego_lateral_offset), abs(cluster.lateral_max-self.ego_lateral_offset))-self.half_width)
            if cluster.lateral_min <= self.ego_lateral_offset <= cluster.lateral_max: gap = 0.
            start=math.floor(cluster.start/.5)*.5
            end=math.ceil(max(cluster.end,start+6. if self.recovery else cluster.end)/.5)*.5
            if self.recovery:
                end=max(end,old.get('extent_end',end))
                if candidate is not None:
                    # Preserve near edge/gap/ID; only increase the assumed far extent.
                    farther=max(cluster.end,candidate.s_start+6.)
                    if farther>candidate.s_end+.25:
                        candidate=Candidate(identity,candidate.s_start,math.ceil(farther/.5)*.5,candidate.lateral_gap)
                    end=candidate.s_end
            if stationary:
                candidate = candidate or Candidate(identity,start,end,gap)
                candidates.append(candidate)
            else:
                pending += 1
                if self.recovery:provisional.append(Candidate(identity,start,end,gap))
            tracks[identity] = dict(center=center, history=history, candidate=candidate,
                                    anchor=old.get('anchor', center) if candidate is not None else center,
                                    extent_end=end)
        for identity in unassigned:
            old = self.tracks[identity]; candidate = old.get('candidate')
            if candidate is not None and ego_s-self.rear_buffer <= candidate.s_end and candidate.s_start <= ego_s+60.:
                tracks[identity] = old; candidates.append(candidate)
        if len(tracks) > 128: raise ValueError('OCCLUDER_TRACK_OVERFLOW')
        self.tracks = tracks; self.last = key; self.frames += 1
        return dict(ready=self.frames >= 5 and pending == 0, candidates=tuple(candidates),
                    provisional_candidates=tuple(provisional),cluster_count=len(clusters),
                    pending_count=pending,filtered_points=len(p),roi_points=roi_points,
                    rejection_counts=rejected, support_cells=len(support),
                    rejection_examples=rejected_examples,finite_points=finite_points,height_points=height_points,
                    adjacent_right_band_center_m=self.adjacent_right,
                    lane_band_left_m=self.left,lane_band_right_m=self.right)
