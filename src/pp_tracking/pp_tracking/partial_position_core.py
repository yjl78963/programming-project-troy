"""Opt-in per-box recovery; retained positions are explicit zero-velocity hypotheses."""
from collections import Counter
from copy import deepcopy
from dataclasses import replace
import math
import uuid

from .presentation_range import RangeLimitedFusion
from .object_evidence import evidence, contract_key
from .lidar_continuation import Continuation,Policy as ContinuationPolicy


RECOVERABLE={'FOOT_MODEL_UNCONFIRMED','AMBIGUOUS_DEPTH','INSUFFICIENT_POINTS',
             'GROUND_RAY_UNCONFIRMED','LIDAR_DEPTH_DISAGREEMENT'}
# These failures may preserve OTHER valid measurements, but must never attach
# the failed box to a stale anchor or authorize an ObjectArray publication.
WITHHELD_ONLY={'DEPTH_SPREAD_TOO_LARGE','TRUNCATED_BOX'}


class PartialPositionFusion(RangeLimitedFusion):
    def __init__(self,*args,bounds_contract=None,continuation_policy=ContinuationPolicy()):
        super().__init__(*args)
        self.bounds_contract=bounds_contract
        self.continuation=Continuation(continuation_policy)
        self.stream_id=uuid.uuid4().hex
        self.anchors={};self.partial_key=None;self.output_tracks=();self.partial_info={};self.output_ready=False
        self.unlocalized_tick=None

    @staticmethod
    def projected(position, ego, optical, camera):
        # Invert base->map, then apply the already validated base->optical transform.
        local=tuple(sum(ego.rotation[j][i]*(position[j]-ego.translation[j]) for j in range(3)) for i in range(3))
        x,y,z=optical.apply(local)
        if not all(math.isfinite(v) for v in (x,y,z)) or z<=0:return None
        return camera.fx*x/z+camera.cx,camera.fy*y/z+camera.cy

    def update(self,ego,detections,points,ground,feet,**geometry):
        key=(ego.tick,ego.stamp_ns)
        if self.partial_key and key!=self.partial_key and (key[0]<=self.partial_key[0] or key[1]<=self.partial_key[1]):
            self.anchors.clear()
            self.unlocalized_tick=None
            self.continuation.states.clear()
        self.partial_key=key;self.output_ready=False;self.output_tracks=();self.partial_info={}
        before=deepcopy(self.tracker)
        result=super().update(ego,detections,points,ground,feet,**geometry)
        accepted={};original_issues=result.issues
        if not result.valid:
            if result.reason!='POSITION_UNCONFIRMED' or not result.issues or any(r not in RECOVERABLE|WITHHELD_ONLY for _,r in result.issues):
                return result
            accepted,additional=self.continuation.candidates(self,result,ego,tuple(detections.data),points,ground,geometry)
            # The first attempt is diagnostic only; don't lose good tracks due to one bad box.
            tracking=before.update(ego.tick,ego.stamp_ns,tuple(result.diagnostic_observations)+tuple(additional),
                frame_id='map',position_reference='bottom_center')
            self.tracker=before
            if not tracking.valid:return replace(result,tracking=tracking,reason='PARTIAL_TRACKING_UNCONFIRMED')
            result=replace(result,valid=True,positions_complete=False,tracking=tracking,
                observations=tuple(result.diagnostic_observations)+tuple(additional),
                issues=tuple((i,r) for i,r in result.issues if i not in accepted),reason='PARTIAL_POSITIONS_READY')
        self.continuation.refresh(self,result,ego,accepted)
        fresh=[t for t in result.tracking.tracks if t.observed]
        bound_key=contract_key(self,geometry,ground.data)
        # Only current, validated 3D measurements refresh anchors. A held box never does.
        for track in fresh:
            for identity,anchor in list(self.anchors.items()):
                if (identity!=track.track_id and anchor['track'].class_name==track.class_name
                        and math.dist(anchor['track'].position,track.position)<=.5):del self.anchors[identity]
            self.anchors[track.track_id]=dict(track=track,position_stamp_ns=ego.stamp_ns,
                position_tick=ego.tick,box_tick=ego.tick,bound_contract_sha256=bound_key)
        for identity,anchor in list(self.anchors.items()):
            if ego.tick-anchor['box_tick']>self.tracker.policy.max_gap_ticks:del self.anchors[identity]
        fresh_ids={t.track_id for t in fresh};links={}
        boxes=tuple(detections.data)
        for index,reason in result.issues:
            if reason in WITHHELD_ONLY:
                links[index]=[]
                continue
            box=boxes[index];matches=[]
            for identity,anchor in self.anchors.items():
                track=anchor['track']
                if identity in fresh_ids or track.class_name!=box.class_name:continue
                pixel=self.projected(track.position,ego.data,geometry['base_to_optical'],geometry['camera'])
                if pixel and box.xmin-12<=pixel[0]<=box.xmax+12 and box.ymin-12<=pixel[1]<=box.ymax+12:
                    matches.append(identity)
            links[index]=matches
        uses=Counter(i for ids in links.values() for i in ids)
        held=[];held_stamps={};unlocated=[];hold_ids=set()
        for index,ids in links.items():
            if len(ids)!=1 or uses[ids[0]]!=1:unlocated.append(index);continue
            identity=ids[0];self.anchors[identity]['box_tick']=ego.tick;hold_ids.add(identity)
        # A brief empty detection during braking is not positive object clearance.
        # Keep the same existing tracker gap budget; never refresh box/measurement time.
        gap_ids={i for i,a in self.anchors.items() if i not in fresh_ids
            and not boxes and 0<ego.tick-a['box_tick']<=self.tracker.policy.max_gap_ticks}
        for identity in sorted(hold_ids|gap_ids):
            anchor=self.anchors[identity];track=anchor['track']
            # Zero confidence/support makes current consumers treat this as uncertain.
            # Age and last_position_stamp preserve the distinction from a fresh measurement.
            held.append(replace(track,velocity=(0.,0.,0.),observed=False,reliable=False,
                age=track.age+ego.tick-anchor['position_tick'],
                missed_ticks=ego.tick-anchor['position_tick'],
                confidence=0.,num_points=0))
            held_stamps[str(identity)]=anchor['position_stamp_ns']
        self.output_tracks=tuple(fresh+held)
        if len(self.output_tracks)>self.tracker.policy.max_tracks:
            return replace(result,valid=False,reason='PARTIAL_OBJECT_CAPACITY')
        self.partial_info=dict(position_unconfirmed_ids=[t.track_id for t in held],
            velocity_unconfirmed_ids=[t.track_id for t in fresh if t.velocity is None or not t.reliable],
            excluded_unlocalized_boxes=unlocated,last_position_stamp_ns=held_stamps,
            withheld_only_box_indices=[i for i,r in result.issues if r in WITHHELD_ONLY],
            partial_issues=list(result.issues),position_model='LAST_CONFIRMED_POSITION_ZERO_VELOCITY',
            empty_detection_frame=not boxes,detection_gap_held_ids=sorted(gap_ids))
        self.partial_info['lidar_continuation']=dict(schema='troy.lidar-continuation.v1',tick=ego.tick,
            stamp_ns=ego.stamp_ns,enabled=self.continuation.policy.enabled,
            tracks=self.continuation.used,
            position_error=2*self.continuation.policy.body_radius+self.position_policy.max_depth_error,
            original_issues=list(original_issues),model='CURRENT_EXCLUSIVE_LIDAR_WITH_RECENT_TRUSTED_OFFSET')
        self.partial_info['object_evidence_v1'] = evidence(self, result, ego, boxes, geometry, fresh, ground)
        if unlocated:
            self.unlocalized_tick=ego.tick
            # Excluded unknown boxes are not a successful empty/free-space observation.
            return replace(result,valid=False,positions_complete=False,reason='UNLOCALIZED_DETECTIONS_WITHHELD')
        if (not boxes and self.unlocalized_tick is not None
                and 0<ego.tick-self.unlocalized_tick<=self.tracker.policy.max_gap_ticks):
            # A brief detector gap does not resolve the preceding unknown box.
            self.partial_info['unlocalized_detection_gap_ticks']=ego.tick-self.unlocalized_tick
            return replace(result,valid=False,positions_complete=False,reason='UNLOCALIZED_DETECTION_GAP_WITHHELD')
        if boxes or self.unlocalized_tick is not None:self.unlocalized_tick=None
        self.output_ready=True
        return result
