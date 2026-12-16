"""Per-object stopping-horizon bounds. No GT, foot guesses, free-space claims or timeout release."""
from dataclasses import dataclass
import json
import math
import re
from pp_tracking.pipeline_timing import measure


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def vector(value):
    return isinstance(value, (list, tuple)) and len(value) == 3 and all(number(v) for v in value)


def integer(value, low=0, high=2**64):
    return type(value) is int and low <= value < high


@dataclass(frozen=True)
class Policy:
    crawl_speed: float = 1.0
    position_error: float = .75
    pedestrian_speed: float = 5.0
    max_anchor_age: float = .5
    max_objects: int = 64
    contract_sha256: str = ''

    def __post_init__(self):
        if (not number(self.crawl_speed) or not 0 <= self.crawl_speed <= 1.
                or not number(self.position_error) or self.position_error < .75
                or not number(self.pedestrian_speed) or self.pedestrian_speed < 5.
                or not number(self.max_anchor_age) or not 0 < self.max_anchor_age <= .5
                or not integer(self.max_objects, 1, 65)
                or (self.contract_sha256!='' and not re.fullmatch('[0-9a-f]{64}',self.contract_sha256))):
            raise ValueError('INVALID_UNCERTAINTY_POLICY')


@dataclass(frozen=True)
class Relation:
    detection_index: int
    state: str
    reason: str
    track_id: object = None
    anchor_stamp_ns: object = None
    radius: object = None
    clearance: object = None


@dataclass(frozen=True)
class Assessment:
    tick: int
    relations: tuple
    speed_cap: float
    reason: str

    @property
    def all_outside(self):
        return bool(self.relations) and all(r.state == 'B' for r in self.relations)


class UncertaintyMemory:
    """A detector gap is not clearance. Unknown identity cannot be retired by time."""
    def __init__(self):
        self.unresolved_identity = False
        self.pending_ids = set()
        self.stream_id = None

    @property
    def active(self):return self.unresolved_identity or bool(self.pending_ids)

    def stream(self, identity):
        if self.stream_id is not None and identity!=self.stream_id and self.active:
            self.unresolved_identity=True
        self.stream_id=identity

    def observe(self, data, proof):
        self.stream(data['stream_id'])
        for obj in data['uncertain_objects']:
            anchor = obj['anchor']
            if anchor is None:
                self.unresolved_identity = True
            else:
                self.pending_ids.add(anchor['track_id'])
        self.pending_ids.difference_update(o['track_id'] for o in data['known_objects'] if o['reliable'])
        if len(self.pending_ids) > 64:
            self.unresolved_identity = True
            # Saturation strengthens the stop; it never deletes an unresolved hazard.
            self.pending_ids = set(sorted(self.pending_ids)[:64])
        current = {r.track_id for r in proof.relations if r.state == 'B'}
        missing = self.pending_ids-current
        if self.unresolved_identity or missing:
            reason = 'UNRESOLVED_IDENTITY_REQUIRES_POSITIVE_REIDENTIFICATION' if self.unresolved_identity else 'BOUND_NOT_CURRENT'
            return Assessment(proof.tick,proof.relations+(Relation(-1,'C',reason),),0.,reason)
        return proof

    def reobserve(self, tick, people, stream_id=None):
        if stream_id is not None:self.stream(stream_id)
        if stream_id is not None and not self.unresolved_identity:
            self.pending_ids.difference_update(o.track_id for o in people if o.reliable)
        if self.unresolved_identity or self.pending_ids:
            return Assessment(tick,(Relation(-1,'C','UNRESOLVED_OBJECT_MEMORY'),),0.,'UNRESOLVED_OBJECT_MEMORY')
        return None


def decode(payload, tick, stamp_ns, policy=Policy()):
    if not isinstance(payload, str) or len(payload) > 65536:
        raise ValueError('EVIDENCE_SIZE_OR_TYPE')
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result: raise ValueError('DUPLICATE_EVIDENCE_KEY')
            result[key] = value
        return result
    def bad(value): raise ValueError('NONFINITE_EVIDENCE')
    data = json.loads(payload, object_pairs_hook=pairs, parse_constant=bad)
    if (not isinstance(data, dict) or data.get('schema') != 'troy.object-evidence.v1'
            or not re.fullmatch('[0-9a-f]{32}',str(data.get('stream_id','')))
            or not integer(data.get('tick')) or not integer(data.get('stamp_ns'), 1, 2**63)
            or (data['tick'], data['stamp_ns']) != (tick, stamp_ns)
            or type(data.get('detection_gap')) is not bool
            or data.get('measurement_times_refreshed_by_uncertainty') is not False):
        raise ValueError('EVIDENCE_PROVENANCE')
    known, uncertain = data.get('known_objects'), data.get('uncertain_objects')
    if (type(known) is not list or type(uncertain) is not list
            or len(known)+len(uncertain) > policy.max_objects):
        raise ValueError('EVIDENCE_CAPACITY')
    ids = set()
    for obj in known:
        if (not isinstance(obj, dict) or not integer(obj.get('track_id'), 1, 2**32)
                or obj['track_id'] in ids or obj.get('class_name') != 'person'
                or not vector(obj.get('position')) or type(obj.get('reliable')) is not bool
                or (obj.get('velocity') is not None and not vector(obj['velocity']))
                or not number(obj.get('confidence')) or not 0 <= obj['confidence'] <= 1
                or not integer(obj.get('num_points'), 0, 2**32) or not integer(obj.get('age'), 1, 2**32)
                or (obj['reliable'] and obj.get('velocity') is None)):
            raise ValueError('KNOWN_OBJECT_INVALID')
        ids.add(obj['track_id'])
    indices, anchors = set(), set()
    for obj in uncertain:
        if (not isinstance(obj, dict) or not integer(obj.get('detection_index'), 0, policy.max_objects)
                or obj['detection_index'] in indices or not isinstance(obj.get('reason'), str)
                or not obj['reason'] or len(obj['reason']) > 128 or 'anchor' not in obj):
            raise ValueError('UNCERTAIN_OBJECT_INVALID')
        indices.add(obj['detection_index'])
        box = obj.get('box')
        if (not isinstance(box, dict) or box.get('class_name') != 'person'
                or not all(number(box.get(k)) for k in ('score','xmin','ymin','xmax','ymax'))
                or not 0 <= box['score'] <= 1 or not 0 <= box['xmin'] < box['xmax']
                or not 0 <= box['ymin'] < box['ymax']):
            raise ValueError('BOX_INVALID')
        anchor = obj['anchor']
        if anchor is None: continue
        if (not isinstance(anchor, dict) or not integer(anchor.get('track_id'), 1, 2**32)
                or anchor['track_id'] in ids or anchor['track_id'] in anchors
                or not vector(anchor.get('position')) or not vector(anchor.get('velocity'))
                or not integer(anchor.get('tick')) or anchor['tick'] >= tick
                or not integer(anchor.get('stamp_ns'), 1, stamp_ns)
                or anchor.get('support_stamp_ns') != stamp_ns
                or not integer(anchor.get('support_points'), 3, 2**32)
                or not number(anchor.get('support_span')) or not 0 <= anchor['support_span'] <= .5
                or not vector(anchor.get('support_map'))
                or not number(anchor.get('position_error')) or anchor['position_error'] < .75
                or not number(anchor.get('speed_bound')) or anchor['speed_bound'] < 5.
                or type(anchor.get('metric_bound_verified')) is not bool
                or (anchor['metric_bound_verified'] and
                    not re.fullmatch('[0-9a-f]{64}',str(anchor.get('bound_contract_sha256',''))))
                or anchor.get('basis') != 'RECENT_RELIABLE_TRACK_AND_UNIQUE_CURRENT_EXCLUSIVE_DEPTH'):
            raise ValueError('ANCHOR_INVALID')
        anchors.add(anchor['track_id'])
    if data['detection_gap'] and (known or uncertain):
        raise ValueError('GAP_CANNOT_CARRY_CURRENT_OBSERVATIONS')
    return data


def corridor_segments(segments, start_s, end_s, lateral_offset):
    out = []
    for x, y, tx, ty, length, offset in segments:
        if not all(number(v) for v in (x,y,tx,ty,length,offset)) or length <= 0:
            raise ValueError('INVALID_STOPPING_ROUTE')
        if abs(math.hypot(tx,ty)-1.) > 1e-6: raise ValueError('INVALID_STOPPING_ROUTE')
        lo, hi = max(0., start_s-offset), min(length, end_s-offset)
        if hi < lo: continue
        x, y = x-ty*lateral_offset, y+tx*lateral_offset
        out.append(((x+tx*lo,y+ty*lo),(x+tx*hi,y+ty*hi)))
    if not out: raise ValueError('STOPPING_CORRIDOR_UNOBSERVED')
    # A route ending inside the stopping envelope cannot certify the remaining travel.
    if end_s > max(s[5]+s[4] for s in segments)+1e-6:
        raise ValueError('STOPPING_ROUTE_TOO_SHORT')
    return out


def distance(point, segment):
    a, b = segment; dx, dy = b[0]-a[0], b[1]-a[1]
    den = dx*dx+dy*dy
    k = min(1.,max(0.,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/den)) if den else 0.
    return math.hypot(point[0]-a[0]-k*dx,point[1]-a[1]-k*dy)


@measure('risk.uncertain_object_assessment')
def assess(data, segments, ego_s, ego_speed, braking, pedestrian, policy=Policy(), lateral_offset=0.):
    tick, stamp = data['tick'], data['stamp_ns']
    if data['detection_gap'] or not data['uncertain_objects']:
        return Assessment(tick,(Relation(-1,'C','DETECTOR_GAP_OR_NO_BOUND'),),0.,'INSUFFICIENT_OBJECT_EVIDENCE')
    if any(not number(v) for v in (ego_s,ego_speed,lateral_offset)) or ego_s < 0 or ego_speed < 0:
        return Assessment(tick,(Relation(-1,'D','INVALID_EGO'),),0.,'INVALID_EVIDENCE')
    speed = max(ego_speed,policy.crawl_speed)
    stop_time = braking.reaction_time+speed/braking.a_brake
    stop_distance = speed*braking.reaction_time+speed*speed/(2*braking.a_brake)
    try:
        route = corridor_segments(segments,ego_s-braking.rear_offset-braking.pass_margin,
            ego_s+braking.front_offset+braking.stop_margin+stop_distance,lateral_offset)
    except (TypeError,ValueError,OverflowError):
        return Assessment(tick,(Relation(-1,'D','STOPPING_ROUTE_INVALID'),),0.,'INVALID_EVIDENCE')
    band = pedestrian.ego_half_width+pedestrian.pedestrian_radius+pedestrian.lateral_margin
    relations = []
    for obj in data['uncertain_objects']:
        index, anchor = obj['detection_index'], obj['anchor']
        if anchor is None:
            relations.append(Relation(index,'C','NO_CORROBORATED_RELIABLE_ANCHOR'));continue
        if (not policy.contract_sha256 or not anchor['metric_bound_verified']
                or anchor['bound_contract_sha256']!=policy.contract_sha256):
            relations.append(Relation(index,'C','METRIC_BOUND_NOT_VALIDATED',anchor['track_id'],anchor['stamp_ns']));continue
        age = (stamp-anchor['stamp_ns'])/1e9
        if not 0 < age <= policy.max_anchor_age:
            relations.append(Relation(index,'C','ANCHOR_TOO_OLD',anchor['track_id'],anchor['stamp_ns']));continue
        error = max(policy.position_error,anchor['position_error'])
        motion = max(policy.pedestrian_speed,anchor['speed_bound'])
        if (math.hypot(*anchor['velocity']) > motion
                or math.dist(anchor['position'][:2],anchor['support_map'][:2]) > error+motion*age):
            relations.append(Relation(index,'C','SUPPORT_NOT_MOTION_CONSISTENT',anchor['track_id'],anchor['stamp_ns']));continue
        # No extrapolated velocity estimate narrows this ball; all directions remain possible.
        radius = error+motion*(age+stop_time)
        clearance = min(distance(anchor['position'],s) for s in route)-radius-band
        if not number(radius) or not number(clearance):
            relations.append(Relation(index,'D','NUMERIC_RANGE'));continue
        state = 'B' if clearance > 0 else 'A'
        relations.append(Relation(index,state,'STOPPING_TUBE_DISJOINT' if state=='B' else 'REACHABLE_STOPPING_CORRIDOR',
            anchor['track_id'],anchor['stamp_ns'],radius,clearance))
    outside = all(r.state == 'B' for r in relations)
    return Assessment(tick,tuple(relations),policy.crawl_speed if outside else 0.,
                      'ALL_OBJECT_BOUNDS_OUTSIDE' if outside else 'OBJECT_BOUND_REQUIRES_STOP')
