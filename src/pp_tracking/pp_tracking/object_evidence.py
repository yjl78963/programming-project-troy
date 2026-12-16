"""Describe validated measurements separately from unresolved boxes; no clearance inference."""
from collections import Counter
from dataclasses import asdict
import math
from .pipeline_timing import measure
from .uncertainty_contract import geometry_sha


def contract_key(core,geometry,ground):
    contract=core.bounds_contract
    if (contract and contract['geometry_sha256']==geometry_sha(geometry['camera'],
            geometry['lidar_to_base'],geometry['base_to_optical'],ground)):
        return contract['contract_sha256']
    return None


@measure('fusion.object_evidence')
def evidence(core, result, ego, boxes, geometry, fresh, ground):
    current_contract=contract_key(core,geometry,ground.data)
    known = [dict(track_id=t.track_id, class_name=t.class_name, position=list(t.position),
                  velocity=list(t.velocity) if t.velocity is not None else None,
                  reliable=t.reliable, confidence=t.confidence, num_points=t.num_points, age=t.age)
             for t in fresh]
    estimates = {e.detection_index:e for e in result.support_estimates}
    candidates = {}
    for index, reason in result.issues:
        estimate = estimates.get(index)
        matches = []
        # Neither ambiguous/background depth sets nor no-return clouds establish identity.
        # A clipped box can use corroborated old geometry, never its current bottom as feet.
        if estimate is not None and estimate.reason == 'SUPPORTED':
            support = ego.data.apply(estimate.support_base)
            for identity, anchor in core.anchors.items():
                track = anchor['track']
                dt = (ego.stamp_ns-anchor['position_stamp_ns'])/1e9
                if (not track.reliable or track.velocity is None or not 0 < dt <= core.tracker.policy.max_gap_seconds
                        or track.class_name != boxes[index].class_name
                        or any(t.track_id == identity for t in fresh)):
                    continue
                pixel = core.projected(track.position, ego.data, geometry['base_to_optical'], geometry['camera'])
                box = boxes[index]
                if (pixel is not None and box.xmin <= pixel[0] <= box.xmax
                        and box.ymin <= pixel[1] <= box.ymax
                        and math.dist(track.position[:2], support[:2]) <=
                            core.tracker.policy.position_gate + core.position_policy.max_depth_error
                            + core.tracker.policy.max_speed*dt):
                    matches.append(identity)
        candidates[index] = matches
    uses = Counter(identity for ids in candidates.values() for identity in ids)
    uncertain = []
    for index, reason in result.issues:
        ids = candidates[index]
        record = dict(detection_index=index, reason=reason, box=asdict(boxes[index]), anchor=None)
        if len(ids) == 1 and uses[ids[0]] == 1:
            anchor = core.anchors[ids[0]]; track = anchor['track']; estimate = estimates[index]
            contract=core.bounds_contract
            verified=bool(current_contract and anchor.get('bound_contract_sha256')==current_contract)
            record['anchor'] = dict(track_id=track.track_id, position=list(track.position),
                velocity=list(track.velocity), tick=anchor['position_tick'], stamp_ns=anchor['position_stamp_ns'],
                position_error=max(core.tracker.policy.position_gate+core.position_policy.max_depth_error,
                    contract['max_position_error_m'] if verified else 0.),
                speed_bound=max(core.tracker.policy.max_speed,contract['max_object_speed_mps'] if verified else 0.),
                metric_bound_verified=verified, bound_contract_sha256=contract['contract_sha256'] if verified else None,
                support_stamp_ns=ego.stamp_ns, support_points=estimate.num_points,
                support_span=estimate.depth_span, support_map=list(ego.data.apply(estimate.support_base)),
                basis='RECENT_RELIABLE_TRACK_AND_UNIQUE_CURRENT_EXCLUSIVE_DEPTH')
        uncertain.append(record)
    return dict(schema='troy.object-evidence.v1', stream_id=core.stream_id, tick=ego.tick, stamp_ns=ego.stamp_ns,
                known_objects=known, uncertain_objects=uncertain,
                detection_gap=not boxes, measurement_times_refreshed_by_uncertainty=False)
