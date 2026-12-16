"""Narrow trial: omit only supported, otherwise validated positions beyond range."""
from copy import copy, deepcopy
from dataclasses import replace
import math

from .fusion_tracking_core import FusionTracking


class RangeLimitedFusion(FusionTracking):
    def foot_position(self, box, estimate, camera, optical_tf, map_tf, ground):
        try:
            return super().foot_position(box, estimate, camera, optical_tf, map_tf, ground)
        except ValueError as error:
            if str(error) != 'POSITION_RANGE_INVALID':
                raise
            probe = copy(self)
            probe.position_policy = replace(self.position_policy, max_range=1e100)
            # Min range/depth, finite geometry, foot evidence and LiDAR depth
            # agreement still have to pass. This is not a general error filter.
            observation = FusionTracking.foot_position(probe, box, estimate, camera, optical_tf, map_tf, ground)
            distance = math.dist(observation.position, map_tf.apply((0.,0.,0.)))
            if math.isfinite(distance) and distance > self.position_policy.max_range:
                self._outside.append((self._box_indices[id(box)], distance))
            raise error

    def update(self, ego, detections, points, ground, feet, **kwargs):
        self.range_excluded_key = (ego.tick, ego.stamp_ns)
        self.range_excluded = ()
        draft = deepcopy(self)
        draft._outside = []
        draft._box_indices = {id(box):i for i,box in enumerate(detections.data)}
        result = FusionTracking.update(draft, ego, detections, points, ground, feet, **kwargs)
        outside = tuple(draft._outside)
        if not outside:
            self.tracker = draft.tracker
            return result
        omitted = {i for i,distance in outside}
        # Unknown and in-range failures continue to reject the complete frame.
        filtered_boxes = replace(detections, data=tuple(b for i,b in enumerate(detections.data) if i not in omitted))
        filtered_feet = replace(feet, data=tuple(f for i,f in enumerate(feet.data) if i not in omitted))
        self._outside = []
        self._box_indices = {id(box):i for i,box in enumerate(filtered_boxes.data)}
        result = FusionTracking.update(self, ego, filtered_boxes, points, ground, filtered_feet, **kwargs)
        self.range_excluded = outside
        retained_indices = [i for i in range(len(detections.data)) if i not in omitted]
        result = replace(result, issues=tuple((retained_indices[i], reason) for i,reason in result.issues),
            support_estimates=tuple(replace(e, detection_index=retained_indices[e.detection_index])
                                    for e in result.support_estimates))
        return result
