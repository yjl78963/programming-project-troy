"""Tick-aligned sensor geometry and tracking under explicit foot/ground assumptions."""

from dataclasses import dataclass
import math

from .fusion_distance_core import finite, fuse, validate_transform
from .tracking_core import Observation, Tracker
from .pipeline_timing import measure


@dataclass(frozen=True)
class Frame:
    tick: int
    stamp_ns: int
    frame_id: str
    data: object


@dataclass(frozen=True)
class FootEvidence:
    visible: object
    on_ground: object


@dataclass(frozen=True)
class PositionPolicy:
    max_depth_error: float
    max_range: float
    min_ray_slope: float


@dataclass(frozen=True)
class Result:
    valid: bool
    positions_complete: bool
    observations: tuple
    tracking: object
    issues: tuple
    reason: str
    source: str = 'box_ground_model'
    diagnostic_observations: tuple = ()
    support_estimates: tuple = ()


class FusionTracking:
    def __init__(self, distance_policy, position_policy, tracking_policy):
        p = position_policy
        if (not isinstance(p, PositionPolicy)
                or not finite(p.max_depth_error) or p.max_depth_error < 0
                or not finite(p.max_range) or p.max_range <= 0
                or not finite(p.min_ray_slope) or not 0 < p.min_ray_slope <= 1):
            raise ValueError('INVALID_POSITION_POLICY')
        self.distance_policy, self.position_policy = distance_policy, p
        self.tracker = Tracker(tracking_policy)

    def foot_position(self, box, estimate, camera, optical_tf, map_tf, ground):
        if box.class_name != 'person':
            raise ValueError('CLASS_NOT_SUPPORTED')
        if box.xmin <= 0 or box.xmax >= camera.width or box.ymax >= camera.height:
            raise ValueError('TRUNCATED_BOX')
        # Invert base->optical without assuming that the camera sits at base origin.
        r, t = optical_tf.rotation, optical_tf.translation
        transpose = tuple(zip(*r))
        origin = tuple(-sum(a*b for a, b in zip(row, t)) for row in transpose)
        u, v = (box.xmin+box.xmax)/2.0, box.ymax
        optical_ray = ((u-camera.cx)/camera.fx, (v-camera.cy)/camera.fy, 1.0)
        ray = tuple(sum(a*b for a, b in zip(row, optical_ray)) for row in transpose)
        camera_height = sum(a*b for a, b in zip(ground.normal, origin)) + ground.offset
        denominator = sum(a*b for a, b in zip(ground.normal, ray))
        norm = math.hypot(*ray)
        if (not all(finite(x) for x in origin+ray) or not finite(camera_height)
                or not finite(denominator) or not finite(norm) or norm <= 0
                or camera_height <= 0 or denominator >= 0
                or abs(denominator)/norm < self.position_policy.min_ray_slope):
            raise ValueError('GROUND_RAY_UNCONFIRMED')
        depth = -camera_height/denominator
        base = tuple(a+depth*b for a, b in zip(origin, ray))
        if (not finite(depth) or depth <= self.distance_policy.min_depth
                or not all(finite(x) for x in base)
                or not self.distance_policy.min_range <= math.hypot(*base) <= self.position_policy.max_range):
            raise ValueError('POSITION_RANGE_INVALID')
        if abs(depth-estimate.depth_optical) > self.position_policy.max_depth_error:
            raise ValueError('LIDAR_DEPTH_DISAGREEMENT')
        position = map_tf.apply(base)
        if not all(finite(x) for x in position) or not finite(math.hypot(*position)):
            raise ValueError('INVALID_MAP_POSITION')
        return Observation(box.class_name, position, box.score, estimate.num_points)

    @measure('fusion.compute')
    def update(self, ego, detections, points, ground, feet, *, camera, lidar_to_base, base_to_optical):
        def reject(reason, observations=(), issues=(), estimates=()):
            tick, stamp = (ego.tick, ego.stamp_ns) if isinstance(ego, Frame) else (-1, 0)
            tracking = self.tracker.update(tick, stamp, None,
                frame_id='map', position_reference='bottom_center')
            return Result(False, False, (), tracking, tuple(issues), reason,
                          diagnostic_observations=tuple(observations), support_estimates=tuple(estimates))

        if (not isinstance(ego, Frame) or type(ego.tick) is not int or not 0 <= ego.tick < 2**64
                or type(ego.stamp_ns) is not int or not 0 < ego.stamp_ns < 2**63):
            return reject('INVALID_EGO_FRAME')
        for name, frame, expected in (
                ('ego', ego, 'map'), ('detections', detections, 'camera_front_optical'),
                ('points', points, 'lidar_top'), ('ground', ground, 'base_link'),
                ('feet', feet, 'camera_front_optical')):
            if not isinstance(frame, Frame) or frame.data is None:
                return reject('INPUT_NOT_RECEIVED:'+name)
            if (type(frame.tick) is not int or type(frame.stamp_ns) is not int
                    or (frame.tick, frame.stamp_ns) != (ego.tick, ego.stamp_ns)
                    or frame.frame_id != expected):
                return reject('FRAME_MISMATCH:'+name)
        try:
            validate_transform(ego.data, 'base_link', 'map')
            boxes, evidence = tuple(detections.data), tuple(feet.data)
            if (len(evidence) != len(boxes) or any(not isinstance(e, FootEvidence)
                    or any(v is not None and type(v) is not bool for v in (e.visible, e.on_ground))
                    for e in evidence)):
                return reject('INVALID_FOOT_EVIDENCE')
            fused = fuse(boxes, points.data, camera, lidar_to_base, base_to_optical,
                         ground.data, policy=self.distance_policy)
        except (TypeError, ValueError, AttributeError, OverflowError) as error:
            return reject(str(error))
        if not fused.valid:
            return reject(fused.reason)
        observations, issues = [], []
        for i, (box, estimate, foot) in enumerate(zip(boxes, fused.estimates, evidence)):
            try:
                if estimate.reason != 'SUPPORTED':
                    raise ValueError(estimate.reason)
                if foot.visible is not True or foot.on_ground is not True:
                    raise ValueError('FOOT_MODEL_UNCONFIRMED')
                observations.append(self.foot_position(box, estimate, camera,
                    base_to_optical, ego.data, ground.data))
            except (TypeError, ValueError, AttributeError, OverflowError) as error:
                issues.append((i, str(error)))
        if issues:
            # Diagnostic partial results must not become a successful empty/fresh array.
            return reject('POSITION_UNCONFIRMED', observations, issues, fused.estimates)
        tracking = self.tracker.update(ego.tick, ego.stamp_ns, observations,
            frame_id='map', position_reference='bottom_center')
        return Result(tracking.valid, True, tuple(observations), tracking, (),
                      'POSITIONS_AND_TRACKING_READY' if tracking.valid else 'TRACKING_UNCONFIRMED',
                      support_estimates=fused.estimates)
