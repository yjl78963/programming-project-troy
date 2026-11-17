"""Opt-in side-occlusion creep; retain the original coordinator's input checks."""
from dataclasses import dataclass, replace
import math

from .risk_core import evaluate_occlusion_risk
from .risk_integration import RiskCoordinator
from .zone_core import finite


def validate_speed(speed):
    if not finite(speed) or not 0 <= speed <= 1.0:
        raise ValueError('occlusion_creep_speed must be 0..1.0 m/s')
    return float(speed)


def evaluate_creep(ego_s, ego_speed, speed_limit, occlusions, *, policy, creep_speed=0.):
    speed = validate_speed(creep_speed)
    try:
        items = None if occlusions is None else tuple(occlusions)
    except TypeError:
        return evaluate_occlusion_risk(ego_s, ego_speed, speed_limit, occlusions, policy=policy)
    base = evaluate_occlusion_risk(ego_s, ego_speed, speed_limit, items, policy=policy)
    if not speed or not base.valid or base.stop_cap is None:
        return base
    bounds, stoppable = [], True
    for candidate in items:
        one = evaluate_occlusion_risk(ego_s, ego_speed, speed_limit, (candidate,), policy=policy)
        if one.stop_cap is None:
            continue
        side = candidate.lateral_gap > 0
        cap = max(one.stop_cap, speed) if side else one.stop_cap
        okay = ego_speed <= cap if side else one.stoppable_now
        stoppable = stoppable and okay
        bounds.append((cap, candidate.obstacle_id, side and cap > one.stop_cap))
    cap, critical, raised = min(bounds)
    emergency = not stoppable and ego_speed > 0
    reason = ('STOPPING_ENVELOPE_EXCEEDED' if not stoppable else
              'OCCLUSION_CREEP_BOUND' if raised else 'OCCLUSION_STOP_BOUND')
    return replace(base, v_allowed=0. if emergency else min(float(speed_limit), cap),
                   stop_cap=cap, stoppable_now=stoppable, emergency=emergency,
                   critical_obstacle_id=critical, reason=reason)


@dataclass(frozen=True)
class PreviewPolicy:
    """Bounded spatial lookahead; zero distance preserves the existing trial."""
    distance: float = 0.
    deceleration: float = 1.5
    step: float = .5

    def __post_init__(self):
        if (not finite(self.distance) or not 0 <= self.distance <= 40.
                or not finite(self.deceleration) or not 0 < self.deceleration <= 3.
                or not finite(self.step) or self.step <= 0
                or self.distance / self.step > 400):
            raise ValueError('invalid occlusion preview policy')


def evaluate_preview(ego_s, ego_speed, speed_limit, occlusions, *, policy,
                     creep_speed=0., preview=PreviewPolicy()):
    """Lower the target using future caps without relaxing current emergency tests.

    Future zero-speed evaluations obtain geometric caps, not predictions of ego
    motion or permission to pass a pedestrian. The coordinator still arbitrates
    pedestrian/rule/health constraints after this component.
    """
    if not isinstance(preview, PreviewPolicy):
        raise ValueError('invalid occlusion preview policy')
    try:
        items = None if occlusions is None else tuple(occlusions)
    except TypeError:
        items = occlusions
    base = evaluate_creep(ego_s, ego_speed, speed_limit, items,
                          policy=policy, creep_speed=creep_speed)
    if not preview.distance or not base.valid or base.emergency or base.stop_cap is None:
        return base
    bound = base.v_allowed
    steps = math.ceil(preview.distance / preview.step)
    for i in range(1, steps + 1):
        offset = min(i * preview.step, preview.distance)
        future = evaluate_creep(ego_s + offset, 0., speed_limit, items,
                                policy=policy, creep_speed=creep_speed)
        if not future.valid:
            return replace(base, valid=False, v_allowed=0., emergency=True,
                           reason='PREVIEW_INVALID_FUTURE')
        reachable = math.hypot(future.v_allowed,
                              math.sqrt(2. * preview.deceleration * offset))
        bound = min(bound, reachable)
    if bound < base.v_allowed:
        return replace(base, v_allowed=bound, reason='OCCLUSION_PREVIEW_BOUND')
    return base


class CreepCoordinator(RiskCoordinator):
    def __init__(self, *args, creep_speed=0., preview=PreviewPolicy(), **kwargs):
        super().__init__(*args, **kwargs)
        self.creep_speed = validate_speed(creep_speed)
        if not isinstance(preview, PreviewPolicy):
            raise ValueError('invalid occlusion preview policy')
        self.preview = preview
        self.last_occlusion = None
        self.last_occlusion_tick = None

    def evaluate(self, tick, ego_s, ego_speed, zone, objects, rules, *, sensor=None):
        if type(tick) is int and self.last_tick is not None and tick == self.last_tick:
            return self.last_result
        result = super().evaluate(tick, ego_s, ego_speed, zone, objects, rules, sensor=sensor)
        if not (self.creep_speed or self.preview.distance) or not result.inputs_complete or not result.request_ready:
            return result
        # All headers, rules, quality and caches were validated by the base coordinator.
        occlusion = evaluate_preview(ego_s, ego_speed, zone.data.speed_limit,
                                  tuple(self.candidates.values()), policy=self.policy,
                                  creep_speed=self.creep_speed, preview=self.preview)
        self.last_occlusion = occlusion
        self.last_occlusion_tick = tick
        pedestrian = self.pedestrians.last_result
        speed = min(occlusion.v_allowed, pedestrian.v_allowed, float(zone.data.speed_limit))
        if rules.data:
            speed = 0.
        if pedestrian.held_ids:
            decision, reason = 'PEDESTRIAN_YIELD', pedestrian.reason
        elif not occlusion.stoppable_now:
            decision, reason = None, occlusion.reason
        elif rules.data:
            decision, reason = None, 'RULE_STOP'
        elif occlusion.stop_cap is not None:
            decision, reason = 'OCCLUSION_STOPPABLE', occlusion.reason
        else:
            decision, reason = 'FREE', 'NO_KNOWN_RESTRICTION'
        self.last_result = replace(result, v_allowed=speed,
            emergency=occlusion.emergency or pedestrian.emergency, decision=decision,
            reason=reason, critical_obstacle_id=occlusion.critical_obstacle_id)
        return self.last_result
