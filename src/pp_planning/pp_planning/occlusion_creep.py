"""Opt-in side-occlusion creep; retain the original coordinator's input checks."""
from dataclasses import dataclass, replace
import math
from pp_tracking.pipeline_timing import measure

from .risk_core import evaluate_occlusion_risk
from .risk_integration import RiskCoordinator
from .zone_core import finite


def validate_speed(speed):
    if not finite(speed) or not 0 <= speed <= 3.0:
        raise ValueError('occlusion_creep_speed must be 0..3.0 m/s (explicit experimental setting)')
    return float(speed)


def validate_distance_tolerance(value, policy=None):
    if not finite(value) or not 0 <= value <= 1.:
        raise ValueError('occlusion distance tolerance must be 0..1 m')
    if policy is not None and value and value > policy.stop_margin / 2.:
        raise ValueError('occlusion distance tolerance exceeds half the stop margin')
    return float(value)


def side_distance_okay(ego_s, ego_speed, candidate, cap, raw_cap, policy, tolerance):
    # The current target stays at cap. Only the emergency boundary uses the
    # remaining stop-margin budget. A creep floor has its own equivalent budget.
    usable = candidate.s_end - ego_s - policy.front_offset - policy.stop_margin
    budget = usable
    if cap > raw_cap:
        budget = max(budget, cap * policy.reaction_time + cap * cap / (2. * policy.a_brake))
    needed = ego_speed * policy.reaction_time + ego_speed * ego_speed / (2. * policy.a_brake)
    return finite(needed) and finite(budget) and needed <= budget + tolerance


def evaluate_creep(ego_s, ego_speed, speed_limit, occlusions, *, policy, creep_speed=0., distance_tolerance=0.):
    speed = validate_speed(creep_speed)
    tolerance = validate_distance_tolerance(distance_tolerance, policy)
    try:
        items = None if occlusions is None else tuple(occlusions)
    except TypeError:
        return evaluate_occlusion_risk(ego_s, ego_speed, speed_limit, occlusions, policy=policy)
    base = evaluate_occlusion_risk(ego_s, ego_speed, speed_limit, items, policy=policy)
    if not (speed or tolerance) or not base.valid or base.stop_cap is None:
        return base
    bounds, stoppable, tolerance_used = [], True, False
    for candidate in items:
        one = evaluate_occlusion_risk(ego_s, ego_speed, speed_limit, (candidate,), policy=policy)
        if one.stop_cap is None:
            continue
        side = candidate.lateral_gap > 0
        cap = max(one.stop_cap, speed) if side else one.stop_cap
        okay = ego_speed <= cap if side else one.stoppable_now
        if side and tolerance:
            relaxed = side_distance_okay(ego_s, ego_speed, candidate, cap,
                                        one.stop_cap, policy, tolerance)
            tolerance_used = tolerance_used or (relaxed and not okay)
            okay = relaxed
        stoppable = stoppable and okay
        bounds.append((cap, candidate.obstacle_id, side and cap > one.stop_cap))
    cap, critical, raised = min(bounds)
    emergency = not stoppable and ego_speed > 0
    reason = ('STOPPING_ENVELOPE_EXCEEDED' if not stoppable else
              'OCCLUSION_ENVELOPE_TOLERANCE' if tolerance_used else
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
                     creep_speed=0., preview=PreviewPolicy(), distance_tolerance=0.):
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
                          policy=policy, creep_speed=creep_speed, distance_tolerance=distance_tolerance)
    if not preview.distance or not base.valid or base.emergency or base.stop_cap is None:
        return base
    bound = base.v_allowed
    steps = math.ceil(preview.distance / preview.step)
    for i in range(1, steps + 1):
        offset = min(i * preview.step, preview.distance)
        future = evaluate_creep(ego_s + offset, 0., speed_limit, items,
                                policy=policy, creep_speed=creep_speed, distance_tolerance=distance_tolerance)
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
    def __init__(self, *args, creep_speed=0., preview=PreviewPolicy(), distance_tolerance=0., **kwargs):
        super().__init__(*args, **kwargs)
        self.creep_speed = validate_speed(creep_speed)
        if not isinstance(preview, PreviewPolicy):
            raise ValueError('invalid occlusion preview policy')
        self.preview = preview
        self.distance_tolerance = validate_distance_tolerance(distance_tolerance, self.policy)
        self.last_tolerance_used = False
        self.last_occlusion = None
        self.last_occlusion_tick = None

    @measure('risk.compute')
    def evaluate(self, tick, ego_s, ego_speed, zone, objects, rules, *, sensor=None):
        if type(tick) is int and self.last_tick is not None and tick == self.last_tick:
            return self.last_result
        result = super().evaluate(tick, ego_s, ego_speed, zone, objects, rules, sensor=sensor)
        if not (self.creep_speed or self.preview.distance or self.distance_tolerance) or not result.inputs_complete or not result.request_ready:
            return result
        # All headers, rules, quality and caches were validated by the base coordinator.
        occlusion = evaluate_preview(ego_s, ego_speed, zone.data.speed_limit,
                                  tuple(self.candidates.values()), policy=self.policy,
                                  creep_speed=self.creep_speed, preview=self.preview,
                                  distance_tolerance=self.distance_tolerance)
        self.last_occlusion = occlusion
        self.last_occlusion_tick = tick
        strict = evaluate_creep(ego_s, ego_speed, zone.data.speed_limit,
            tuple(self.candidates.values()), policy=self.policy, creep_speed=self.creep_speed)
        self.last_tolerance_used = self.distance_tolerance > 0 and strict.emergency and not occlusion.emergency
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
