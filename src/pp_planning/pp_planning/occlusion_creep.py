"""Opt-in side-occlusion creep; retain the original coordinator's input checks."""
from dataclasses import replace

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


class CreepCoordinator(RiskCoordinator):
    def __init__(self, *args, creep_speed=0., **kwargs):
        super().__init__(*args, **kwargs)
        self.creep_speed = validate_speed(creep_speed)
        self.last_occlusion = None

    def evaluate(self, tick, ego_s, ego_speed, zone, objects, rules, *, sensor=None):
        if type(tick) is int and self.last_tick is not None and tick == self.last_tick:
            return self.last_result
        result = super().evaluate(tick, ego_s, ego_speed, zone, objects, rules, sensor=sensor)
        if not self.creep_speed or not result.inputs_complete or not result.request_ready:
            return result
        # All headers, rules, quality and caches were validated by the base coordinator.
        occlusion = evaluate_creep(ego_s, ego_speed, zone.data.speed_limit,
                                  tuple(self.candidates.values()), policy=self.policy,
                                  creep_speed=self.creep_speed)
        self.last_occlusion = occlusion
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
