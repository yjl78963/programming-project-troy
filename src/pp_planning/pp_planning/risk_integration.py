"""Tick-aligned Risk composition; adapters supply verified freshness and rule context."""

from dataclasses import dataclass, replace
from typing import Optional
from pp_tracking.pipeline_timing import measure

from .pedestrian_core import PedestrianYield
from .risk_core import evaluate_occlusion_risk
from .zone_core import finite
from .uncertain_object_core import Assessment


@dataclass(frozen=True)
class Frame:
    tick: int
    data: object
    fresh: bool


@dataclass(frozen=True)
class ObservationHold:
    reason: str
    known_objects: object = None
    assessment: object = None


@dataclass(frozen=True)
class ZoneData:
    speed_limit: float
    occlusions: object
    rear_coverage: Optional[float] = None


@dataclass(frozen=True)
class RiskDecision:
    inputs_complete: bool
    request_ready: bool
    v_allowed: float
    emergency: bool
    decision: Optional[str]
    critical_track_id: Optional[int]
    critical_obstacle_id: Optional[int]
    reason: str


class RiskCoordinator:
    def __init__(self, risk_policy, pedestrian_policy, *, max_cached_candidates=256):
        if pedestrian_policy.braking != risk_policy:
            raise ValueError('Both components must use the same braking/vehicle policy')
        if type(max_cached_candidates) is not int or max_cached_candidates < 1:
            raise ValueError('max_cached_candidates must be a positive integer')
        self.policy = risk_policy
        self.pedestrians = PedestrianYield(pedestrian_policy)
        self.max_cached = max_cached_candidates
        self.candidates = {}
        self.last_tick = self.last_result = None

    @staticmethod
    def matched(frame, tick):
        return (isinstance(frame, Frame) and type(frame.tick) is int
                and frame.tick == tick and frame.fresh is True)

    @measure('risk.base_compute')
    def evaluate(self, tick, ego_s, ego_speed, zone, objects, rules, *, sensor=None):
        def finish(value):
            self.last_tick, self.last_result = tick, value
            return value

        def unknown(reason):
            # An incomplete frame cannot count towards positive pedestrian clearance.
            self.pedestrians.evaluate(tick, ego_s, ego_speed, 0.0, None)
            return finish(RiskDecision(False, False, 0.0, True, None, None, None, reason))

        if type(tick) is not int or not 0 <= tick < 2**64:
            return RiskDecision(False, False, 0.0, True, None, None, None, 'INVALID_TICK')
        if self.last_tick is not None and tick <= self.last_tick:
            if tick == self.last_tick:
                return self.last_result
            return RiskDecision(False, False, 0.0, True, None, None, None, 'NON_MONOTONIC_TICK')
        if any(not finite(v) or v < 0 for v in (ego_s, ego_speed)):
            return unknown('INVALID_EGO')
        if not self.matched(zone, tick) or not isinstance(zone.data, ZoneData):
            return unknown('ZONE_NOT_CURRENT')
        coverage = zone.data.rear_coverage
        if (not finite(coverage) or coverage < self.policy.rear_offset + self.policy.pass_margin):
            return unknown('REAR_COVERAGE_UNCONFIRMED')
        if not self.matched(rules, tick) or type(rules.data) is not bool:
            return unknown('RULE_CONTEXT_UNKNOWN')
        if sensor is not None and (not self.matched(sensor, tick) or type(sensor.data) is not bool):
            return unknown('SENSOR_EVIDENCE_NOT_CURRENT')
        degraded = sensor is not None and sensor.data
        if not degraded and not self.matched(objects, tick):
            return unknown('OBJECTS_NOT_CURRENT')
        data = zone.data
        try:
            candidates = tuple(data.occlusions)
        except TypeError:
            return unknown('INVALID_OCCLUSIONS')
        incoming = evaluate_occlusion_risk(ego_s, ego_speed, data.speed_limit,
                                           candidates, policy=self.policy)
        if not incoming.valid:
            return unknown(incoming.reason)
        draft = {key: c for key, c in self.candidates.items()
                 if ego_s - self.policy.rear_offset - self.policy.pass_margin <= c.s_end}
        for c in candidates:
            key = (c.obstacle_id, c.s_start, c.s_end)
            if c.cleared:
                draft.pop(key, None)
            elif ego_s - self.policy.rear_offset - self.policy.pass_margin <= c.s_end:
                previous = draft.get(key)
                draft[key] = replace(c, lateral_gap=min(c.lateral_gap, previous.lateral_gap)) if previous else c
        if len(draft) > self.max_cached:
            return unknown('CANDIDATE_CACHE_OVERFLOW')
        occlusion = evaluate_occlusion_risk(ego_s, ego_speed, data.speed_limit,
                                            tuple(draft.values()), policy=self.policy)
        if not occlusion.valid:
            return unknown(occlusion.reason)
        withheld = not degraded and isinstance(objects.data, ObservationHold)
        hold = objects.data if withheld else None
        known = hold.known_objects if withheld and type(hold.known_objects) is tuple else None
        people = None if degraded else known if withheld else objects.data
        pedestrian = self.pedestrians.evaluate(tick, ego_s, ego_speed, data.speed_limit,
                                               people, sensor_degraded=degraded or (withheld and known is None))
        if not pedestrian.valid and not (degraded or withheld):
            return unknown(pedestrian.reason)
        self.candidates = draft
        emergency = occlusion.emergency or pedestrian.emergency
        if withheld:
            proof = hold.assessment
            cap = (proof.speed_cap if isinstance(proof, Assessment) and proof.tick == tick
                   and proof.all_outside and finite(proof.speed_cap) and 0 <= proof.speed_cap <= 1.
                   and pedestrian.valid else 0.)
            speed = min(cap, occlusion.v_allowed, pedestrian.v_allowed, float(data.speed_limit))
            if rules.data or emergency: speed = 0.
            prefix = 'FUSION_OBJECT_CONSTRAINT:' if isinstance(proof, Assessment) else 'FUSION_OBSERVATION_HOLD:'
            reason = prefix+(proof.reason+';'+hold.reason if isinstance(proof, Assessment) else hold.reason)
            return finish(RiskDecision(False, True, speed, emergency,
                'PEDESTRIAN_YIELD' if pedestrian.held_ids else None,
                pedestrian.critical_track_id, occlusion.critical_obstacle_id, reason))
        if degraded:
            return finish(RiskDecision(False, True, 0.0, emergency, None,
                pedestrian.critical_track_id, occlusion.critical_obstacle_id, 'SENSOR_DEGRADED'))
        speed = min(occlusion.v_allowed, pedestrian.v_allowed, float(data.speed_limit))
        if rules.data:
            speed = 0.0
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
        return finish(RiskDecision(True, True, speed, emergency, decision,
            pedestrian.critical_track_id, occlusion.critical_obstacle_id, reason))
