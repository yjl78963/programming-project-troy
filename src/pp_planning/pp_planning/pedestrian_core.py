"""Conservative visible-person yielding with positive-evidence release; no ROS."""

from dataclasses import dataclass
from typing import Optional, Tuple

from .risk_core import RiskPolicy, evaluate_occlusion_risk
from .zone_core import finite


@dataclass(frozen=True)
class Pedestrian:
    track_id: int
    s: float
    lateral: float
    v_s: float
    v_lateral: float
    reliable: bool
    road_edge_distance: Optional[float] = None
    toward_road_speed: Optional[float] = None


@dataclass(frozen=True)
class PedestrianPolicy:
    braking: RiskPolicy
    ego_half_width: float
    pedestrian_radius: float
    lateral_margin: float
    prediction_horizon: float
    yield_distance: float
    release_margin: float
    clear_speed: float
    clear_frames: int
    intent_distance: float
    intent_speed: float


@dataclass(frozen=True)
class PedestrianRisk:
    valid: bool
    v_allowed: float
    emergency: bool
    held_ids: Tuple[int, ...]
    critical_track_id: Optional[int]
    entry_time: Optional[float]
    reason: str


class PedestrianYield:
    def __init__(self, policy):
        evaluate_occlusion_risk(0, 0, 0, (), policy=policy.braking)
        positive = (policy.ego_half_width, policy.pedestrian_radius, policy.prediction_horizon,
                    policy.yield_distance, policy.clear_speed)
        nonnegative = (policy.lateral_margin, policy.release_margin,
                       policy.intent_distance, policy.intent_speed)
        if (any(not finite(v) or v <= 0 for v in positive)
                or any(not finite(v) or v < 0 for v in nonnegative)
                or type(policy.clear_frames) is not int or policy.clear_frames < 1):
            raise ValueError('invalid pedestrian policy')
        self.policy = policy
        self.held, self.clear_counts = {}, {}
        self.last_tick = self.last_result = None

    def evaluate(self, tick, ego_s, ego_speed, speed_limit, observations, *, sensor_degraded=False):
        def result(valid, reason, emergency, entry=None):
            critical = min(self.held, key=lambda i: (self.held[i], i)) if self.held else None
            value = PedestrianRisk(valid, 0.0 if self.held or not valid else float(speed_limit),
                                   emergency, tuple(sorted(self.held)), critical, entry, reason)
            self.last_tick, self.last_result = tick, value
            return value

        def invalid(reason, emergency=True):
            self.clear_counts.clear()
            return result(False, reason, emergency)

        if type(tick) is not int or not 0 <= tick < 2**64:
            return PedestrianRisk(False, 0.0, True, tuple(sorted(self.held)), None, None, 'INVALID_TICK')
        if self.last_tick is not None and tick <= self.last_tick:
            if tick == self.last_tick:
                return self.last_result
            return PedestrianRisk(False, 0.0, True, tuple(sorted(self.held)), None, None,
                                  'NON_MONOTONIC_TICK')
        if self.last_tick is not None and tick != self.last_tick + 1:
            self.clear_counts.clear()
        if (any(not finite(v) or v < 0 for v in (ego_s, ego_speed, speed_limit))
                or type(sensor_degraded) is not bool):
            return invalid('INVALID_EGO_OR_STATUS')
        p, b = self.policy, self.policy.braking
        stopping_distance = ego_speed * b.reaction_time + ego_speed * ego_speed / (2 * b.a_brake)
        if not finite(stopping_distance):
            return invalid('NUMERIC_RANGE')

        def emergency_now():
            return ego_speed > 0 and any(
                point - ego_s - b.front_offset - b.stop_margin < stopping_distance
                for point in self.held.values())

        if observations is None:
            return invalid('SENSOR_UNAVAILABLE' if sensor_degraded else 'OBJECTS_NOT_RECEIVED',
                           not sensor_degraded or emergency_now())
        try:
            people = tuple(observations)
        except TypeError:
            return invalid('INVALID_OBJECTS')
        if any(not isinstance(o, Pedestrian) or type(o.track_id) is not int
               or not 0 <= o.track_id < 2**32 or type(o.reliable) is not bool
               or not all(finite(v) for v in (o.s, o.lateral, o.v_s, o.v_lateral))
               or (o.road_edge_distance is not None and
                   (not finite(o.road_edge_distance) or o.road_edge_distance < 0))
               or (o.toward_road_speed is not None and not finite(o.toward_road_speed))
               for o in people):
            return invalid('INVALID_OBJECTS')
        if len({o.track_id for o in people}) != len(people):
            return invalid('DUPLICATE_TRACK_ID')
        if any(not finite(o.s + o.v_s * p.prediction_horizon) for o in people):
            return invalid('NUMERIC_RANGE')

        band = p.ego_half_width + p.pedestrian_radius + p.lateral_margin
        seen, entries = set(), []
        uncertain = intent_unknown = False
        for o in people:
            seen.add(o.track_id)
            future_s = o.s + o.v_s * p.prediction_horizon
            behind = max(o.s, future_s) + p.pedestrian_radius < ego_s - b.rear_offset - b.pass_margin
            far = min(o.s, future_s) - p.pedestrian_radius > ego_s + p.yield_distance
            if (behind or far) and o.track_id not in self.held and o.reliable:
                continue
            occupied = abs(o.lateral) <= band
            entry = 0.0 if occupied else None
            if not occupied and o.lateral * o.v_lateral < 0:
                entry = (abs(o.lateral) - band) / abs(o.v_lateral)
            unknown = o.road_edge_distance is None or o.toward_road_speed is None
            intends = unknown or (o.road_edge_distance <= p.intent_distance
                                  and o.toward_road_speed >= p.intent_speed)
            clear = (o.reliable and not intends and abs(o.lateral) >= band + p.release_margin
                     and o.lateral * o.v_lateral > 0 and abs(o.v_lateral) >= p.clear_speed)
            if o.track_id in self.held:
                self.clear_counts[o.track_id] = self.clear_counts.get(o.track_id, 0) + 1 if clear else 0
                if self.clear_counts[o.track_id] >= p.clear_frames:
                    del self.held[o.track_id]
                    self.clear_counts.pop(o.track_id, None)
                    continue
            hazard = not o.reliable or occupied or intends or (
                entry is not None and entry <= p.prediction_horizon)
            if hazard or o.track_id in self.held:
                point = o.s - p.pedestrian_radius
                self.held[o.track_id] = min(self.held.get(o.track_id, point), point)
                uncertain = uncertain or not o.reliable
                intent_unknown = intent_unknown or unknown
                if entry is not None:
                    entries.append(entry)
        for track_id in self.held.keys() - seen:
            self.clear_counts[track_id] = 0
        missing = bool(self.held.keys() - seen)
        reason = ('TRACK_NOT_REOBSERVED' if missing else 'OBSERVATION_UNCERTAIN' if uncertain
                  else 'INTENT_UNKNOWN' if intent_unknown else 'PEDESTRIAN_YIELD')
        if not self.held:
            reason = 'NO_VISIBLE_PEDESTRIAN_RESTRICTION'
        return result(True, reason, emergency_now(), min(entries) if entries else None)
