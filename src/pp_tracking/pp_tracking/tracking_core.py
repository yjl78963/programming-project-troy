"""Conservative association and measured map velocity; no ROS or guessed geometry."""

from collections import Counter
from dataclasses import dataclass, replace
import math
from typing import Optional, Tuple

from .fusion_distance_core import finite


@dataclass(frozen=True)
class Observation:
    class_name: str
    position: tuple
    confidence: float
    num_points: int


@dataclass(frozen=True)
class Policy:
    position_gate: float
    max_speed: float
    min_dt: float
    max_dt: float
    max_gap_ticks: int
    max_gap_seconds: float
    min_confidence: float
    min_points: int
    max_tracks: int


@dataclass(frozen=True)
class Track:
    track_id: int
    class_name: str
    position: tuple
    velocity: Optional[Tuple[float, float, float]]
    age: int
    consecutive_hits: int
    observed: bool
    missed_ticks: int
    confidence: float
    num_points: int
    reliable: bool


@dataclass(frozen=True)
class Result:
    valid: bool
    tracks: tuple
    retired_ids: tuple
    reason: str


@dataclass(frozen=True)
class _State:
    track_id: int
    observation: Observation
    first_tick: int
    last_tick: int
    stamp_ns: int
    hits: int
    velocity: Optional[Tuple[float, float, float]]


class Tracker:
    def __init__(self, policy, *, first_track_id=1):
        p = policy
        if (not isinstance(p, Policy)
                or not finite(p.position_gate) or p.position_gate < 0
                or not all(finite(v) and v > 0 for v in
                           (p.max_speed, p.min_dt, p.max_dt, p.max_gap_seconds))
                or p.min_dt > p.max_dt or p.max_dt > p.max_gap_seconds
                or not finite(p.position_gate + p.max_speed*p.max_gap_seconds)
                or not finite(p.min_confidence) or not 0 <= p.min_confidence <= 1
                or any(type(v) is not int or v < 1 for v in
                       (p.max_gap_ticks, p.min_points, p.max_tracks))
                or type(first_track_id) is not int or not 1 <= first_track_id < 2**32):
            raise ValueError('INVALID_TRACKER_CONFIGURATION')
        self.policy, self.next_id = p, first_track_id
        self.reset()

    def reset(self):
        # Do not reuse IDs, even after an explicit reset in this process.
        self.states = {}
        self.last_key = self.last_payload = self.last_result = None
        self.needs_reset = self.poisoned = False

    def snapshots(self, tick, observed=()):
        return tuple(Track(s.track_id, s.observation.class_name, s.observation.position,
            s.velocity if s.track_id in observed else None, tick-s.first_tick+1, s.hits,
            s.track_id in observed, tick-s.last_tick,
            s.observation.confidence if s.track_id in observed else 0.0,
            s.observation.num_points if s.track_id in observed else 0,
            s.track_id in observed and s.velocity is not None and s.hits >= 2)
            for _, s in sorted(self.states.items()))

    def finish(self, key, payload, result):
        self.last_key, self.last_payload, self.last_result = key, payload, result
        return result

    def fail(self, reason, key=None, payload=None, *, needs_reset=False):
        self.states = {i: replace(s, hits=0, velocity=None) for i, s in self.states.items()}
        self.needs_reset = self.needs_reset or needs_reset
        tick = key[0] if key is not None else (self.last_key[0] if self.last_key else 0)
        result = Result(False, self.snapshots(tick), (), reason)
        if key is not None:
            return self.finish(key, payload, result)
        self.last_result = result
        return result

    @staticmethod
    def canonical(observations):
        if observations is None:
            raise ValueError('OBSERVATIONS_NOT_RECEIVED')
        values = []
        for obs in observations:
            if (not isinstance(obs, Observation) or not isinstance(obs.class_name, str)
                    or not obs.class_name or len(obs.position) != 3
                    or not all(finite(v) for v in obs.position)
                    or not finite(math.hypot(*obs.position))
                    or not finite(obs.confidence) or not 0 <= obs.confidence <= 1
                    or type(obs.num_points) is not int or not 0 <= obs.num_points < 2**32):
                raise ValueError('INVALID_OBSERVATION')
            values.append(replace(obs, position=tuple(float(v) for v in obs.position)))
        if len({(o.class_name, o.position) for o in values}) != len(values):
            raise ValueError('DUPLICATE_OBSERVATION')
        return tuple(sorted(values, key=lambda o: (o.class_name, o.position, o.confidence, o.num_points)))

    def update(self, tick, stamp_ns, observations, *, frame_id, position_reference):
        if (type(tick) is not int or not 0 <= tick < 2**64
                or type(stamp_ns) is not int or not 0 < stamp_ns < 2**63):
            return self.fail('INVALID_FRAME_KEY')
        key = (tick, stamp_ns)
        if self.needs_reset:
            return self.fail('SESSION_RESET_REQUIRED')
        if self.last_key and (tick < self.last_key[0] or stamp_ns < self.last_key[1]
                             or (tick == self.last_key[0] and stamp_ns != self.last_key[1])):
            return self.fail('NON_MONOTONIC_FRAME', needs_reset=True)
        try:
            if frame_id != 'map' or position_reference != 'bottom_center':
                raise ValueError('POSITION_PROVENANCE_UNCONFIRMED')
            values = self.canonical(observations)
            payload = (frame_id, position_reference, values)
            error = None
        except (TypeError, ValueError, AttributeError, OverflowError) as exc:
            values, payload, error = (), ('invalid', str(exc)), str(exc)
        if key == self.last_key:
            if not self.poisoned and payload == self.last_payload:
                return self.last_result
            self.poisoned = True
            return self.fail('DUPLICATE_FRAME_CHANGED')
        self.poisoned = False
        if error:
            return self.fail(error, key, payload)
        if self.last_key and stamp_ns == self.last_key[1]:
            return self.fail('CLOCK_NOT_ADVANCED', key, payload)
        p = self.policy
        active = {i: s for i, s in self.states.items()
                  if tick-s.last_tick <= p.max_gap_ticks
                  and (stamp_ns-s.stamp_ns)/1e9 <= p.max_gap_seconds}
        retired = tuple(sorted(self.states.keys()-active.keys()))
        # Geometric proximity after a missed tick is not positive re-identification.
        links = [[i for i, s in active.items() if s.last_tick == tick-1
                  and s.observation.class_name == o.class_name
                  and math.dist(o.position, s.observation.position)
                  <= p.position_gate + p.max_speed*(stamp_ns-s.stamp_ns)/1e9] for o in values]
        uses = Counter(i for candidates in links for i in candidates)
        if any(len(c) > 1 for c in links) or any(n > 1 for n in uses.values()):
            return self.fail('AMBIGUOUS_ASSOCIATION', key, payload)
        births = sum(not candidates for candidates in links)
        if len(active)+births > p.max_tracks:
            return self.fail('TRACK_CAPACITY_EXCEEDED', key, payload)
        if births and self.next_id+births > 2**32:
            return self.fail('TRACK_ID_EXHAUSTED', key, payload)
        if any(tick-s.first_tick+1 >= 2**32 for s in active.values()):
            return self.fail('TRACK_AGE_OVERFLOW', key, payload)
        draft = {i: replace(s, hits=0, velocity=None) for i, s in active.items()}
        next_id, observed = self.next_id, []
        for obs, candidates in zip(values, links):
            strong = obs.confidence >= p.min_confidence and obs.num_points >= p.min_points
            velocity, hits = None, 1 if strong else 0
            if candidates:
                track_id = candidates[0]
                old = active[track_id]
                first_tick = old.first_tick
                dt = (stamp_ns-old.stamp_ns)/1e9
                if strong and old.hits > 0 and tick == old.last_tick+1 and p.min_dt <= dt <= p.max_dt:
                    velocity = tuple((a-b)/dt for a, b in zip(obs.position, old.observation.position))
                    if finite(math.hypot(*velocity)) and math.hypot(*velocity) <= p.max_speed:
                        hits = old.hits+1
                    else:
                        velocity, hits = None, 0
            else:
                track_id, first_tick = next_id, tick
                next_id += 1
            draft[track_id] = _State(track_id, obs, first_tick, tick, stamp_ns, hits, velocity)
            observed.append(track_id)
        self.states, self.next_id = draft, next_id
        result = Result(True, self.snapshots(tick, observed), retired,
                        'TRACKED' if observed else 'RECEIVED_EMPTY')
        return self.finish(key, payload, result)
