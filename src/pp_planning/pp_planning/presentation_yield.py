"""Explicit presentation trial: last observed clearance, timed per ID in sim time."""
from dataclasses import replace
import math

from .pedestrian_core import PedestrianYield


class TimedObservationYield(PedestrianYield):
    def __init__(self, policy):
        super().__init__(replace(policy, clear_frames=max(2, policy.clear_frames)))
        self.stamp_ns = None
        self.previous_stamp = None
        self.last_observed, self.origin_side, self.clear_since = {}, {}, {}
        self.released_ids = ()
        self.release_evidence = {}

    def interrupt_clearance(self):
        self.clear_since.clear()
        self.previous_stamp = None
        self.released_ids = ()
        self.release_evidence = {}

    def invalidate_context(self):
        self.last_observed.clear()
        self.origin_side.clear()
        self.interrupt_clearance()

    def evaluate(self, tick, ego_s, ego_speed, speed_limit, observations, *, sensor_degraded=False):
        if type(tick) is not int or not 0 <= tick < 2**64:
            self.interrupt_clearance()
            return super().evaluate(tick, ego_s, ego_speed, speed_limit, observations,
                                    sensor_degraded=sensor_degraded)
        if self.last_tick is not None and tick <= self.last_tick:
            if tick < self.last_tick:
                self.interrupt_clearance()
            return super().evaluate(tick, ego_s, ego_speed, speed_limit, observations,
                                    sensor_degraded=sensor_degraded)
        stamp = self.stamp_ns
        continuous = (type(stamp) is int and stamp > 0 and type(self.previous_stamp) is int
                      and 0 < stamp-self.previous_stamp <= 250_000_000
                      and self.last_tick is not None and tick == self.last_tick+1)
        if not continuous:
            self.clear_since.clear()
        self.previous_stamp = stamp
        self.released_ids = ()
        self.release_evidence = {}
        # Materialize a valid one-shot iterable once for both the base and trial.
        if observations is not None:
            try:
                observations = tuple(observations)
            except TypeError:
                observations = object()  # Preserve invalid input even if a generator closed.
        # All positive release in this trial uses elapsed sim time, including when
        # the person remains visible; the legacy two-frame counter cannot release.
        self.clear_counts.clear()
        result = super().evaluate(tick, ego_s, ego_speed, speed_limit, observations,
                                  sensor_degraded=sensor_degraded)
        if not result.valid or sensor_degraded or type(stamp) is not int or stamp <= 0:
            self.interrupt_clearance()
            return result
        people = observations
        for person in people:
            if not person.reliable:
                self.last_observed.pop(person.track_id, None)
                self.clear_since.pop(person.track_id, None)
                continue
            self.last_observed[person.track_id] = person
            if person.track_id not in self.origin_side:
                side = person.lateral if abs(person.lateral) > .1 else -person.v_lateral
                if side:
                    self.origin_side[person.track_id] = math.copysign(1., side)
        policy, braking = self.policy, self.policy.braking
        band = max(policy.ego_half_width+.5,
                   policy.ego_half_width+policy.pedestrian_radius+policy.lateral_margin)
        released = []
        for identifier in tuple(self.held):
            person = self.last_observed.get(identifier)
            origin = self.origin_side.get(identifier)
            opposite = (person is not None and origin is not None
                        and person.lateral*origin < -band
                        and person.lateral*person.v_lateral >= 0)
            behind = (person is not None
                      and person.s+policy.pedestrian_radius < ego_s-braking.rear_offset-braking.pass_margin
                      and person.v_s <= ego_speed)
            if not (opposite or behind):
                self.clear_since.pop(identifier, None)
                self.release_evidence[identifier] = dict(basis='NO_POSITIVE_CLEARANCE',elapsed_ns=0,
                                                        released=False)
                continue
            start = self.clear_since.setdefault(identifier, stamp)
            self.release_evidence[identifier] = dict(
                basis='OBSERVED_OPPOSITE_SIDE' if opposite else 'OBSERVED_BEHIND_EGO',
                elapsed_ns=stamp-start, released=False,
                observed_s=person.s, observed_lateral=person.lateral)
            if stamp-start >= 1_000_000_000:
                released.append(identifier)
                self.release_evidence[identifier]['released'] = True
                del self.held[identifier]
                self.clear_counts.pop(identifier, None)
                self.clear_since.pop(identifier, None)
        # No extrapolation, expiry-based release or cross-ID clearance is used.
        keep = set(self.held) | {p.track_id for p in people}
        self.last_observed = {k:v for k,v in self.last_observed.items() if k in keep}
        self.origin_side = {k:v for k,v in self.origin_side.items() if k in keep}
        if released:
            stopping = ego_speed*braking.reaction_time + ego_speed**2/(2*braking.a_brake)
            emergency = ego_speed > 0 and any(
                s-ego_s-braking.front_offset-braking.stop_margin < stopping for s in self.held.values())
            critical = min(self.held, key=lambda i:(self.held[i],i)) if self.held else None
            self.released_ids = tuple(sorted(released))
            remaining = {p.track_id:p for p in people if p.track_id in self.held}
            reason = ('LAST_OBSERVATION_CLEARED' if not self.held else
                      'TRACK_NOT_REOBSERVED' if self.held.keys()-remaining.keys() else
                      'OBSERVATION_UNCERTAIN' if any(not p.reliable for p in remaining.values()) else
                      'INTENT_UNKNOWN' if any(p.road_edge_distance is None or p.toward_road_speed is None
                                              for p in remaining.values()) else 'PEDESTRIAN_YIELD')
            result = replace(result, v_allowed=0. if self.held else float(speed_limit),
                             held_ids=tuple(sorted(self.held)),critical_track_id=critical,emergency=emergency,
                             reason=reason)
            self.last_result = result
        return result
