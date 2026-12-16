"""Explicit presentation trial: last observed clearance, timed per ID in sim time."""
from dataclasses import replace
import math

from .pedestrian_core import PedestrianYield


class TimedObservationYield(PedestrianYield):
    def __init__(self, policy, *, rebind_distance=1., rebind_gap_s=.5,
                 rebind_residual=.35, rebind_velocity=1.):
        super().__init__(replace(policy, clear_frames=max(2, policy.clear_frames)))
        self.rebind_limits = (rebind_distance, rebind_gap_s, rebind_residual, rebind_velocity)
        if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
               for v in self.rebind_limits):
            raise ValueError('INVALID_REBIND_POLICY')
        self.observed_stamp = {}
        self.identity_anchor = {}
        self.first_seen = {}
        self.identity_evidence = []
        self.stamp_ns = None
        self.previous_stamp = None
        self.last_observed, self.origin_side, self.clear_since = {}, {}, {}
        self.released_ids = ()
        self.release_evidence = {}
        self.current_support_ids=set();self.support_history={};self.support_max_span=.25

    def interrupt_clearance(self):
        self.support_history.clear()
        self.identity_evidence = []
        self.clear_since.clear()
        self.previous_stamp = None
        self.released_ids = ()
        self.release_evidence = {}

    def supported_clearance(self,person,origin,stamp,band,continuous):
        identifier=person.track_id;p=self.policy
        if (identifier not in self.current_support_ids or not person.reliable or origin is None
                or person.lateral*origin>=-band-p.release_margin):
            self.support_history.pop(identifier,None);return False,None
        history=self.support_history.get(identifier,[]) if continuous else []
        history.append((stamp,person.s,person.lateral))
        history=history[-256:]
        while len(history)>1 and stamp-history[1][0]>=1_000_000_000:history.pop(0)
        self.support_history[identifier]=history
        elapsed=(stamp-history[0][0])/1e9
        if elapsed<1.:return False,None
        spread=max(math.hypot(s-history[0][1],lat-history[0][2]) for _,s,lat in history)
        if spread>self.support_max_span:return False,None
        if any(lat*origin>=-band-p.release_margin for _,_,lat in history):return False,None
        # Actual fresh trajectory bound supplements noisy single-frame derivatives;
        # it never overrides current intent, predicted entry or another held ID.
        entry=((abs(person.lateral)-band)/abs(person.v_lateral)
               if person.lateral*person.v_lateral<0 else math.inf)
        intends=(person.road_edge_distance is None or person.toward_road_speed is None
            or (person.road_edge_distance<=p.intent_distance and person.toward_road_speed>=p.intent_speed))
        velocity_bound=2*spread/elapsed
        clearance=min(abs(lat) for _,_,lat in history)-velocity_bound*p.prediction_horizon-band
        accepted=not intends and entry>p.prediction_horizon and clearance>0
        return accepted,dict(basis='CURRENT_LIDAR_TRAJECTORY_OPPOSITE_SIDE',elapsed_ns=int(elapsed*1e9),
            measured_spread=spread,measured_velocity_bound=velocity_bound,predicted_clearance=clearance)

    def invalidate_context(self):
        self.observed_stamp.clear()
        self.identity_anchor.clear()
        self.first_seen.clear()
        self.last_observed.clear()
        self.origin_side.clear()
        self.interrupt_clearance()

    def rebind(self, people, stamp):
        """Migrate only a unique, recent measured continuation; never infer clearance."""
        self.identity_evidence = []
        present = {p.track_id for p in people}
        fresh = [p for p in people if p.reliable and p.track_id not in self.identity_anchor
                 and 0 <= stamp-self.first_seen.get(p.track_id, stamp) <= self.rebind_limits[1]*1e9]
        edges = {}
        distance, gap, residual, velocity = self.rebind_limits
        for old in sorted(self.held.keys() - present):
            previous = self.identity_anchor.get(old)
            elapsed = (stamp-self.observed_stamp.get(old, stamp))/1e9
            matches = []
            if previous is not None and 0 < elapsed <= gap:
                for person in fresh:
                    if (self.first_seen.get(person.track_id, stamp) >= self.observed_stamp.get(old, stamp)
                            and math.hypot(person.s-previous.s, person.lateral-previous.lateral) <= distance
                            and min(math.hypot(person.s-previous.s-previous.v_s*elapsed,
                                               person.lateral-previous.lateral-previous.v_lateral*elapsed),
                                    math.hypot(person.s-previous.s-person.v_s*elapsed,
                                               person.lateral-previous.lateral-person.v_lateral*elapsed)) <= residual
                            # Finite-difference velocities inherit both position errors.
                            # Check displacement disagreement, with that uncertainty.
                            and math.hypot(person.v_s-previous.v_s, person.v_lateral-previous.v_lateral)*elapsed
                                <= velocity*elapsed+2*residual
                            and person.v_s*previous.v_s+person.v_lateral*previous.v_lateral >= 0):
                        matches.append(person.track_id)
            edges[old] = matches
        for old, matches in edges.items():
            unique = (len(matches) == 1 and sum(matches[0] in v for v in edges.values()) == 1)
            self.identity_evidence.append(dict(old_id=old, candidates=matches,
                basis='UNIQUE_MEASURED_CONTINUATION' if unique else 'AMBIGUOUS_OR_NO_CONTINUATION'))
            if not unique:
                continue
            new = matches[0]
            point = self.held.pop(old)
            self.held[new] = min(point, self.held.get(new, point))
            if old in self.origin_side:
                self.origin_side[new] = self.origin_side.pop(old)
            for mapping in (self.last_observed, self.observed_stamp, self.identity_anchor,
                            self.first_seen, self.clear_since, self.clear_counts):
                mapping.pop(old, None)
            # A new ID starts a new clearance interval, using its actual observation.
            self.clear_since.pop(new, None)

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
            self.support_history.clear()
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
        self.support_history={k:v for k,v in self.support_history.items()
            if k in self.current_support_ids and k in {p.track_id for p in people if p.reliable}}
        for person in people:
            self.first_seen.setdefault(person.track_id, stamp)
        if continuous:
            self.rebind(people, stamp)
        else:
            self.identity_evidence = []
        for person in people:
            if not person.reliable:
                self.last_observed.pop(person.track_id, None)
                self.clear_since.pop(person.track_id, None)
                continue
            self.last_observed[person.track_id] = person
            self.identity_anchor[person.track_id] = person
            self.observed_stamp[person.track_id] = stamp
            if person.track_id not in self.origin_side:
                side = person.lateral if abs(person.lateral) > .1 else -person.v_lateral
                if side:
                    self.origin_side[person.track_id] = math.copysign(1., side)
        policy, braking = self.policy, self.policy.braking
        band = max(policy.ego_half_width+.5,
                   policy.ego_half_width+policy.pedestrian_radius+policy.lateral_margin)
        supported_proofs={p.track_id:self.supported_clearance(p,self.origin_side.get(p.track_id),stamp,band,continuous)
            for p in people}
        released = []
        for identifier in tuple(self.held):
            person = self.last_observed.get(identifier)
            origin = self.origin_side.get(identifier)
            supported,support_evidence=supported_proofs.get(identifier,(False,None))
            opposite = (person is not None and origin is not None
                        and person.lateral*origin < -band
                        and (person.lateral*person.v_lateral >= 0
                             or (abs(person.v_lateral) <= policy.clear_speed
                                 and max(person.lateral*origin,
                                         (person.lateral+person.v_lateral*policy.prediction_horizon)*origin)
                                     < -band-policy.release_margin)))
            behind = (person is not None
                      and person.s+policy.pedestrian_radius < ego_s-braking.rear_offset-braking.pass_margin
                      and person.v_s <= ego_speed)
            if not (opposite or behind or supported):
                self.clear_since.pop(identifier, None)
                self.release_evidence[identifier] = dict(basis='NO_POSITIVE_CLEARANCE',elapsed_ns=0,
                                                        released=False)
                continue
            start = self.clear_since.setdefault(identifier, stamp)
            self.release_evidence[identifier] = dict(
                basis='OBSERVED_OPPOSITE_SIDE' if opposite else 'OBSERVED_BEHIND_EGO',
                elapsed_ns=stamp-start, released=False,
                observed_s=person.s, observed_lateral=person.lateral)
            if supported:self.release_evidence[identifier].update(support_evidence)
            if supported or stamp-start >= 1_000_000_000:
                released.append(identifier)
                self.release_evidence[identifier]['released'] = True
                del self.held[identifier]
                self.clear_counts.pop(identifier, None)
                self.clear_since.pop(identifier, None)
        # No extrapolation, expiry-based release or cross-ID clearance is used.
        keep = set(self.held) | {p.track_id for p in people}
        self.last_observed = {k:v for k,v in self.last_observed.items() if k in keep}
        self.origin_side = {k:v for k,v in self.origin_side.items() if k in keep}
        self.observed_stamp = {k:v for k,v in self.observed_stamp.items() if k in keep}
        self.identity_anchor = {k:v for k,v in self.identity_anchor.items() if k in keep}
        self.first_seen = {k:v for k,v in self.first_seen.items() if k in keep}
        if any(e['basis'] == 'UNIQUE_MEASURED_CONTINUATION' for e in self.identity_evidence):
            critical = min(self.held, key=lambda i:(self.held[i], i)) if self.held else None
            result = replace(result, held_ids=tuple(sorted(self.held)), critical_track_id=critical,
                             reason='PEDESTRIAN_YIELD' if not self.held.keys()-{p.track_id for p in people}
                             else 'TRACK_NOT_REOBSERVED')
            self.last_result = result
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
