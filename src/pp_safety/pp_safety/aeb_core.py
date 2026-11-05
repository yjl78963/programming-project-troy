"""Reactive person AEB prototype: straight, constant relative motion in base_link."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Person:
    track_id: int
    x: float
    y: float
    relative_vx: float | None
    relative_vy: float | None
    observed: bool = True
    reliable: bool = True


@dataclass(frozen=True)
class Policy:
    ttc_threshold: float = 1.5
    front_offset: float = 2.0
    rear_offset: float = 2.0
    ego_half_width: float = 1.0
    pedestrian_radius: float = 0.3
    lateral_margin: float = 0.2


@dataclass(frozen=True)
class Result:
    request_ready: bool
    inputs_complete: bool
    speed: float | None
    emergency: bool
    min_ttc: float | None
    critical_track_id: int | None
    reason: str
    source: str = 'aeb_baseline'


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def validate(policy):
    nonnegative = (policy.front_offset, policy.rear_offset, policy.pedestrian_radius, policy.lateral_margin)
    if (not finite(policy.ttc_threshold) or policy.ttc_threshold <= 0
            or not finite(policy.ego_half_width) or policy.ego_half_width <= 0
            or any(not finite(v) or v < 0 for v in nonnegative)
            or not finite(sum(nonnegative)+policy.ego_half_width)
            or policy.front_offset+policy.rear_offset <= 0):
        raise ValueError('INVALID_AEB_POLICY')


def interval(position, velocity, low, high):
    if velocity == 0:
        return (-math.inf, math.inf) if low <= position <= high else None
    a, b = (low-position)/velocity, (high-position)/velocity
    if not finite(a) or not finite(b):
        raise ValueError('NUMERIC_RANGE')
    return min(a, b), max(a, b)


def collision_time(person, policy):
    # Expanded rectangle: conservative box approximation for pedestrian radius.
    width = policy.ego_half_width+policy.pedestrian_radius+policy.lateral_margin
    along = interval(person.x, person.relative_vx,
                     -policy.rear_offset-policy.pedestrian_radius,
                     policy.front_offset+policy.pedestrian_radius)
    lateral = interval(person.y, person.relative_vy, -width, width)
    if along is None or lateral is None:
        return None
    enter, leave = max(0.0, along[0], lateral[0]), min(along[1], lateral[1])
    touches = enter <= leave or math.isclose(enter, leave, rel_tol=1e-12, abs_tol=1e-12)
    not_past = leave >= 0 or math.isclose(leave, 0.0, rel_tol=1e-12, abs_tol=1e-12)
    return enter if not_past and touches else None


def evaluate(people, speed_limit, *, frame_id, policy=Policy()):
    validate(policy)
    def unavailable(reason, ttc=None, identifier=None):
        return Result(False, False, None, False, ttc, identifier, reason)
    if frame_id != 'base_link':
        return unavailable('AEB_FRAME_UNCONFIRMED')
    if not finite(speed_limit) or speed_limit < 0:
        return unavailable('INVALID_SPEED_LIMIT')
    if people is None:
        return unavailable('OBJECTS_NOT_RECEIVED')
    if not isinstance(people, (tuple, list)) or len(people) > 64:
        return unavailable('INVALID_OBJECT_COLLECTION')
    ids, candidates, uncertain = set(), [], False
    for person in people:
        if (not isinstance(person, Person) or type(person.track_id) is not int
                or not 0 <= person.track_id < 2**32):
            uncertain = True
            continue
        if person.track_id in ids:
            uncertain = True
        ids.add(person.track_id)
        if (type(person.observed) is not bool or type(person.reliable) is not bool
                or not person.observed or not person.reliable
                or not all(finite(v) for v in (person.x, person.y, person.relative_vx, person.relative_vy))):
            uncertain = True
            continue
        try:
            ttc = collision_time(person, policy)
        except (ValueError, OverflowError):
            uncertain = True
            continue
        if ttc is not None:
            candidates.append((ttc, person.track_id))
    ttc, identifier = min(candidates) if candidates else (None, None)
    trigger = ttc is not None and (ttc <= policy.ttc_threshold or
        math.isclose(ttc, policy.ttc_threshold, rel_tol=1e-12, abs_tol=1e-12))
    if trigger:
        return Result(True, not uncertain, 0.0, True, ttc, identifier,
                      'AEB_TTC_WITH_UNCONFIRMED_INPUTS' if uncertain else 'AEB_TTC')
    if uncertain:
        return unavailable('PERSON_OBSERVATION_UNCONFIRMED', ttc, identifier)
    return Result(True, True, float(speed_limit), False, ttc, identifier,
                  'RECEIVED_EMPTY' if not people else 'NO_TTC_TRIGGER')
