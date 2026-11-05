"""Occlusion stopping component. No ROS, visible-pedestrian or crosswalk decisions."""

from dataclasses import dataclass
import math
from typing import Optional

from .occlusion_core import Candidate
from .zone_core import finite


@dataclass(frozen=True)
class RiskPolicy:
    a_brake: float
    reaction_time: float
    stop_margin: float
    front_offset: float
    rear_offset: float
    pedestrian_speed: float
    pass_margin: float


@dataclass(frozen=True)
class OcclusionRisk:
    valid: bool
    v_allowed: float
    stop_cap: Optional[float]
    stoppable_now: bool
    pass_first_now: bool
    emergency: bool
    critical_obstacle_id: Optional[int]
    reason: str


def stopping_cap(distance, a_brake, reaction_time):
    """Solve v*t + v*v/(2*a) <= distance without subtractive cancellation."""
    if distance <= 0:
        return 0.0
    delay = a_brake * reaction_time
    term = 2.0 * a_brake * distance
    if not finite(delay) or not finite(term):
        raise ValueError('NUMERIC_RANGE')
    return term / (math.hypot(delay, math.sqrt(term)) + delay)


def pass_first_possible(clear_distance, speed, gap, pedestrian_speed):
    """Constant-current-speed diagnostic only; strict inequality from README."""
    return speed > 0 and gap > 0 and clear_distance / speed < gap / pedestrian_speed


def evaluate_occlusion_risk(ego_s, ego_speed, speed_limit, occlusions, *, policy):
    positive = (policy.a_brake, policy.pedestrian_speed)
    nonnegative = (policy.reaction_time, policy.stop_margin, policy.front_offset,
                   policy.rear_offset, policy.pass_margin)
    if (any(not finite(v) or v <= 0 for v in positive)
            or any(not finite(v) or v < 0 for v in nonnegative)):
        raise ValueError('invalid risk policy')

    def invalid(reason):
        return OcclusionRisk(False, 0.0, None, False, False, True, None, reason)

    if any(not finite(v) or v < 0 for v in (ego_s, ego_speed, speed_limit)):
        return invalid('INVALID_EGO_OR_LIMIT')
    if occlusions is None:
        return invalid('ZONE_INFO_NOT_RECEIVED')
    try:
        items = tuple(occlusions)
    except TypeError:
        return invalid('INVALID_OCCLUSIONS')
    if any(not isinstance(c, Candidate) or type(c.obstacle_id) is not int
           or not 0 <= c.obstacle_id < 2**32 or type(c.cleared) is not bool
           or not all(finite(v) for v in (c.s_start, c.s_end, c.lateral_gap))
           or not 0 <= c.s_start <= c.s_end or c.lateral_gap < 0 for c in items):
        return invalid('INVALID_OCCLUSIONS')

    bounds, stoppable, passable = [], True, True
    for c in items:
        if c.cleared or ego_s - policy.rear_offset - policy.pass_margin > c.s_end:
            continue
        # Possible corridor occupancy requires stopping before the footprint starts.
        stop_point = c.s_start if c.lateral_gap == 0 else c.s_end
        usable = stop_point - ego_s - policy.front_offset - policy.stop_margin
        clear_distance = c.s_end - ego_s + policy.rear_offset + policy.pass_margin
        if not all(finite(v) for v in (usable, clear_distance)):
            return invalid('NUMERIC_RANGE')
        try:
            cap = stopping_cap(max(0.0, usable), policy.a_brake, policy.reaction_time)
        except ValueError:
            return invalid('NUMERIC_RANGE')
        if not finite(cap):
            return invalid('NUMERIC_RANGE')
        stoppable = stoppable and usable >= 0 and ego_speed <= cap
        passable = passable and pass_first_possible(
            clear_distance, ego_speed, c.lateral_gap, policy.pedestrian_speed)
        bounds.append((cap, stop_point, c.obstacle_id))
    if not bounds:
        return OcclusionRisk(True, float(speed_limit), None, True, False,
                             False, None, 'NO_OCCLUSION_RESTRICTION')
    cap, _, critical = min(bounds)
    emergency = not stoppable and ego_speed > 0
    allowed = 0.0 if emergency else min(float(speed_limit), cap)
    reason = 'OCCLUSION_STOP_BOUND' if stoppable else 'STOPPING_ENVELOPE_EXCEEDED'
    return OcclusionRisk(True, allowed, cap, stoppable, passable, emergency, critical, reason)
