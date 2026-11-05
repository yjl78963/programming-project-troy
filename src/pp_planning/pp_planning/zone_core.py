"""Route-coordinate speed limits; no ROS, obstacle geometry or clock access."""

from dataclasses import dataclass
import math
from typing import Optional, Sequence


@dataclass(frozen=True)
class Zone:
    zone_type: int
    s_start: float
    s_end: float
    speed_limit: float


@dataclass(frozen=True)
class ZoneResult:
    valid: bool
    zone_type: Optional[int]
    speed_limit: float
    dist_to_next_zone: Optional[float]
    next_speed_limit: float
    requested_speed: float
    reason: str


def finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def region(s, zones, default_limit):
    active = [z for z in zones if z.s_start <= s < z.s_end]
    if not active:
        return 0, default_limit
    kinds = {z.zone_type for z in active}
    kind = 1 if 1 in kinds else (2 if 2 in kinds else 0)
    return kind, min(z.speed_limit for z in active)


def evaluate_zone(route_s: float, zones: Optional[Sequence[Zone]], *,
                  default_limit: float, decel: float, buffer_distance: float) -> ZoneResult:
    if (not finite(default_limit) or default_limit < 0 or not finite(decel) or decel <= 0
            or not finite(buffer_distance) or buffer_distance < 0):
        raise ValueError('invalid default_limit, decel or buffer_distance')

    def invalid(reason):
        return ZoneResult(False, None, 0.0, None, 0.0, 0.0, reason)

    if not finite(route_s) or route_s < 0:
        return invalid('INVALID_POSITION')
    if zones is None:
        return invalid('MAP_NOT_RECEIVED')
    if any(not isinstance(z, Zone) or type(z.zone_type) is not int
           or z.zone_type not in (0, 1, 2)
           or not finite(z.s_start) or not finite(z.s_end)
           or z.s_start < 0 or z.s_end <= z.s_start
           or not finite(z.speed_limit) or z.speed_limit < 0 for z in zones):
        return invalid('INVALID_MAP')

    kind, limit = region(route_s, zones, default_limit)
    boundaries = sorted({p for z in zones for p in (z.s_start, z.s_end) if p > route_s})
    previous = (kind, limit)
    transitions = []
    for boundary in boundaries:
        upcoming = region(boundary, zones, default_limit)
        if upcoming != previous:
            transitions.append((boundary, upcoming[1]))
        previous = upcoming
    distance = transitions[0][0] - route_s if transitions else None
    next_limit = transitions[0][1] if transitions else limit
    requested = limit
    for boundary, entry_limit in transitions:
        usable_distance = max(0.0, boundary - route_s - buffer_distance)
        cap = math.sqrt(entry_limit * entry_limit + 2.0 * decel * usable_distance)
        requested = min(requested, cap)
    reason = 'APPROACH_LOWER_LIMIT' if requested < limit else 'ZONE_LIMIT'
    return ZoneResult(True, kind, limit, distance, next_limit, requested, reason)
