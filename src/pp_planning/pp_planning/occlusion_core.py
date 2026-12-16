"""Conservative 2D map candidates, not camera visibility or a ray-shadow model."""

from dataclasses import dataclass
import math
from typing import Tuple

from .zone_core import finite


@dataclass(frozen=True)
class Box:
    obstacle_id: int
    x: float
    y: float
    yaw: float
    length: float
    width: float


@dataclass(frozen=True)
class Candidate:
    obstacle_id: int
    s_start: float
    s_end: float
    lateral_gap: float
    cleared: bool = False


@dataclass(frozen=True)
class OcclusionResult:
    valid: bool
    candidates: Tuple[Candidate, ...]
    blocked_ids: Tuple[int, ...]
    reason: str
    source: str = 'map'


def evaluate_occlusions(route, obstacles, ego_s, *, ego_half_width, margin, rear_buffer=0.0,ego_lateral_offset=0.0):
    if not finite(ego_half_width) or ego_half_width <= 0 or not finite(margin) or margin < 0:
        raise ValueError('ego_half_width must be positive; margin must be nonnegative')

    if not finite(ego_lateral_offset):raise ValueError('INVALID_EGO_LATERAL_OFFSET')
    # REAR_COVERAGE_SUPPORT
    if not finite(rear_buffer) or rear_buffer < 0:
        raise ValueError('invalid rear_buffer')

    def invalid(reason):
        return OcclusionResult(False, (), (), reason)

    if route is None:
        return invalid('ROUTE_NOT_RECEIVED')
    try:
        points = tuple(tuple(p) for p in route)
    except TypeError:
        return invalid('INVALID_ROUTE')
    if len(points) < 2 or any(len(p) != 2 or not all(finite(v) for v in p) for p in points):
        return invalid('INVALID_ROUTE')
    segments, total = [], 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        length = math.hypot(x1 - x0, y1 - y0)
        if not finite(length) or length <= 1e-6 or not finite(total + length):
            return invalid('INVALID_ROUTE')
        segments.append((x0, y0, (x1 - x0) / length, (y1 - y0) / length, length, total))
        total += length
    if not finite(ego_s) or not 0 <= ego_s <= total:
        return invalid('INVALID_POSITION')
    if obstacles is None:
        return invalid('OBSTACLES_NOT_RECEIVED')
    try:
        boxes = tuple(obstacles)
    except TypeError:
        return invalid('INVALID_OBSTACLES')
    if any(not isinstance(b, Box) or type(b.obstacle_id) is not int
           or not 0 <= b.obstacle_id < 2**32
           or not all(finite(v) for v in (b.x, b.y, b.yaw, b.length, b.width))
           or b.length <= 0 or b.width <= 0 for b in boxes):
        return invalid('INVALID_OBSTACLES')
    if len({b.obstacle_id for b in boxes}) != len(boxes):
        return invalid('DUPLICATE_OBSTACLE_ID')

    candidates = []
    for box in boxes:
        pieces = []
        for x0, y0, tx, ty, length, offset in segments:
            dx, dy = box.x - x0, box.y - y0
            center_s, center_l = dx * tx + dy * ty, -dx * ty + dy * tx
            relative = box.yaw - math.atan2(ty, tx)
            c, s = abs(math.cos(relative)), abs(math.sin(relative))
            half_s = c * box.length / 2 + s * box.width / 2 + margin
            half_l = s * box.length / 2 + c * box.width / 2 + margin
            low_s, high_s = center_s - half_s, center_s + half_s
            gap = max(0.0, abs(center_l-ego_lateral_offset) - half_l - ego_half_width)
            if not all(finite(v) for v in (center_s, center_l, half_s, half_l, low_s, high_s, gap)):
                return invalid('INVALID_GEOMETRY')
            if high_s < 0 or low_s > length:
                continue
            start, end = offset + max(0.0, low_s), offset + min(length, high_s)
            if end < ego_s - rear_buffer:
                continue
            pieces.append(Candidate(box.obstacle_id, start, end, gap))
        merged = []
        for piece in sorted(pieces, key=lambda p: (p.s_start, p.s_end)):
            if merged and piece.s_start <= merged[-1].s_end + 1e-9:
                previous = merged[-1]
                merged[-1] = Candidate(box.obstacle_id, previous.s_start,
                                       max(previous.s_end, piece.s_end),
                                       min(previous.lateral_gap, piece.lateral_gap))
            else:
                merged.append(piece)
        candidates.extend(merged)
    candidates.sort(key=lambda p: (p.s_start, p.s_end, p.obstacle_id))
    blocked = tuple(sorted({p.obstacle_id for p in candidates if p.lateral_gap == 0.0}))
    reason = 'CANDIDATES' if candidates else ('EMPTY_MAP' if not boxes else 'NO_CANDIDATE')
    return OcclusionResult(True, tuple(candidates), blocked, reason)
