"""ROS-to-core conversion. No GT data and no guessed road/crosswalk context."""

import math

from .occlusion_core import Candidate
from .pedestrian_core import Pedestrian
from .risk_integration import Frame, ZoneData
from .zone_core import finite
from .zone_info_node import route_points


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def header(msg, ego=None):
    if (msg.header.frame_id != 'map' or msg.header.stamp.sec < 0
            or not 0 <= msg.header.stamp.nanosec < 1_000_000_000):
        raise ValueError('INVALID_HEADER')
    if ego is not None and (msg.tick != ego.tick or stamp_ns(msg) != stamp_ns(ego)):
        raise ValueError('TICK_OR_STAMP_MISMATCH')


class RouteProjector:
    def __init__(self, msg):
        header(msg)
        points = route_points(msg)
        self.msg, self.segments, offset = msg, [], 0.0
        for a, b in zip(points, points[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length = math.hypot(dx, dy)
            if not finite(length) or length <= 1e-6:
                raise ValueError('INVALID_ROUTE')
            self.segments.append((a[0], a[1], dx/length, dy/length, length, offset))
            offset += length
        if not self.segments or not finite(offset):
            raise ValueError('INVALID_ROUTE')

    def project(self, position, velocity):
        if not all(finite(v) for v in (position.x, position.y, position.z,
                                       velocity.x, velocity.y, velocity.z)):
            raise ValueError('INVALID_OBJECT_GEOMETRY')
        choices = []
        for i, (x, y, tx, ty, length, offset) in enumerate(self.segments):
            raw = (position.x-x)*tx + (position.y-y)*ty
            along = max(0.0, min(length, raw))
            distance = math.hypot(position.x-x-along*tx, position.y-y-along*ty)
            choices.append((distance, offset+along, i, raw))
        choices.sort()
        best = choices[0]
        if any(abs(d-best[0]) <= 0.01 and abs(s-best[1]) > 1.0 for d, s, _, _ in choices[1:]):
            raise ValueError('AMBIGUOUS_ROUTE_PROJECTION')
        _, _, i, raw = best
        x, y, tx, ty, length, offset = self.segments[i]
        along = max(0.0, min(length, raw))
        if (i == 0 and raw < 0) or (i == len(self.segments)-1 and raw > length):
            along = raw
        lateral = -(position.x-x)*ty + (position.y-y)*tx
        return offset+along, lateral, velocity.x*tx+velocity.y*ty, -velocity.x*ty+velocity.y*tx


def zone_frame(msg, ego, coverage):
    header(msg, ego)
    if msg.zone_type not in (0, 1, 2):
        raise ValueError('INVALID_ZONE_TYPE')
    candidates = tuple(Candidate(c.obstacle_id, c.s_start, c.s_end, c.lateral_gap, c.cleared)
                       for c in msg.occlusions)
    return Frame(ego.tick, ZoneData(msg.speed_limit, candidates, coverage), True)


def sensor_frame(msg, ego):
    header(msg, ego)
    sensors = {s.name: s for s in msg.sensors}
    if (not msg.ego_state_ok or len(sensors) != len(msg.sensors)
            or not all(n in sensors for n in ('camera_front', 'lidar_top'))
            or any(not finite(s.delay) or s.delay < 0 for s in msg.sensors)):
        raise ValueError('INVALID_HEALTH')
    return Frame(ego.tick, any(not s.ok or s.ticks_since_last > 0 for s in sensors.values()), True)


def object_frame(msg, ego, route, *, min_confidence, min_points, min_age, road_provider=None,ego_lateral_offset=0.):
    header(msg, ego)
    ids, people = set(), []
    known_classes = ('person', 'car', 'bus', 'truck', 'bicycle', 'motorcycle', 'sports ball')
    for obj in msg.objects:
        if (obj.track_id in ids or obj.class_name not in known_classes
                or not finite(obj.confidence) or not 0 <= obj.confidence <= 1
                or not finite(obj.distance) or obj.distance < 0):
            raise ValueError('INVALID_OBJECT_METADATA')
        ids.add(obj.track_id)
        if obj.class_name != 'person':
            continue
        s, lateral, vs, vl = route.project(obj.position, obj.velocity)
        reliable = (obj.confidence >= min_confidence and obj.num_points >= min_points
                    and obj.age >= min_age)
        edge, toward = road_provider(obj, ego) if road_provider is not None else (None, None)
        people.append(Pedestrian(obj.track_id, s, lateral-ego_lateral_offset, vs, vl, reliable, edge, toward))
    return Frame(ego.tick, tuple(people), True)
