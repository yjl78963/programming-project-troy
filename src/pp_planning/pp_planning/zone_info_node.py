"""Map-based ZoneInfo and speed requests; geometric candidates stay uncleared."""

import math
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Path
from pp_msgs.msg import ObstacleArray, Occlusion, SpeedRequest, ZoneInfo

from .occlusion_core import Box, evaluate_occlusions
from .zone_core import Zone, evaluate_zone, finite
from .zone_node import ZoneManager as SpeedManager


def route_points(msg):
    points = []
    for pose in msg.poses:
        p = pose.pose.position
        if pose.header.frame_id not in ('', 'map') or not all(finite(v) for v in (p.x, p.y, p.z)):
            raise ValueError('INVALID_ROUTE_POSE')
        points.append((p.x, p.y))
    return points


def obstacle_boxes(msg):
    boxes = []
    for obstacle in msg.obstacles:
        p, q, size = obstacle.pose.position, obstacle.pose.orientation, obstacle.size
        if (not all(finite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                         size.x, size.y, size.z))
                or min(size.x, size.y, size.z) <= 0):
            raise ValueError('INVALID_OBSTACLE_POSE_OR_SIZE')
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if not math.isfinite(norm) or abs(norm - 1.0) > 0.001:
            raise ValueError('INVALID_OBSTACLE_QUATERNION')
        x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
        if x == 0.0 and y == 0.0:
            yaw = math.atan2(2*w*z, 1-2*z*z)
            boxes.append(Box(obstacle.id, p.x, p.y, yaw, size.x, size.y))
        else:
            # The XY axis-aligned envelope contains all eight rotated 3D corners.
            row_x = (1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w))
            row_y = (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w))
            length = sum(abs(r)*v for r, v in zip(row_x, (size.x, size.y, size.z)))
            width = sum(abs(r)*v for r, v in zip(row_y, (size.x, size.y, size.z)))
            boxes.append(Box(obstacle.id, p.x, p.y, 0.0, length, width))
    return boxes


class ZoneInfoManager(SpeedManager):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        extra = dict(ego_half_width=1.0, occlusion_margin=0.0, occluder_source='map', occlusion_rear_buffer=0.0,ego_lateral_offset=0.0)
        for name, value in extra.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        if p('occluder_source') != 'map':
            raise ValueError('Only occluder_source=map is implemented')
        self.geometry = dict(ego_lateral_offset=p('ego_lateral_offset'),ego_half_width=p('ego_half_width'), margin=p('occlusion_margin'), rear_buffer=p('occlusion_rear_buffer'))
        evaluate_occlusions(((0, 0), (1, 0)), (), 0, **self.geometry)
        self.route_msg = self.obstacle_msg = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.info_pub = self.create_publisher(ZoneInfo, '/planning/zone_info', qos)
        self.create_subscription(Path, '/map/route', self.on_route, latched)
        self.create_subscription(ObstacleArray, '/map/static_obstacles', self.on_obstacles, latched)
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name in extra for p in params),
            reason='Restart zone_manager to change geometry configuration'))
        self.get_logger().info('map candidates enabled; waiting for route and obstacle map')

    def on_route(self, msg):
        self.route_msg = msg
        self.emit()

    def on_obstacles(self, msg):
        self.obstacle_msg = msg
        self.emit()

    def on_ego(self, msg):
        key = (msg.tick, self.stamp_ns(msg))
        if self.key is not None and key != self.key and (
                key[0] <= self.key[0] or key[1] < self.key[1]):
            self.route_msg = self.obstacle_msg = None
        super().on_ego(msg)

    def emit(self):
        if self.ego is None or self.sent == self.key:
            return
        if time.monotonic() - self.received >= self.timeout:
            self.reject('REPLY_DEADLINE')
            return
        for name, msg in (('ZONE_MAP', self.map_msg), ('ROUTE', self.route_msg),
                          ('OBSTACLE_MAP', self.obstacle_msg)):
            if msg is None:
                self.reject(name + '_NOT_RECEIVED')
                return
        ego = self.ego
        messages = (ego, self.map_msg, self.route_msg, self.obstacle_msg)
        if any(m.header.frame_id != 'map' for m in messages):
            self.reject('INVALID_FRAME')
            return
        if (self.stamp_ns(ego) <= 0 or any(not self.valid_stamp(m) or
                self.stamp_ns(m) > self.stamp_ns(ego) for m in messages)):
            self.reject('INVALID_OR_FUTURE_STAMP')
            return
        zones = tuple(Zone(z.type, z.s_start, z.s_end, z.speed_limit) for z in self.map_msg.zones)
        limits = evaluate_zone(ego.route_s, zones, **self.policy)
        if not limits.valid:
            self.reject(limits.reason)
            return
        try:
            geometry = evaluate_occlusions(route_points(self.route_msg),
                obstacle_boxes(self.obstacle_msg), ego.route_s, **self.geometry)
        except ValueError as error:
            self.reject(str(error))
            return
        if not geometry.valid:
            self.reject(geometry.reason)
            return
        info = ZoneInfo()
        info.header, info.tick = ego.header, ego.tick
        info.zone_type, info.speed_limit = limits.zone_type, float(limits.speed_limit)
        info.dist_to_next_zone = (float(limits.dist_to_next_zone)
                                 if limits.dist_to_next_zone is not None else math.inf)
        info.next_speed_limit = float(limits.next_speed_limit)
        for candidate in geometry.candidates:
            info.occlusions.append(Occlusion(obstacle_id=candidate.obstacle_id,
                s_start=float(candidate.s_start), s_end=float(candidate.s_end),
                lateral_gap=float(candidate.lateral_gap), cleared=False))
        request = SpeedRequest()
        request.header, request.tick, request.source = ego.header, ego.tick, 'zone'
        request.speed = 0.0 if geometry.blocked_ids else float(limits.requested_speed)
        request.emergency = False
        request.reason = ('MAP_CORRIDOR_BLOCKED' if geometry.blocked_ids else 'map:' + limits.reason)
        if time.monotonic() - self.received >= self.timeout:
            self.reject('REPLY_DEADLINE')
            return
        self.info_pub.publish(info)
        self.pub.publish(request)
        self.sent, self.last_reason = self.key, None


def main(args=None):
    rclpy.init(args=args)
    node = ZoneInfoManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
