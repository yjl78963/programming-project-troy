"""Opt-in LiDAR occluder candidates; route/zones remain map context, never obstacle GT."""
import hashlib
import json
import math
import time
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from rclpy.serialization import serialize_message
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from pp_msgs.msg import ZoneInfo, Occlusion, SpeedRequest
from tf2_ros import Buffer, TransformListener
from pp_tracking.fusion_ros_adapter import transform, xyz_points

from .zone_node import ZoneManager
from .zone_info_node import route_points
from .zone_core import Zone, evaluate_zone
from .lidar_occluder_core import LidarOccluders, project_points, exclude_ego_body


class LidarZoneInfoManager(ZoneManager):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        defaults = dict(occluder_source='lidar', lane_width=3.5, left_lanes=1, right_lanes=0,
                        ego_half_width=1., occlusion_margin=0., occlusion_rear_buffer=3.,lidar_sparse_recovery=False)
        for name, value in defaults.items(): self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        if p('occluder_source') != 'lidar': raise ValueError('LiDAR trial requires occluder_source=lidar')
        if p('occlusion_margin') != 0.: raise ValueError('LiDAR v1 requires occlusion_margin=0')
        self.detector = LidarOccluders(lane_width=p('lane_width'), left_lanes=p('left_lanes'),
            right_lanes=p('right_lanes'), ego_half_width=p('ego_half_width'), rear_buffer=p('occlusion_rear_buffer'),
            recovery=p('lidar_sparse_recovery'))
        self.route_msg = None; self.route_digest = None; self.clouds = {}; self.processed = None
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.destroy_publisher(self.pub)
        self.pub = self.create_publisher(SpeedRequest, '/planning/speed_requests', reliable)
        self.info_pub = self.create_publisher(ZoneInfo, '/planning/zone_info', reliable)
        self.status_pub = self.create_publisher(DiagnosticArray, '/planning/occluder_status', reliable)
        self.create_subscription(Path, '/map/route', self.on_route, latched)
        self.create_subscription(PointCloud2, '/ego/lidar/points', self.on_points,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.buffer = Buffer(node=self); self.listener = TransformListener(self.buffer, self, spin_thread=False)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.01, self.emit, clock=self.steady)
        self.add_on_set_parameters_callback(lambda values: SetParametersResult(
            successful=not any(p.name in defaults for p in values),
            reason='Restart zone_manager to change LiDAR geometry'))

    def on_route(self, msg):
        digest = hashlib.sha256(serialize_message(msg)).hexdigest()
        if digest != self.route_digest:
            self.detector.reset(); self.processed = None; self.route_digest = digest
        self.route_msg = msg
        self.emit()

    def on_points(self, msg):
        self.clouds.setdefault(self.stamp_ns(msg), msg)
        while len(self.clouds) > 8: del self.clouds[min(self.clouds)]
        self.emit()

    def on_ego(self, msg):
        key = msg.tick, self.stamp_ns(msg)
        if self.key and key != self.key and (key[0] <= self.key[0] or key[1] <= self.key[1]):
            self.detector.reset(); self.clouds.clear(); self.processed = None
        super().on_ego(msg)

    def report(self, reason, **values):
        if self.ego is None: return
        state = DiagnosticStatus(name='lidar_occluders', message=reason,
            level=DiagnosticStatus.OK if reason == 'PUBLISHED' else DiagnosticStatus.WARN,
            values=[KeyValue(key=k, value=str(v)) for k, v in
                    dict(tick=self.ego.tick, source='lidar', ground_model='FLAT_BASE_PLANE', **values).items()])
        self.status_pub.publish(DiagnosticArray(header=self.ego.header, status=[state]))

    def reject(self, reason):
        changed = getattr(self, 'last_reason', None) != reason
        super().reject(reason)
        if changed and hasattr(self, 'status_pub'): self.report(reason)

    def emit(self):
        if not hasattr(self, 'clouds') or self.ego is None or self.sent == self.key or self.processed == self.key:
            return
        try:
            ego = self.ego
            if time.monotonic()-self.received >= self.timeout: raise ValueError('REPLY_DEADLINE')
            if self.map_msg is None or self.route_msg is None: raise ValueError('MAP_OR_ROUTE_NOT_RECEIVED')
            if any(m.header.frame_id != 'map' or not self.valid_stamp(m) or
                   self.stamp_ns(m) > self.stamp_ns(ego) for m in (ego, self.map_msg, self.route_msg)):
                raise ValueError('INVALID_FRAME_OR_STAMP')
            if self.stamp_ns(ego) <= 0 or self.get_clock().now().nanoseconds < self.stamp_ns(ego):
                raise ValueError('CLOCK_NOT_READY')
            if self.get_clock().now().nanoseconds-self.stamp_ns(ego) > 300_000_000:
                raise ValueError('EGO_STAMP_DELAY')
            cloud = self.clouds.get(self.stamp_ns(ego))
            if cloud is None: raise ValueError('LIDAR_NOT_CURRENT')
            if cloud.header.frame_id != 'lidar_top' or not self.valid_stamp(cloud):
                raise ValueError('INVALID_LIDAR_HEADER')
            route = route_points(self.route_msg)
            ego_projection, _ = project_points(route, [[ego.pose.position.x, ego.pose.position.y, ego.pose.position.z]])
            if not math.isfinite(ego.route_s) or abs(ego_projection[0]-ego.route_s) > .5:
                raise ValueError('EGO_ROUTE_MISMATCH')
            zones = tuple(Zone(z.type, z.s_start, z.s_end, z.speed_limit) for z in self.map_msg.zones)
            limits = evaluate_zone(ego.route_s, zones, **self.policy)
            if not limits.valid: raise ValueError(limits.reason)
            raw = self.buffer.lookup_transform('base_link', 'lidar_top', Time.from_msg(ego.header.stamp)).transform
            lidar_to_base = transform('lidar_top', 'base_link', raw.translation, raw.rotation)
            base_to_map = transform('base_link', 'map', ego.pose.position, ego.pose.orientation)
            points = np.asarray(xyz_points(cloud, 100000), dtype=float)
            if points.size == 0: raise ValueError('EMPTY_LIDAR_UNUSABLE')
            points = points @ np.asarray(lidar_to_base.rotation).T + lidar_to_base.translation
            points,ego_removed=exclude_ego_body(points)
            filtered_empty=not len(points) and ego_removed>0
            points = points @ np.asarray(base_to_map.rotation).T + base_to_map.translation
            result = self.detector.update(int(ego.tick), self.stamp_ns(ego), route, points,
                                          ego.route_s, ego.pose.position.z,filtered_empty=filtered_empty)
            self.processed = self.key
            if not result['ready'] and not self.detector.recovery:
                # A known stop request, without an invented empty ZoneInfo. Risk remains
                # unknown until stationarity is confirmed; response grace can hold it.
                self.pub.publish(SpeedRequest(header=ego.header, tick=ego.tick, source='zone',
                    speed=0., emergency=False, reason='LIDAR_STATIONARITY_PENDING'))
                self.report('LIDAR_STATIONARITY_PENDING', clusters=result['cluster_count'],
                            pending=result['pending_count'],ego_points_removed=ego_removed); return
            info = ZoneInfo(header=ego.header, tick=ego.tick, zone_type=limits.zone_type,
                speed_limit=float(limits.speed_limit), next_speed_limit=float(limits.next_speed_limit),
                dist_to_next_zone=float(limits.dist_to_next_zone) if limits.dist_to_next_zone is not None else math.inf)
            candidates=(*result['candidates'],*result['provisional_candidates'])
            for candidate in candidates:
                info.occlusions.append(Occlusion(obstacle_id=candidate.obstacle_id,
                    s_start=candidate.s_start, s_end=candidate.s_end,
                    lateral_gap=candidate.lateral_gap, cleared=False))
            blocked = any(c.lateral_gap == 0 for c in candidates)
            request = SpeedRequest(header=ego.header, tick=ego.tick, source='zone',
                speed=0. if blocked else float(limits.requested_speed), emergency=False,
                reason='LIDAR_CORRIDOR_BLOCKED' if blocked else 'lidar:'+limits.reason)
            if time.monotonic()-self.received >= self.timeout: raise ValueError('REPLY_DEADLINE')
            self.info_pub.publish(info); self.pub.publish(request); self.sent = self.key
            self.report('PUBLISHED', candidates=json.dumps([dict(id=c.obstacle_id, s_start=c.s_start,
                s_end=c.s_end, lateral_gap=c.lateral_gap,
                stationary_confirmed=c in result['candidates']) for c in candidates]),
                filtered_points=result['filtered_points'],pending=result['pending_count'],
                sparse_recovery=self.detector.recovery,assumed_minimum_length=6. if self.detector.recovery else 0.,
                ego_points_removed=ego_removed,ego_mask_frame='base_link',ego_mask_x='[-2.6,2.6]',ego_mask_abs_y=1.2)
        except Exception as error:
            self.reject(type(error).__name__+':'+str(error))


def main(args=None):
    rclpy.init(args=args); node = None
    try:
        node = LidarZoneInfoManager(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
