"""Speed-request part of ZoneManager. ZoneInfo/occlusions are a later step."""

import math
from pp_tracking.pipeline_timing import measure
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from pp_msgs.msg import EgoState, SpeedRequest, ZoneMap

from .zone_core import Zone, evaluate_zone


class ZoneManager(Node):
    def __init__(self, **kwargs):
        super().__init__('zone_manager', **kwargs)
        defaults = dict(default_limit=12.0, decel=2.0, buffer_distance=2.0,
                        reply_timeout=0.8)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.policy = {name: self.get_parameter(name).value for name in defaults}
        self.timeout = self.policy.pop('reply_timeout')
        if not math.isfinite(self.timeout) or not 0 < self.timeout < 1.0:
            raise ValueError('reply_timeout must be positive and below bridge timeout 1s')
        evaluate_zone(0.0, (), **self.policy)
        self.map_msg = self.ego = self.key = self.sent = None
        self.received = self.last_reason = None
        self.map_received = False
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(SpeedRequest, '/planning/speed_requests', qos)
        self.create_subscription(ZoneMap, '/map/zones', self.on_map, latched)
        self.create_subscription(EgoState, '/ego/state', self.on_ego, qos)
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name in defaults or p.name == 'use_sim_time' for p in params),
            reason='Restart zone_manager to change configuration'))
        self.get_logger().info('waiting for /map/zones and /ego/state')

    @staticmethod
    def stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    @staticmethod
    def valid_stamp(msg):
        return msg.header.stamp.sec >= 0 and 0 <= msg.header.stamp.nanosec < 1_000_000_000

    def reject(self, reason):
        if reason != self.last_reason:
            self.get_logger().warning(reason + ': zone request withheld')
        self.last_reason = reason

    def on_map(self, msg):
        self.map_received, self.map_msg = True, msg
        self.emit()

    def on_ego(self, msg):
        key = (msg.tick, self.stamp_ns(msg))
        if key == self.key:
            return  # A retransmission cannot restart the original reply deadline.
        if self.key is not None and (key[0] <= self.key[0] or key[1] < self.key[1]):
            self.map_msg, self.map_received = None, False
            self.reject('SESSION_CHANGED_REPUBLISH_MAP')
        self.key, self.ego, self.received = key, msg, time.monotonic()
        self.sent = None
        self.emit()

    @measure('zone.callback')
    def emit(self):
        if self.ego is None or self.sent == self.key:
            return
        if time.monotonic() - self.received >= self.timeout:
            self.reject('REPLY_DEADLINE')
            return
        if self.map_msg is None:
            self.reject('MAP_NOT_RECEIVED')
            return
        ego, zone_map = self.ego, self.map_msg
        if ego.header.frame_id != 'map' or zone_map.header.frame_id != 'map':
            self.reject('INVALID_FRAME')
            return
        if (not self.valid_stamp(ego) or not self.valid_stamp(zone_map)
                or self.stamp_ns(ego) <= 0 or self.stamp_ns(zone_map) > self.stamp_ns(ego)):
            self.reject('INVALID_OR_FUTURE_STAMP')
            return
        zones = tuple(Zone(z.type, z.s_start, z.s_end, z.speed_limit) for z in zone_map.zones)
        result = evaluate_zone(ego.route_s, zones, **self.policy)
        if not result.valid:
            self.reject(result.reason)
            return
        msg = SpeedRequest()
        msg.header, msg.tick, msg.source = ego.header, ego.tick, 'zone'
        msg.speed, msg.emergency, msg.reason = float(result.requested_speed), False, result.reason
        self.pub.publish(msg)
        self.sent, self.last_reason = self.key, None


def main(args=None):
    rclpy.init(args=args)
    node = ZoneManager()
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
