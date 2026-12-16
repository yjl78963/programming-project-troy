"""Synthetic-stage, planar constant-heading AEB adapter. Not a vehicle controller."""
from collections import OrderedDict
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from pp_msgs.msg import EgoState, ObjectArray, SpeedRequest, ZoneInfo
from .aeb_core import Person, Policy, evaluate, finite, validate


class AebNode(Node):
    def __init__(self, **kwargs):
        super().__init__('aeb_baseline', **kwargs)
        defaults = dict(reply_timeout=0.6, max_sensor_delay=0.3,
                        min_confidence=0.5, min_points=3, min_age=2,
                        max_yaw_rate=0.01, max_tilt=0.02, max_height_difference=0.5)
        defaults.update(vars(Policy()))
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        self.policy = Policy(**{name: self.p[name] for name in vars(Policy())})
        validate(self.policy)
        if (not all(finite(v) and v >= 0 for v in self.p.values())
                or not 0 < self.p['reply_timeout'] < 0.8
                or self.p['max_sensor_delay'] <= 0 or self.p['min_confidence'] > 1
                or self.p['min_points'] < 1 or self.p['min_age'] < 2):
            raise ValueError('INVALID_AEB_CONFIGURATION')
        self.pending, self.objects, self.zones = OrderedDict(), {}, {}
        self.last = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.request_pub = self.create_publisher(SpeedRequest, '/planning/speed_requests', qos)
        self.status_pub = self.create_publisher(DiagnosticArray, '/planning/aeb_status', qos)
        self.create_subscription(EgoState, '/ego/state', self.on_ego, qos)
        self.create_subscription(ObjectArray, '/perception/objects',
                                 lambda msg: self.receive(self.objects, msg), qos)
        self.create_subscription(ZoneInfo, '/planning/zone_info',
                                 lambda msg: self.receive(self.zones, msg), qos)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.01, self.drain, clock=self.steady)
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name in defaults or p.name == 'use_sim_time' for p in params),
            reason='Restart AEB to change configuration'))
        self.get_logger().info('synthetic-stage AEB; waiting for ego, objects and zone_info')

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def receive(self, cache, msg):
        cache.setdefault(msg.tick, (msg, time.monotonic()))
        while len(cache) > 64:
            del cache[min(cache)]
        self.drain()

    def on_ego(self, msg):
        key = (msg.tick, self.stamp(msg))
        if key == self.last:
            return
        previous = self.last
        if previous and (key[0] <= previous[0] or key[1] < previous[1]):
            self.pending.clear()
            self.objects.clear()
            self.zones.clear()
        self.last = key
        if previous and key[0] > previous[0] and key[1] == previous[1]:
            self.status(msg, 'EGO_CLOCK_NOT_ADVANCED')
            return
        if len(self.pending) >= 64:
            _, (old, _) = self.pending.popitem(last=False)
            self.status(old, 'QUEUE_OVERFLOW')
        self.pending[msg.tick] = (msg, time.monotonic())
        self.drain()

    def status(self, ego, reason, result=None):
        msg = DiagnosticArray()
        msg.header = ego.header
        item = DiagnosticStatus()
        item.name, item.hardware_id, item.message = 'aeb_baseline', 'synthetic_stage', reason
        item.level = DiagnosticStatus.OK if result and result.inputs_complete else DiagnosticStatus.WARN
        values = dict(tick=ego.tick, reason=reason, request_ready=bool(result and result.request_ready))
        if result:
            values.update(inputs_complete=result.inputs_complete, min_ttc=result.min_ttc,
                          critical_track_id=result.critical_track_id)
        item.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
        msg.status = [item]
        self.status_pub.publish(msg)

    def people(self, ego, objects):
        q = ego.pose.orientation
        values = (ego.pose.position.x, ego.pose.position.y, ego.pose.position.z,
                  ego.speed, ego.yaw_rate, q.x, q.y, q.z, q.w)
        norm = sum(v*v for v in (q.x, q.y, q.z, q.w))
        if (not all(finite(v) for v in values) or ego.speed < 0
                or not math.isfinite(norm) or abs(norm-1) > 1e-3):
            raise ValueError('INVALID_EGO_POSE_OR_SPEED')
        x, y, z, w = (v/math.sqrt(norm) for v in (q.x, q.y, q.z, q.w))
        roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
        pitch = math.asin(max(-1.0, min(1.0, 2*(w*y-z*x))))
        if abs(ego.yaw_rate) > self.p['max_yaw_rate'] or max(abs(roll), abs(pitch)) > self.p['max_tilt']:
            raise ValueError('PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED')
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        c, s = math.cos(yaw), math.sin(yaw)
        if len(objects.objects) > 64:
            raise ValueError('TOO_MANY_OBJECTS')
        people = []
        for obj in objects.objects:
            if obj.class_name != 'person':
                if obj.class_name not in ('car', 'bus', 'truck', 'bicycle', 'motorcycle', 'sports ball'):
                    raise ValueError('UNKNOWN_OBJECT_CLASS')
                continue
            dx, dy = obj.position.x-ego.pose.position.x, obj.position.y-ego.pose.position.y
            reliable = (all(finite(v) for v in (obj.position.x, obj.position.y, obj.position.z,
                        obj.velocity.x, obj.velocity.y, obj.velocity.z, obj.distance, obj.confidence))
                        and obj.distance >= 0 and self.p['min_confidence'] <= obj.confidence <= 1
                        and obj.num_points >= self.p['min_points'] and obj.age >= self.p['min_age']
                        and abs(obj.position.z-ego.pose.position.z) <= self.p['max_height_difference'])
            people.append(Person(obj.track_id, c*dx+s*dy, -s*dx+c*dy,
                                 c*obj.velocity.x+s*obj.velocity.y-ego.speed,
                                 -s*obj.velocity.x+c*obj.velocity.y, reliable=reliable))
        return people

    def evaluate_people(self,ego,objects,zone):
        return evaluate(self.people(ego,objects),zone.speed_limit,frame_id='base_link',policy=self.policy)

    def drain(self):
        for tick, (ego, received) in list(self.pending.items()):
            try:
                elapsed = time.monotonic()-received
                missing = ('OBJECTS' if tick not in self.objects else
                           'ZONE_INFO' if tick not in self.zones else None)
                if elapsed >= self.p['reply_timeout']:
                    raise ValueError('REPLY_DEADLINE:' + (missing or 'CLOCK_OR_INPUT'))
                if ego.header.frame_id != 'map' or self.stamp(ego) <= 0:
                    raise ValueError('INVALID_EGO_HEADER')
                now = self.get_clock().now().nanoseconds
                if now == 0 or now < self.stamp(ego) or missing:
                    continue
                if (now-self.stamp(ego))/1e9 > self.p['max_sensor_delay']:
                    raise ValueError('EGO_STAMP_DELAY')
                for cache in (self.objects, self.zones):
                    msg, arrived = cache[tick]
                    if msg.header != ego.header:
                        raise ValueError('INPUT_HEADER_MISMATCH')
                    if time.monotonic()-arrived >= self.p['reply_timeout']:
                        raise ValueError('STALE_INPUT_RECEIPT')
                objects, zone = self.objects[tick][0], self.zones[tick][0]
                if zone.zone_type not in (0, 1, 2):
                    raise ValueError('INVALID_ZONE_TYPE')
                result = self.evaluate_people(ego,objects,zone)
                if result.request_ready:
                    request = SpeedRequest()
                    request.header, request.tick = ego.header, tick
                    request.source, request.speed = result.source, result.speed
                    request.emergency, request.reason = result.emergency, result.reason
                    self.request_pub.publish(request)
                self.status(ego, result.reason, result)
            except (ValueError, OverflowError) as error:
                self.status(ego, str(error))
            del self.pending[tick]
            for cache in (self.objects, self.zones):
                for old in list(cache):
                    if old < tick:
                        del cache[old]


def main(args=None):
    rclpy.init(args=args)
    node = AebNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
