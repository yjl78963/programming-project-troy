"""Risk ROS adapter. Missing verified context stays unknown; tests inject explicit providers."""

from copy import deepcopy
from pp_tracking.pipeline_timing import measure
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Path
from pp_msgs.msg import EgoState, ObjectArray, SensorHealth, ZoneInfo, SpeedRequest, RiskState

from .pedestrian_core import PedestrianPolicy
from .risk_core import RiskPolicy
from .risk_integration import RiskCoordinator, Frame
from .risk_ros_adapter import RouteProjector, header, stamp_ns, zone_frame, sensor_frame, object_frame
from .zone_core import finite


class RiskEvaluator(Node):
    def __init__(self, *, rule_provider=None, profile_provider=None, road_provider=None, **kwargs):
        super().__init__('risk_evaluator', **kwargs)
        defaults = dict(a_brake=4.0, reaction_time=1.0, stop_margin=2.0, front_offset=2.0,
            rear_offset=2.0, pedestrian_speed=2.0, pass_margin=1.0, ego_half_width=1.0,
            pedestrian_radius=0.3, lateral_margin=0.2, prediction_horizon=3.0, yield_distance=50.0,
            release_margin=0.5, clear_speed=0.1, clear_frames=2, intent_distance=1.5, intent_speed=0.3,
            reply_timeout=0.6, min_confidence=0.5, min_points=3, min_track_age=2,
            route_s_tolerance=0.5, ttc_unknown=1000000.0)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        self.braking = RiskPolicy(*(p(n) for n in ('a_brake', 'reaction_time', 'stop_margin',
            'front_offset', 'rear_offset', 'pedestrian_speed', 'pass_margin')))
        self.pedestrian = PedestrianPolicy(self.braking, *(p(n) for n in ('ego_half_width',
            'pedestrian_radius', 'lateral_margin', 'prediction_horizon', 'yield_distance',
            'release_margin', 'clear_speed', 'clear_frames', 'intent_distance', 'intent_speed')))
        self.timeout, self.tolerance, self.ttc_unknown = p('reply_timeout'), p('route_s_tolerance'), p('ttc_unknown')
        self.quality = dict(min_confidence=p('min_confidence'), min_points=p('min_points'), min_age=p('min_track_age'))
        if (not finite(self.timeout) or not 0 < self.timeout < 0.8
                or not finite(self.tolerance) or self.tolerance < 0
                or not finite(self.ttc_unknown) or self.ttc_unknown <= 0
                or not finite(p('min_confidence')) or not 0 <= p('min_confidence') <= 1
                or any(type(p(n)) is not int or p(n) < 1 for n in ('min_points', 'min_track_age'))):
            raise ValueError('invalid Risk adapter configuration')
        self.rule_provider, self.profile_provider, self.road_provider = rule_provider, profile_provider, road_provider
        self.core = RiskCoordinator(self.braking, self.pedestrian)
        self.caches = {n: {} for n in ('zone', 'objects', 'health')}
        self.route = self.pending = self.last_key = self.done = self.last_error = None
        self.wait_reason = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.request_pub = self.create_publisher(SpeedRequest, '/planning/speed_requests', qos)
        self.state_pub = self.create_publisher(RiskState, '/planning/risk', qos)
        self.create_subscription(EgoState, '/ego/state', self.on_ego, qos)
        self.create_subscription(Path, '/map/route', self.on_route, latched)
        for name, msg_type, topic in (('zone', ZoneInfo, '/planning/zone_info'),
                ('objects', ObjectArray, '/perception/objects'), ('health', SensorHealth, '/system/health')):
            self.create_subscription(msg_type, topic, lambda msg, name=name: self.store(name, msg), qos)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.01, self.drain, clock=self.steady)
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name in defaults or p.name == 'use_sim_time' for p in params),
            reason='Restart risk_evaluator to change configuration'))
        self.get_logger().info('waiting for inputs; missing rule/profile providers remain UNKNOWN')

    @measure('risk.input')
    def store(self, name, msg):
        cache = self.caches[name]
        if msg.tick not in cache:
            cache[msg.tick] = (msg, time.monotonic())
        while len(cache) > 64:
            del cache[min(cache)]

    def on_route(self, msg):
        try:
            self.route = RouteProjector(msg)
        except ValueError as error:
            self.route = None
            self.warn(str(error))

    @measure('risk.ego_input')
    def on_ego(self, msg):
        key = (msg.tick, stamp_ns(msg))
        if key == self.last_key:
            return
        if self.last_key is not None and (key[0] <= self.last_key[0] or key[1] < self.last_key[1]):
            self.route = None
            for cache in self.caches.values():
                cache.clear()
            self.core = RiskCoordinator(self.braking, self.pedestrian)
        self.last_key, self.pending, self.done = key, (msg, time.monotonic()), None
        self.wait_reason = None

    def warn(self, reason):
        if self.last_error != reason:
            self.get_logger().warning(reason)
        self.last_error = reason

    def message(self, name, tick):
        value = self.caches[name].get(tick)
        return value[0] if value is not None and time.monotonic()-value[1] < self.timeout else None

    @measure('risk.callback')
    def drain(self):
        if self.pending is None or self.done == self.last_key:
            return
        ego, received = self.pending
        expired = time.monotonic()-received >= self.timeout
        zone, objects, health = (self.message(n, ego.tick) for n in ('zone', 'objects', 'health'))
        frames = None
        try:
            header(ego)
            if stamp_ns(ego) <= 0 or self.get_clock().now().nanoseconds < stamp_ns(ego):
                raise ValueError('CLOCK_NOT_READY')
            if self.route is None or stamp_ns(self.route.msg) > stamp_ns(ego):
                raise ValueError('ROUTE_NOT_READY')
            s, _, _, _ = self.route.project(ego.pose.position, Vector3())
            if abs(s-ego.route_s) > self.tolerance:
                raise ValueError('EGO_ROUTE_MISMATCH')
            if zone is None or health is None:
                raise ValueError('WAIT_ZONE_OR_HEALTH')
            sensor = sensor_frame(health, ego)
            if objects is None and not sensor.data:
                raise ValueError('WAIT_OBJECTS')
            profile = self.profile_provider(ego) if self.profile_provider is not None else None
            coverage = None
            if profile is not None:
                rear, half_width, source = profile
                if source == 'map' and finite(half_width) and half_width >= self.pedestrian.ego_half_width:
                    coverage = rear
            rule = self.rule_provider(ego) if self.rule_provider is not None else None
            people = (None if sensor.data else object_frame(objects, ego, self.route,
                       road_provider=self.road_provider,ego_lateral_offset=getattr(self,'ego_lateral_offset',0.), **self.quality))
            frames = (zone_frame(zone, ego, coverage), people, Frame(ego.tick, rule, type(rule) is bool), sensor)
        except Exception as error:
            if not expired:
                self.wait_reason = str(error)
                return
            self.warn(self.wait_reason or str(error))
        if frames is None or time.monotonic()-received >= self.timeout:
            self.core.evaluate(ego.tick, ego.route_s, ego.speed, None, None, None)
            self.done = self.last_key
            return
        draft = deepcopy(self.core)
        zone_data, people, rule, sensor = frames
        result = draft.evaluate(ego.tick, ego.route_s, ego.speed, zone_data, people, rule, sensor=sensor)
        if time.monotonic()-received >= self.timeout:
            self.core.evaluate(ego.tick, ego.route_s, ego.speed, None, None, None)
            self.done = self.last_key
            return
        self.core, self.done = draft, self.last_key
        if not result.request_ready:
            self.warn(result.reason)
            return
        request = SpeedRequest()
        request.header, request.tick, request.source = ego.header, ego.tick, 'risk'
        request.speed, request.emergency, request.reason = float(result.v_allowed), result.emergency, result.reason
        self.request_pub.publish(request)
        if result.decision is not None:
            state = RiskState()
            state.header, state.tick = ego.header, ego.tick
            state.decision, state.v_allowed = getattr(RiskState, result.decision), float(result.v_allowed)
            state.min_ttc, state.critical_track_id = self.ttc_unknown, result.critical_track_id or 0
            state.reason = result.reason + f'; obstacle_id={result.critical_obstacle_id}'
            self.state_pub.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = RiskEvaluator()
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
