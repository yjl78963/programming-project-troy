"""Risk ROS adapter. Missing verified context stays unknown; tests inject explicit providers."""

from copy import deepcopy
from dataclasses import replace
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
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
from .risk_integration import RiskCoordinator, Frame, ObservationHold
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
            route_s_tolerance=0.5, ttc_unknown=1000000.0,
            observation_recovery_ticks=25, observation_stopped_speed=0.1)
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
        self.observation_recovering = False
        self.observation_healthy = 0
        self.observation_key = None
        self.fusion_statuses = {}
        self.recovery_ticks = p('observation_recovery_ticks')
        self.stopped_speed = p('observation_stopped_speed')
        if type(self.recovery_ticks) is not int or self.recovery_ticks < 2 or not finite(self.stopped_speed) or not 0 <= self.stopped_speed <= .1:
            raise ValueError('INVALID_OBSERVATION_RECOVERY')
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
        self.create_subscription(DiagnosticArray, '/perception/fusion_status', self.on_fusion_status, qos)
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

    def on_fusion_status(self, msg):
        statuses = [s for s in msg.status if s.name == 'fusion_tracker']
        if len(statuses) != 1:
            return
        status = statuses[0]
        values = {v.key: v.value for v in status.values}
        try:
            tick = int(values['tick'])
        except (KeyError, ValueError):
            return
        valid = (len(values) == len(status.values) and 0 <= tick < 2**64
                 and msg.header.frame_id == 'map' and msg.header.stamp.sec >= 0
                 and 0 <= msg.header.stamp.nanosec < 10**9
                 and status.level == DiagnosticStatus.WARN and values.get('observation_state') == 'WITHHELD')
        value = (stamp_ns(msg), msg.header.frame_id, status.message, valid)
        previous = self.fusion_statuses.get(tick)
        # Conflict is sticky: a later duplicate cannot restore trusted evidence.
        if previous is not None and previous[0] != value:
            value = (value[0], value[1], value[2], False)
        self.fusion_statuses[tick] = (value, time.monotonic())
        while len(self.fusion_statuses) > 64:
            del self.fusion_statuses[min(self.fusion_statuses)]
        # Fusion terminal evidence can complete the tick without waiting 10ms for a timer.
        self.drain()

    def observation_hold(self, ego):
        cached = self.fusion_statuses.get(ego.tick)
        if cached is None or time.monotonic()-cached[1] >= self.timeout:
            return None
        (stamp, frame, reason, valid), _ = cached
        if not valid or stamp != stamp_ns(ego) or frame != ego.header.frame_id:
            return None
        return Frame(ego.tick, ObservationHold(reason), True)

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
        if self.last_key is not None and (key[0] <= self.last_key[0] or key[1] <= self.last_key[1]):
            # Delayed/replayed ego must never erase held pedestrian risk.
            self.warn('NON_MONOTONIC_EGO_REJECTED')
            return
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
            hold = self.observation_hold(ego) if not sensor.data else None
            if objects is None and hold is None and not sensor.data:
                raise ValueError('WAIT_OBJECTS')
            profile = self.profile_provider(ego) if self.profile_provider is not None else None
            coverage = None
            if profile is not None:
                rear, half_width, source = profile
                if source == 'map' and finite(half_width) and half_width >= self.pedestrian.ego_half_width:
                    coverage = rear
            rule = self.rule_provider(ego) if self.rule_provider is not None else None
            people = (None if sensor.data or objects is None else object_frame(objects, ego, self.route,
                       road_provider=self.road_provider,ego_lateral_offset=getattr(self,'ego_lateral_offset',0.), **self.quality))
            if hold is not None:
                people = hold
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
        is_hold = people is not None and isinstance(people.data, ObservationHold)
        if is_hold:
            self.observation_recovering, self.observation_healthy = True, 0
        elif self.observation_recovering:
            continuous = (self.observation_key is not None
                and ego.tick == self.observation_key[0]+1
                and 0 < stamp_ns(ego)-self.observation_key[1] <= 250_000_000)
            self.observation_healthy = (self.observation_healthy+1 if continuous else 1) if (
                result.inputs_complete and 0 <= ego.speed <= self.stopped_speed) else 0
            if self.observation_healthy >= self.recovery_ticks:
                self.observation_recovering = False
            elif result.request_ready:
                result = replace(result, v_allowed=0.,
                    reason='FUSION_OBSERVATION_RECOVERING:'+result.reason)
        self.observation_key = (ego.tick, stamp_ns(ego))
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
