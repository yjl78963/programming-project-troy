"""ROS adapter for the agreed supervisor; use a single-threaded executor."""

from collections import OrderedDict
from pp_tracking.pipeline_timing import measure
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, Empty
from pp_msgs.msg import (DrivingMode, EgoState, SensorHealth, SpeedRequest,
                         TargetSpeed, ZoneInfo)

from .supervisor_core import Decision, Health, Request, decide
from .supervisor_state import SupervisorState


class Supervisor(Node):
    def __init__(self, **kwargs):
        super().__init__('supervisor', **kwargs)
        defaults = dict(method='proposed', reply_timeout=0.8, fixed_speed=2.0,
                        v_stop=0.1, t_hold=0.5, max_sample_gap=0.25,
                        required_sensors=['camera_front', 'lidar_top'])
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self.method, self.timeout = p('method'), float(p('reply_timeout'))
        self.fixed_speed = float(p('fixed_speed'))
        self.required_sensors = tuple(p('required_sensors'))
        if (not self.required_sensors
                or len(set(self.required_sensors)) != len(self.required_sensors)):
            raise ValueError('required_sensors must be nonempty and unique')
        decide(1, self.method, {}, None, 0.0,
               timeout=self.timeout, fixed_speed=self.fixed_speed)
        self.state = SupervisorState(v_stop=float(p('v_stop')), t_hold=float(p('t_hold')),
                                     max_sample_gap=float(p('max_sample_gap')))
        self.pending = OrderedDict()
        self.requests, self.health, self.zones = {}, {}, {}
        self.last_seen = self.last_received = self.last_ego = None
        self.estop = False
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.target_pub = self.create_publisher(TargetSpeed, '/control/target_speed', qos)
        self.mode_pub = self.create_publisher(DrivingMode, '/system/mode', qos)
        for msg_type, topic, callback in (
            (EgoState, '/ego/state', self.on_ego),
            (SpeedRequest, '/planning/speed_requests', self.on_request),
            (SensorHealth, '/system/health', self.on_health),
            (ZoneInfo, '/planning/zone_info', self.on_zone),
            (Bool, '/system/estop', self.on_estop),
            (Empty, '/system/reset', self.on_reset),
        ):
            self.create_subscription(msg_type, topic, callback, qos)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.01, self.drain, clock=self.steady_clock)
        self.configuration_names = set(defaults)
        self.add_on_set_parameters_callback(self.configuration_change)
        self.get_logger().info(f'method={self.method}; waiting for /ego/state')

    def configuration_change(self, parameters):
        changed = any(p.name in self.configuration_names for p in parameters)
        return SetParametersResult(successful=not changed,
                                   reason='Restart supervisor to change its configuration'
                                   if changed else '')

    @staticmethod
    def stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    @staticmethod
    def store(cache, key, value):
        cache[key] = value
        while len(cache) > 64:
            del cache[min(cache)]

    @measure('supervisor.ego_input')
    def on_ego(self, msg):
        now = time.monotonic()
        key = (msg.tick, self.stamp_ns(msg))
        if self.last_seen is not None and key == self.last_seen:
            return  # Duplicates must not restart the response deadline.
        changed_session = (self.last_seen is not None
                           and (key[0] <= self.last_seen[0] or key[1] < self.last_seen[1]))
        if changed_session:
            self.pending.clear()
            self.requests.clear()
            self.health.clear()
            self.zones.clear()
        self.last_seen, self.last_received = key, now
        self.pending[msg.tick] = (msg, now)
        if changed_session or len(self.pending) > 64:
            reason = 'SESSION_CHANGED' if changed_session else 'QUEUE_OVERFLOW'
            self.drain(Decision(0.0, True, 'supervisor', 'input_invalid', reason))
        else:
            self.drain()

    @measure('supervisor.request_input')
    def on_request(self, msg):
        if msg.source not in ('zone', 'risk', 'aeb_baseline'):
            return
        messages = self.requests.setdefault(msg.tick, {})
        messages[msg.source] = Request(msg.tick, msg.speed, msg.emergency)
        self.store(self.requests, msg.tick, messages)
        self.drain()

    def on_health(self, msg):
        already_done = (not self.pending and self.last_ego is not None
                        and msg.tick == self.last_ego.tick)
        sensors = {sensor.name: sensor for sensor in msg.sensors}
        complete = (len(sensors) == len(msg.sensors)
                    and all(name in sensors for name in self.required_sensors))
        fault = any(not sensors[name].ok for name in self.required_sensors if name in sensors)
        value = Health(msg.tick, fault, msg.ego_state_ok, complete)
        self.store(self.health, msg.tick, value)
        self.drain()
        if already_done and (fault or not complete or not msg.ego_state_ok):
            self.event_stop(self.candidate(self.last_ego, 0.0))

    def on_zone(self, msg):
        self.store(self.zones, msg.tick, msg.zone_type)
        # ZONE_INFO_LATE_MODE: preserve target and latched stop on late topic delivery.
        if (not self.pending and self.last_ego is not None
                and msg.tick == self.last_ego.tick and not self.state.latched):
            mode = self.normal_mode(self.last_ego)
            if mode != self.state.mode:
                self.state.mode = mode
                self.publish_mode(self.last_ego, mode, 'ZONE_INFO_UPDATED')

    def candidate(self, ego, elapsed):
        return decide(ego.tick, self.method, self.requests.get(ego.tick, {}),
                      self.health.get(ego.tick), elapsed, timeout=self.timeout,
                      fixed_speed=self.fixed_speed, estop=self.estop)

    def normal_mode(self, ego):
        return 'SCHOOL_ZONE' if self.zones.get(ego.tick) == 1 else 'NORMAL'

    @measure('supervisor.callback')
    def drain(self, forced=None):
        while self.pending:
            tick = next(iter(self.pending))
            ego, received = self.pending[tick]
            decision = forced or self.candidate(ego, time.monotonic() - received)
            if decision is None:
                return
            output = self.state.update(decision, speed=ego.speed,
                                       sim_time=self.stamp_ns(ego) / 1e9,
                                       estop=self.estop, normal_mode=self.normal_mode(ego))
            self.publish(output, ego)
            self.last_ego = ego
            del self.pending[tick]
            for cache in (self.requests, self.health, self.zones):
                for old_tick in list(cache):
                    if old_tick < tick:
                        del cache[old_tick]

    def event_stop(self, decision):
        if decision is None:
            return
        ego = self.last_ego
        fresh = (self.last_received is not None
                 and time.monotonic() - self.last_received < self.timeout)
        output = self.state.update(
            decision, speed=ego.speed if ego is not None and fresh else float('nan'),
            sim_time=self.stamp_ns(ego) / 1e9 if ego is not None else 0.0,
            estop=self.estop, normal_mode=self.normal_mode(ego) if ego is not None else 'NORMAL')
        self.publish(output, ego)

    def on_estop(self, msg):
        self.estop = msg.data
        if self.estop:
            had_pending = bool(self.pending)
            self.drain()
            if not had_pending:
                self.event_stop(Decision(0.0, True, 'supervisor', 'estop', 'ESTOP'))

    def on_reset(self, _msg):
        self.drain()
        if (self.pending or self.last_ego is None or self.last_received is None
                or time.monotonic() - self.last_received >= self.timeout):
            self.publish_mode(self.last_ego, self.state.mode, 'RESET_REJECTED:INPUTS_NOT_FRESH')
            return  # A rejected event is not queued for later.
        ego = self.last_ego
        output = self.state.update(
            self.candidate(ego, time.monotonic() - self.last_received), speed=ego.speed,
            sim_time=self.stamp_ns(ego) / 1e9, estop=self.estop, reset=True,
            normal_mode=self.normal_mode(ego))
        if output.reset_accepted or self.state.latched:
            self.publish(output, ego)
        else:
            self.publish_mode(ego, output.mode, output.reason)

    def publish_mode(self, ego, mode, reason):
        msg = DrivingMode()
        if ego is not None:
            msg.header, msg.tick = ego.header, ego.tick
        msg.mode, msg.reason = getattr(DrivingMode, mode), reason
        self.mode_pub.publish(msg)
        if 'RESET_' in reason:
            self.get_logger().info(reason)

    def publish(self, output, ego):
        if ego is not None and output.target is not None:
            target = TargetSpeed()
            target.header, target.tick = ego.header, ego.tick
            target.speed = float(output.target.speed)
            target.emergency = output.target.emergency
            target.source = output.target.source
            self.target_pub.publish(target)
        self.publish_mode(ego, output.mode, output.reason)


def main(args=None):
    rclpy.init(args=args)
    node = Supervisor()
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
