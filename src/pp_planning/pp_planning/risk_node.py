"""Risk ROS adapter. Missing verified context stays unknown; tests inject explicit providers."""

from copy import deepcopy
from dataclasses import replace
from dataclasses import asdict
import json
import math
from types import SimpleNamespace
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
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
from .observation_recovery import ObservationRecovery
from .uncertain_object_core import Policy as UncertaintyPolicy, UncertaintyMemory, decode, assess
from pp_tracking.uncertainty_contract import load_contract


class RiskEvaluator(Node):
    def __init__(self, *, rule_provider=None, profile_provider=None, road_provider=None, **kwargs):
        super().__init__('risk_evaluator', **kwargs)
        defaults = dict(a_brake=4.0, reaction_time=1.0, stop_margin=2.0, front_offset=2.0,
            rear_offset=2.0, pedestrian_speed=2.0, pass_margin=1.0, ego_half_width=1.0,
            pedestrian_radius=0.3, lateral_margin=0.2, prediction_horizon=3.0, yield_distance=50.0,
            release_margin=0.5, clear_speed=0.1, clear_frames=2, intent_distance=1.5, intent_speed=0.3,
            reply_timeout=0.6, min_confidence=0.5, min_points=3, min_track_age=2,
            route_s_tolerance=0.5, ttc_unknown=1000000.0,
            observation_recovery_ticks=50, observation_stopped_speed=0.1,
            observation_recovery_ratio=0.8, observation_recovery_tail=3, observation_recovery_seconds=2.45,
            uncertainty_crawl_speed=1.0, uncertainty_position_error=.75,
            uncertainty_pedestrian_speed=5.0, uncertainty_max_anchor_age=.5, uncertainty_bounds_contract='',
            lidar_continuation_enabled=False,lidar_continuation_crawl_speed=.5,
            lidar_continuation_clearance_span=.25)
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
        self.fusion_statuses = {}
        self.recovery_ticks = p('observation_recovery_ticks')
        self.recovery = ObservationRecovery(self.recovery_ticks, p('observation_recovery_ratio'),
            p('observation_recovery_tail'), p('observation_recovery_seconds'), p('observation_stopped_speed'))
        bounds_contract=load_contract(p('uncertainty_bounds_contract'))
        self.uncertainty_policy = UncertaintyPolicy(*(p('uncertainty_'+n) for n in
            ('crawl_speed','position_error','pedestrian_speed','max_anchor_age')),
            contract_sha256=bounds_contract['contract_sha256'] if bounds_contract else '')
        self.uncertainty_memory = UncertaintyMemory()
        self.lidar_continuation_enabled=p('lidar_continuation_enabled')
        self.lidar_continuation_speed=p('lidar_continuation_crawl_speed')
        if (type(self.lidar_continuation_enabled) is not bool or not finite(self.lidar_continuation_speed)
                or not 0<=self.lidar_continuation_speed<=1.):raise ValueError('INVALID_LIDAR_CONTINUATION_SPEED')
        self.lidar_continuation_stream=None
        self.lidar_continuation_stream_fault=False
        self.lidar_clearance_span=p('lidar_continuation_clearance_span')
        if not finite(self.lidar_clearance_span) or not 0<self.lidar_clearance_span<=.25:
            raise ValueError('INVALID_CONTINUATION_CLEARANCE_SPAN')
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.request_pub = self.create_publisher(SpeedRequest, '/planning/speed_requests', qos)
        self.state_pub = self.create_publisher(RiskState, '/planning/risk', qos)
        self.uncertainty_pub = self.create_publisher(DiagnosticArray, '/planning/uncertainty_status', qos)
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
        self.drain()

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
        normal_valid=(len(values)==len(status.values) and 0<=tick<2**64 and msg.header.frame_id=='map'
            and msg.header.stamp.sec>=0 and 0<=msg.header.stamp.nanosec<10**9
            and status.level==DiagnosticStatus.OK and values.get('observation_state')=='OTHER')
        value = (stamp_ns(msg), msg.header.frame_id, status.message, valid, values.get('object_evidence_v1'),normal_valid,
                 values.get('lidar_continuation'))
        previous = self.fusion_statuses.get(tick)
        # Conflict is sticky: a later duplicate cannot restore trusted evidence.
        if previous is not None and previous[0] != value:
            value = (value[0], value[1], value[2], False, None, False, None)
        self.fusion_statuses[tick] = (value, time.monotonic())
        while len(self.fusion_statuses) > 64:
            del self.fusion_statuses[min(self.fusion_statuses)]
        # Fusion terminal evidence can complete the tick without waiting 10ms for a timer.
        self.drain()

    def observation_hold(self, ego):
        cached = self.fusion_statuses.get(ego.tick)
        if cached is None or time.monotonic()-cached[1] >= self.timeout:
            return None
        (stamp, frame, reason, valid, payload, normal_valid, continuation), _ = cached
        if not valid or stamp != stamp_ns(ego) or frame != ego.header.frame_id:
            return None
        if payload is None:
            return Frame(ego.tick, ObservationHold(reason), True)
        try:
            data = decode(payload, ego.tick, stamp, self.uncertainty_policy)
            proof = assess(data, self.route.segments, ego.route_s, ego.speed,
                self.braking, self.pedestrian, self.uncertainty_policy,
                getattr(self, 'ego_lateral_offset', 0.))
            measured = []
            for item in data['known_objects']:
                pos, vel = item['position'], item['velocity'] or (0.,0.,0.)
                measured.append(SimpleNamespace(**{k:item[k] for k in
                    ('track_id','class_name','confidence','num_points','age')},
                    position=SimpleNamespace(**dict(zip(('x','y','z'),pos))),
                    velocity=SimpleNamespace(**dict(zip(('x','y','z'),vel))),
                    distance=math.dist(pos,(ego.pose.position.x,ego.pose.position.y,ego.pose.position.z))))
                if not item['reliable']:
                    measured[-1].confidence=0.; measured[-1].num_points=0
            array=SimpleNamespace(header=ego.header,tick=ego.tick,objects=measured)
            known=object_frame(array,ego,self.route,road_provider=self.road_provider,
                ego_lateral_offset=getattr(self,'ego_lateral_offset',0.),**self.quality).data
            proof = self.uncertainty_memory.observe(data, proof)
        except (ValueError,TypeError,KeyError,AttributeError,OverflowError) as error:
            self.uncertainty_pub.publish(DiagnosticArray(header=deepcopy(ego.header),status=[
                DiagnosticStatus(name='uncertain_objects',level=DiagnosticStatus.WARN,message='D:INVALID_EVIDENCE',
                    values=[KeyValue(key='tick',value=str(ego.tick)),KeyValue(key='reason',value=str(error))])]))
            raise ValueError('UNCERTAINTY_EVIDENCE_INVALID:'+str(error)) from error
        self.uncertainty_pub.publish(DiagnosticArray(header=deepcopy(ego.header),status=[
            DiagnosticStatus(name='uncertain_objects',level=DiagnosticStatus.WARN,message=proof.reason,
                values=[KeyValue(key='tick',value=str(ego.tick)),
                        KeyValue(key='assessment',value=json.dumps(asdict(proof),allow_nan=False))])]))
        return Frame(ego.tick, ObservationHold(reason,known,proof), True)

    def on_route(self, msg):
        try:
            self.route = RouteProjector(msg)
        except ValueError as error:
            self.route = None
            self.warn(str(error))

    def continuation_evidence(self,ego):
        if not self.lidar_continuation_enabled:return None
        cached=self.fusion_statuses.get(ego.tick)
        if (cached is None or time.monotonic()-cached[1]>=self.timeout
                or cached[0][0]!=stamp_ns(ego) or cached[0][1]!='map'
                or not(cached[0][3] or cached[0][5])):
            raise ValueError('WAIT_CURRENT_CONTINUATION_STATUS')
        payload=cached[0][6]
        # A valid explicit legacy hold has no continuation JSON on some
        # perception ambiguities. Keep its zero-speed response, never restore
        # measurement quality or authorize motion without the new evidence.
        if payload is None and cached[0][3]:return None
        data=json.loads(payload)
        if (data.get('schema')!='troy.lidar-continuation.v1' or data.get('tick')!=ego.tick
                or data.get('stamp_ns')!=stamp_ns(ego) or data.get('enabled') is not True
                or data.get('model')!='CURRENT_EXCLUSIVE_LIDAR_WITH_RECENT_TRUSTED_OFFSET'
                or type(data.get('tracks')) is not list or len(data['tracks'])>64
                or not finite(data.get('position_error'))
                or not 2*self.pedestrian.pedestrian_radius<=data['position_error']<=5.):
            raise ValueError('INVALID_CONTINUATION_STATUS')
        ids=[]
        for item in data['tracks']:
            identity=item.get('track_id')
            if (type(identity) is not int or not 0<identity<2**32 or identity in ids
                    or item.get('support_stamp_ns')!=stamp_ns(ego)
                    or type(item.get('foot_stamp_ns')) is not int
                    or not 0<item['foot_stamp_ns']<stamp_ns(ego)
                    or type(item.get('measured_reliable')) is not bool
                    or not finite(item.get('confidence')) or not 0<=item['confidence']<=1
                    or type(item.get('num_points')) is not int or item['num_points']<3):
                raise ValueError('INVALID_CONTINUATION_TRACK')
            ids.append(identity)
        stream=decode(cached[0][4],ego.tick,stamp_ns(ego),self.uncertainty_policy)['stream_id']
        previous=getattr(self,'lidar_continuation_stream',None)
        if getattr(self,'lidar_continuation_stream_fault',False) or (previous is not None and previous!=stream):
            self.lidar_continuation_stream_fault=True
            raise ValueError('CONTINUATION_STREAM_CHANGED_REINITIALIZE_REQUIRED')
        self.lidar_continuation_stream=stream
        return data

    def continued_object_copy(self,objects,data):
        if objects is None or data is None or not data['tracks']:return objects
        result=deepcopy(objects);quality={t['track_id']:t for t in data['tracks']}
        for obj in result.objects:
            item=quality.get(obj.track_id)
            if item and item['measured_reliable']:
                obj.confidence=float(item['confidence']);obj.num_points=item['num_points']
        return result

    def inflate_continued_people(self,people,data,ego):
        if data is None:return people
        ids={i['track_id'] for i in data['tracks']};error=data['position_error']
        if not ids<= {p.track_id for p in people}:raise ValueError('CONTINUATION_OBJECT_MISSING')
        def inflate(p):
            if p.track_id not in ids:return p
            lateral=math.copysign(max(0.,abs(p.lateral)-error),p.lateral)
            longitudinal=p.s-error if p.s>=ego.route_s else p.s+error
            return replace(p,lateral=lateral,s=longitudinal,
                road_edge_distance=max(0.,p.road_edge_distance-error) if p.road_edge_distance is not None else None)
        return tuple(inflate(p) for p in people)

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
        self.drain()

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
        continuation=None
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
            continuation=self.continuation_evidence(ego) if not sensor.data else None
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
            people = (None if sensor.data or objects is None else object_frame(self.continued_object_copy(objects,continuation), ego, self.route,
                       road_provider=self.road_provider,ego_lateral_offset=getattr(self,'ego_lateral_offset',0.), **self.quality))
            if hold is not None:
                if hold.data.known_objects is not None:
                    hold=replace(hold,data=replace(hold.data,known_objects=
                        self.inflate_continued_people(hold.data.known_objects,continuation,ego)))
                people = hold
            elif people is not None and self.uncertainty_memory.active:
                evidence=self.fusion_statuses.get(ego.tick)
                if (evidence is None or time.monotonic()-evidence[1]>=self.timeout
                        or evidence[0][0]!=stamp_ns(ego) or evidence[0][1]!='map' or not evidence[0][5]):
                    raise ValueError('WAIT_CURRENT_FUSION_IDENTITY_EVIDENCE')
                identity=decode(evidence[0][4],ego.tick,stamp_ns(ego),self.uncertainty_policy)['stream_id']
                retained = self.uncertainty_memory.reobserve(ego.tick, people.data, identity)
                if retained is not None:
                    people = Frame(ego.tick, ObservationHold(retained.reason, people.data, retained), True)
            if people is not None and not isinstance(people.data,ObservationHold):
                people=replace(people,data=self.inflate_continued_people(people.data,continuation,ego))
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
        if hasattr(draft.pedestrians,'current_support_ids'):
            draft.pedestrians.current_support_ids=({t['track_id'] for t in continuation['tracks']
                if t['measured_reliable']} if continuation is not None else set())
            draft.pedestrians.support_max_span=self.lidar_clearance_span
        zone_data, people, rule, sensor = frames
        result = draft.evaluate(ego.tick, ego.route_s, ego.speed, zone_data, people, rule, sensor=sensor)
        if time.monotonic()-received >= self.timeout:
            self.core.evaluate(ego.tick, ego.route_s, ego.speed, None, None, None)
            self.done = self.last_key
            return
        is_hold = people is not None and isinstance(people.data, ObservationHold)
        recovering = self.recovery.update(ego.tick, stamp_ns(ego), ego.speed, hold=is_hold,
            complete=result.inputs_complete, emergency=result.emergency)
        if recovering and not is_hold and result.request_ready:
            result = replace(result, v_allowed=0.,
                reason='FUSION_OBSERVATION_RECOVERING:'+result.reason+';'+self.recovery.evidence())
        if continuation is not None and continuation['tracks'] and result.request_ready:
            result=replace(result,v_allowed=min(result.v_allowed,self.lidar_continuation_speed),
                reason='LIDAR_CONTINUATION_CAP:'+result.reason)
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
