"""ROS Fusion prototype. Operational ground/feet providers remain unimplemented."""

from copy import deepcopy
from .pipeline_timing import measure
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult
from tf2_ros import Buffer, TransformListener, TransformException
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from pp_msgs.msg import EgoState, Detection2DArray, Object, ObjectArray

from .fusion_distance_core import Detection, Policy as DistancePolicy, finite
from .tracking_core import Policy as TrackingPolicy
from .fusion_tracking_core import Frame, PositionPolicy, FusionTracking
from .fusion_ros_adapter import stamp_ns, header, transform, camera_model, xyz_points


class FusionTracker(Node):
    def __init__(self, *, ground_provider=None, feet_provider=None, scope='unconfigured', **kwargs):
        super().__init__('fusion_tracker', **kwargs)
        defaults = dict(reply_timeout=0.4, max_sensor_delay=0.3, max_points=100000,
            d_min_range=0.5, d_max_range=50.0, d_min_height=0.2, d_max_height=3.0,
            d_min_points=3, d_cluster_gap=0.75, d_max_depth_span=0.5, d_min_depth=0.05,
            p_max_depth_error=0.5, p_max_range=50.0, p_min_ray_slope=0.01,
            t_position_gate=0.25, t_max_speed=5.0, t_min_dt=0.01, t_max_dt=0.25,
            t_max_gap_ticks=2, t_max_gap_seconds=0.5, t_min_confidence=0.5,
            t_min_points=3, t_max_tracks=64)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        self.timeout, self.maximum = p('reply_timeout'), p('max_points')
        self.max_delay = p('max_sensor_delay')
        if (not finite(self.timeout) or not 0 < self.timeout < 0.6
                or not finite(self.max_delay) or self.max_delay <= 0
                or type(self.maximum) is not int or self.maximum < 1):
            raise ValueError('INVALID_FUSION_BUDGET')
        self.core = FusionTracking(
            DistancePolicy(*(p('d_'+n) for n in ('min_range', 'max_range', 'min_height',
                'max_height', 'min_points', 'cluster_gap', 'max_depth_span', 'min_depth'))),
            PositionPolicy(*(p('p_'+n) for n in ('max_depth_error', 'max_range', 'min_ray_slope'))),
            TrackingPolicy(*(p('t_'+n) for n in ('position_gate', 'max_speed', 'min_dt', 'max_dt',
                'max_gap_ticks', 'max_gap_seconds', 'min_confidence', 'min_points', 'max_tracks'))))
        self.ground_provider, self.feet_provider, self.scope = ground_provider, feet_provider, scope
        self.pending = self.last_key = self.done = self.wait_reason = None
        self.session = 1
        self.caches = {name: {} for name in ('image', 'info', 'points', 'detections')}
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(ObjectArray, '/perception/objects', reliable)
        self.status_pub = self.create_publisher(DiagnosticArray, '/perception/fusion_status', reliable)
        self.create_subscription(EgoState, '/ego/state', self.on_ego, reliable)
        for name, kind, topic, qos in (
                ('image', Image, '/ego/camera/front/image_raw', sensor),
                ('info', CameraInfo, '/ego/camera/front/camera_info', sensor),
                ('points', PointCloud2, '/ego/lidar/points', sensor),
                ('detections', Detection2DArray, '/perception/detections', reliable)):
            self.create_subscription(kind, topic, lambda m, n=name: self.store(n, m), qos)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self, spin_thread=False)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.01, self.drain, clock=self.steady)
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name in defaults or p.name == 'use_sim_time' for p in params),
            reason='Restart fusion_tracker to change configuration'))
        self.get_logger().info('waiting for ROS inputs; scope='+self.scope)

    @measure('fusion.input')
    def store(self, name, msg):
        key = msg.tick if name == 'detections' else stamp_ns(msg)
        cache = self.caches[name]
        cache.setdefault(key, (msg, time.monotonic()))
        while len(cache) > 64:
            del cache[min(cache)]
        self.drain()

    @measure('fusion.ego_input')
    def on_ego(self, msg):
        key = (msg.tick, stamp_ns(msg))
        if key == self.last_key:
            return
        if self.last_key and (key[0] <= self.last_key[0] or key[1] < self.last_key[1]):
            for cache in self.caches.values():
                cache.clear()
            self.core.tracker.reset()
            self.buffer.clear()
            self.session += 1
        frozen = self.last_key is not None and key[1] == self.last_key[1]
        self.last_key, self.pending, self.done = key, (msg, time.monotonic()), None
        self.wait_reason = 'EGO_CLOCK_NOT_ADVANCED' if frozen else None
        if frozen:
            self.finish(msg, 'EGO_CLOCK_NOT_ADVANCED')

    def finish(self, ego, reason, output=None, *, preserve=False, observation_hold=False):
        if output is None and not preserve:
            self.core.tracker.update(ego.tick, stamp_ns(ego), None,
                frame_id='map', position_reference='bottom_center')
        self.done = self.last_key
        status = DiagnosticStatus(name='fusion_tracker', hardware_id=self.scope,
            level=DiagnosticStatus.OK if output is not None else DiagnosticStatus.WARN,
            message=reason, values=[KeyValue(key='tick', value=str(ego.tick)),
                KeyValue(key='session', value=str(self.session)), KeyValue(key='scope', value=self.scope),
                KeyValue(key='observation_state', value='WITHHELD' if observation_hold and output is None else 'OTHER')])
        if output is not None:
            self.pub.publish(output)
        self.status_pub.publish(DiagnosticArray(header=deepcopy(ego.header), status=[status]))

    @measure('fusion.callback')
    def drain(self):
        if self.pending is None or self.done == self.last_key:
            return
        ego, received = self.pending
        try:
            header(ego, 'map', ego)
            if stamp_ns(ego) <= 0 or self.get_clock().now().nanoseconds < stamp_ns(ego):
                raise LookupError('CLOCK_NOT_READY')
            if self.get_clock().now().nanoseconds-stamp_ns(ego) > self.max_delay*1e9:
                raise ValueError('EGO_STAMP_STALE')
            messages = {}
            for name in self.caches:
                key = ego.tick if name == 'detections' else stamp_ns(ego)
                value = self.caches[name].get(key)
                if value is None or time.monotonic()-value[1] >= self.timeout:
                    raise LookupError('WAIT_'+name.upper())
                messages[name] = value[0]
            for name, frame in (('image', 'camera_front_optical'), ('info', 'camera_front_optical'),
                                ('points', 'lidar_top'), ('detections', 'camera_front_optical')):
                header(messages[name], frame, ego)
            det = messages['detections']
            if det.tick != ego.tick:
                raise ValueError('DETECTION_TICK_MISMATCH')
            if self.ground_provider is None or self.feet_provider is None:
                raise ValueError('CONTEXT_UNCONFIRMED')
            at = Time.from_msg(ego.header.stamp)
            li = self.buffer.lookup_transform('base_link', 'lidar_top', at).transform
            op = self.buffer.lookup_transform('camera_front_optical', 'base_link', at).transform
            make = lambda frame, data: Frame(ego.tick, stamp_ns(ego), frame, data)
            args = dict(ego=make('map', transform('base_link', 'map', ego.pose.position, ego.pose.orientation)),
                detections=make('camera_front_optical', tuple(Detection(d.class_name, d.score,
                    d.x_min, d.y_min, d.x_max, d.y_max) for d in det.detections)),
                points=make('lidar_top', xyz_points(messages['points'], self.maximum)),
                ground=make('base_link', self.ground_provider(ego)),
                feet=make('camera_front_optical', self.feet_provider(ego, det)),
                camera=camera_model(messages['info'], messages['image']),
                lidar_to_base=transform('lidar_top', 'base_link', li.translation, li.rotation),
                base_to_optical=transform('base_link', 'camera_front_optical', op.translation, op.rotation))
        except (LookupError, TransformException) as error:
            reason = str(error) if isinstance(error, LookupError) else 'TF_NOT_READY'
            if time.monotonic()-received >= self.timeout:
                self.finish(ego, self.wait_reason or reason)
            else:
                self.wait_reason = reason
            return
        except Exception as error:
            self.finish(ego, str(error))
            return
        try:
            draft = deepcopy(self.core)
            result = draft.update(**args)
        except Exception as error:
            self.finish(ego, 'CORE_FAILED:'+str(error))
            return
        if time.monotonic()-received >= self.timeout:
            self.finish(ego, 'COMPUTE_DEADLINE')
            return
        self.core = draft
        if not result.valid:
            self.finish(ego, result.reason+':'+str(result.issues),
                observation_hold=result.reason == 'POSITION_UNCONFIRMED' and bool(result.issues))
            return
        fresh = [t for t in result.tracking.tracks if t.observed]
        if any(not t.reliable or t.velocity is None for t in fresh):
            # Keep real position observations for the next velocity estimate.
            self.finish(ego, 'VELOCITY_UNCONFIRMED', preserve=True, observation_hold=True)
            return
        output = ObjectArray(header=deepcopy(ego.header), tick=ego.tick)
        for track in fresh:
            obj = Object(track_id=track.track_id, class_name=track.class_name,
                         confidence=float(track.confidence), age=track.age, num_points=track.num_points)
            for n, position, velocity in zip(('x', 'y', 'z'), track.position, track.velocity):
                setattr(obj.position, n, float(position))
                setattr(obj.velocity, n, float(velocity))
            distance = math.dist(track.position, (ego.pose.position.x, ego.pose.position.y, ego.pose.position.z))
            if not finite(distance) or distance > 3.4028234e38:
                self.finish(ego, 'INVALID_OBJECT_DISTANCE')
                return
            obj.distance = float(distance)
            output.objects.append(obj)
        self.finish(ego, 'PUBLISHED' if fresh else 'EMPTY_DETECTIONS', output)


def main(args=None):
    rclpy.init(args=args)
    node = FusionTracker()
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
