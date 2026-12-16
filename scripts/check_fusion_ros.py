#!/usr/bin/env python3
"""Synthetic ROS I/O/TF checks. Blank images and supplied boxes do not test YOLO accuracy."""

import argparse
import array
from copy import deepcopy
import json
import math
from pathlib import Path
import struct
import tempfile
import time
import traceback

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from rosgraph_msgs.msg import Clock
from diagnostic_msgs.msg import DiagnosticArray
from pp_msgs.msg import EgoState, Detection2D, Detection2DArray, ObjectArray
from pp_tracking.fusion_node import FusionTracker
from pp_tracking.fusion_distance_core import Plane
from pp_tracking.fusion_tracking_core import FootEvidence, FusionTracking


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class Harness:
    blank = array.array('B', bytes(640*480*3))

    def __init__(self, *, context=True, transforms=True):
        rclpy.init(args=[])
        self.feet_confirmed = True
        config = Path(__file__).resolve().parents[1]/'src/pp_bringup/config/fusion_tracker.yaml'
        self.node = FusionTracker(cli_args=['--ros-args', '--params-file', str(config)],
            ground_provider=(lambda ego: Plane((0.0, 0.0, 1.0), 0.0)) if context else None,
            feet_provider=(lambda ego, det: [FootEvidence(self.feet_confirmed, True)]*len(det.detections))
                if context else None, scope='synthetic_fixture')
        self.probe = rclpy.create_node('fusion_ros_probe')
        self.executor = SingleThreadedExecutor()
        for node in (self.node, self.probe):
            self.executor.add_node(node)
        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pubs = {}
        for name, kind, topic, qos in (
                ('ego', EgoState, '/ego/state', 20), ('clock', Clock, '/clock', 20),
                ('image', Image, '/ego/camera/front/image_raw', sensor),
                ('info', CameraInfo, '/ego/camera/front/camera_info', sensor),
                ('points', PointCloud2, '/ego/lidar/points', sensor),
                ('detections', Detection2DArray, '/perception/detections', 20)):
            self.pubs[name] = self.probe.create_publisher(kind, topic, qos)
        self.outputs, self.statuses = [], []
        self.probe.create_subscription(ObjectArray, '/perception/objects', self.outputs.append, 20)
        self.probe.create_subscription(DiagnosticArray, '/perception/fusion_status', self.receive_status, 20)
        self.tf = StaticTransformBroadcaster(self.probe)
        try:
            self.spin(lambda: all(p.get_subscription_count() >= 1 for p in self.pubs.values())
                      and self.node.pub.get_subscription_count() >= 1
                      and self.node.status_pub.get_subscription_count() >= 1, 5.0)
            self.spin(lambda: self.probe.count_publishers('/perception/objects') == 1, 1.0)
            topics = self.node.get_subscriber_names_and_types_by_node(
                self.node.get_name(), self.node.get_namespace())
            require(not any(t.startswith('/sim/gt') for t, _ in topics), 'Fusion subscribed to ground truth')
            if transforms:
                self.publish_tf()
                self.spin(lambda: self.node.buffer.can_transform('camera_front_optical', 'lidar_top', rclpy.time.Time()))
        except Exception:
            self.close()
            raise

    def receive_status(self, msg):
        for status in msg.status:
            values = {v.key: v.value for v in status.values}
            self.statuses.append(dict(tick=int(values['tick']), reason=status.message, values=values))

    def publish_tf(self):
        lidar = TransformStamped()
        lidar.header.frame_id, lidar.child_frame_id = 'base_link', 'lidar_top'
        lidar.transform.rotation.w = 1.0
        optical = TransformStamped()
        optical.header.frame_id, optical.child_frame_id = 'base_link', 'camera_front_optical'
        optical.transform.translation.z = 1.5
        q = optical.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        self.tf.sendTransform([lidar, optical])

    def spin(self, predicate, timeout=3.0):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.005)
            if predicate():
                return
        raise RuntimeError('Timed out waiting for Fusion ROS output')

    def flush(self, seconds=0.03):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.002)

    def packet(self, tick, x=10.0, *, empty=False, support=True, padded=False, nan=False, wide=False):
        ego = EgoState()
        ego.tick, ego.header.frame_id = tick, 'map'
        ego.header.stamp.sec, ego.header.stamp.nanosec = divmod(100_000_000_000+tick*100_000_000, 1_000_000_000)
        ego.pose.position.x, ego.pose.position.y, ego.pose.orientation.w = 100.0, 20.0, 1.0
        optical_header = deepcopy(ego.header)
        optical_header.frame_id = 'camera_front_optical'
        image = Image(header=deepcopy(optical_header), width=640, height=480, encoding='bgr8', step=1920)
        image.data = self.blank
        info = CameraInfo(header=deepcopy(optical_header), width=640, height=480, distortion_model='plumb_bob')
        info.k = [100.0, 0.0, 320.0, 0.0, 100.0, 240.0, 0.0, 0.0, 1.0]
        info.d, info.r = [0.0]*5, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        det = Detection2DArray(header=deepcopy(optical_header), tick=tick)
        if not empty:
            det.detections = [Detection2D(class_name='person', score=0.9, x_min=305.0,
                x_max=335.0, y_min=235.0, y_max=240.0+150.0/x)]
        points = [] if empty or not support else [(x-0.1, -0.1, 1.0), (x, 0.0, 1.0), (x+0.1, 0.1, 1.0)]
        if nan:
            points.append((float('nan'), 0.0, 1.0))
        cloud = PointCloud2(header=deepcopy(ego.header), height=1, width=len(points), point_step=16)
        cloud.header.frame_id = 'lidar_top'
        cloud.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        if wide:
            cloud.point_step, cloud.row_step = 32, len(points)*32
            cloud.fields = [PointField(name=n, offset=8*i, datatype=PointField.FLOAT64, count=1)
                            for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
            raw = b''.join(struct.pack('<dddd', *p, 0.0) for p in points)
        elif padded:
            cloud.height, cloud.width, cloud.row_step, cloud.is_bigendian = len(points), 1, 20, True
            raw = b''.join(struct.pack('>ffff', *p, 0.0)+b'\0'*4 for p in points)
        else:
            cloud.row_step = len(points)*16
            raw = b''.join(struct.pack('<ffff', *p, 0.0) for p in points)
        cloud.data = array.array('B', raw)
        return dict(ego=ego, image=image, info=info, points=cloud, detections=det)

    def send(self, tick, x=10.0, *, omit=(), before=False, clock=True, clock_offset_ns=0, corrupt=None, **kwargs):
        packet = self.packet(tick, x, **kwargs)
        if corrupt:
            corrupt(packet)
        ego = packet['ego']
        if clock:
            msg = Clock(clock=deepcopy(ego.header.stamp))
            ns = ego.header.stamp.sec*1_000_000_000+ego.header.stamp.nanosec+clock_offset_ns
            msg.clock.sec, msg.clock.nanosec = divmod(ns, 1_000_000_000)
            self.pubs['clock'].publish(msg)
            self.spin(lambda: self.node.get_clock().now().nanoseconds == ns)
        if not before:
            self.pubs['ego'].publish(ego)
            self.flush(0.01)
        for name in ('image', 'info', 'points', 'detections'):
            if name not in omit:
                self.pubs[name].publish(packet[name])
        if before:
            self.flush(0.02)
            self.pubs['ego'].publish(ego)
        return packet

    def status(self, tick):
        self.spin(lambda: any(s['tick'] == tick for s in self.statuses))
        return [s for s in self.statuses if s['tick'] == tick][-1]['reason']

    def output(self, tick):
        self.spin(lambda: any(m.tick == tick for m in self.outputs))
        return [m for m in self.outputs if m.tick == tick][-1]

    def withheld(self, tick):
        reason = self.status(tick)
        self.flush(0.02)
        require(not any(m.tick == tick for m in self.outputs), 'Unknown frame published ObjectArray')
        return reason

    def result(self):
        return dict(statuses=self.statuses, outputs=[dict(tick=m.tick, frame=m.header.frame_id,
            objects=[dict(id=o.track_id, position=[o.position.x, o.position.y, o.position.z],
                velocity=[o.velocity.x, o.velocity.y, o.velocity.z], distance=o.distance,
                confidence=o.confidence, age=o.age, points=o.num_points) for o in m.objects]) for m in self.outputs])

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_case(name):
    h = Harness(context=name != 'unknown_context', transforms=name != 'missing_tf')
    try:
        if name == 'nominal_and_arrival_order':
            h.send(1, before=True)
            require(h.withheld(1) == 'VELOCITY_UNCONFIRMED', 'First velocity was guessed')
            h.send(2, 10.2)
            msg = h.output(2)
            obj, = msg.objects
            require(msg.header == h.packet(2)['ego'].header and obj.track_id == 1, 'Wrong header/ID')
            require(abs(obj.position.x-110.2) < 1e-4 and abs(obj.velocity.x-2.0) < 1e-3, 'Wrong geometry')
            require(abs(obj.distance-10.2) < 1e-4 and obj.num_points == 3 and obj.age == 2, 'Wrong object fields')
        elif name == 'received_empty':
            h.send(1, empty=True)
            require(not h.output(1).objects and h.status(1) == 'EMPTY_DETECTIONS', 'Empty input mishandled')
        elif name == 'missing_each_input':
            for tick, missing in enumerate(('image', 'info', 'points', 'detections'), 1):
                h.send(tick, omit=(missing,))
                require(h.withheld(tick) == 'WAIT_'+missing.upper(), 'Wrong missing-input diagnosis')
        elif name == 'invalid_frames_and_layouts':
            mutations = (
                lambda p: setattr(p['image'].header, 'frame_id', 'wrong'),
                lambda p: p['info'].k.__setitem__(0, 0.0),
                lambda p: setattr(p['points'], 'row_step', 0),
                lambda p: setattr(p['detections'].header.stamp, 'nanosec', 1),
                lambda p: setattr(p['ego'].pose.orientation, 'w', 0.0),
                lambda p: setattr(p['image'], 'step', 1),
                lambda p: setattr(p['points'].fields[1], 'offset', 0),
                lambda p: setattr(p['points'], 'width', 100001),
                lambda p: setattr(p['detections'], 'tick', 999))
            reasons = ('HEADER_MISMATCH', 'UNSUPPORTED_CAMERA', 'INVALID_POINTCLOUD_LAYOUT',
                       'HEADER_MISMATCH', 'INVALID_POSE_QUATERNION',
                       'UNSUPPORTED_IMAGE_OR_CAMERA', 'OVERLAPPING_POINT_FIELDS',
                       'INVALID_POINTCLOUD_LAYOUT', 'WAIT_DETECTIONS')
            for tick, (mutate, expected) in enumerate(zip(mutations, reasons), 1):
                h.send(tick, corrupt=mutate)
                require(expected in h.withheld(tick), 'Wrong malformed-input diagnosis')
        elif name == 'unknown_context':
            h.send(1)
            require(h.withheld(1) == 'CONTEXT_UNCONFIRMED', 'Missing providers defaulted to normal')
            def failed(ego):
                raise RuntimeError('TEST_PROVIDER_FAILURE')
            h.node.ground_provider = failed
            h.node.feet_provider = lambda ego, det: [FootEvidence(True, True)]*len(det.detections)
            h.send(2)
            require(h.withheld(2) == 'TEST_PROVIDER_FAILURE', 'Provider failure was not contained')
        elif name == 'unknown_feet':
            h.feet_confirmed = None
            h.send(1)
            require('FOOT_MODEL_UNCONFIRMED' in h.withheld(1), 'Unknown feet became normal')
        elif name == 'missing_tf':
            h.send(1)
            require(h.withheld(1) == 'TF_NOT_READY', 'Missing TF was not detected')
        elif name == 'late_within_budget':
            for tick, x in ((1, 10.0), (2, 10.2)):
                packet = h.send(tick, x, omit=('points',))
                h.flush(0.08)
                h.pubs['points'].publish(packet['points'])
                h.status(tick)
            require(len(h.output(2).objects) == 1, 'Late valid point cloud lost')
        elif name == 'deadline_and_duplicate_ego':
            packet = h.send(1, omit=('points',))
            started = time.monotonic()
            while time.monotonic()-started < 0.5:
                h.pubs['ego'].publish(packet['ego'])
                h.flush(0.02)
            h.withheld(1)
            h.pubs['points'].publish(packet['points'])
            h.flush(0.05)
            require(not h.outputs, 'Expired tick reopened')
        elif name == 'loss_and_new_id':
            h.send(1)
            h.status(1)
            h.send(2, 10.1)
            first = h.output(2).objects[0].track_id
            h.send(3, omit=('points',))
            h.withheld(3)
            h.send(4, 10.2)
            require(h.withheld(4) == 'VELOCITY_UNCONFIRMED', 'Gap velocity fabricated')
            h.send(5, 10.3)
            require(h.output(5).objects[0].track_id > first, 'Lost ID reused')
        elif name == 'big_endian_row_padding':
            h.send(1, padded=True)
            h.status(1)
            h.send(2, 10.2, padded=True)
            require(abs(h.output(2).objects[0].position.x-110.2) < 1e-4, 'Padded/endian cloud parsed incorrectly')
            h.send(3, 10.4, wide=True)
            require(abs(h.output(3).objects[0].position.x-110.4) < 1e-4, 'FLOAT64 cloud parsed incorrectly')
        elif name == 'nan_and_no_support':
            h.send(1, nan=True)
            h.status(1)
            h.send(2, 10.2, nan=True)
            h.output(2)
            h.send(3, support=False)
            require('INSUFFICIENT_POINTS' in h.withheld(3), 'No-support frame became empty success')
        elif name == 'session_restart':
            h.send(10)
            h.status(10)
            h.send(11, 10.2)
            previous = h.output(11).objects[0].track_id
            packet = h.packet(1)
            h.pubs['clock'].publish(Clock(clock=packet['ego'].header.stamp))
            h.pubs['ego'].publish(packet['ego'])
            h.flush(0.04)
            h.publish_tf()
            for key in ('image', 'info', 'points', 'detections'):
                h.pubs[key].publish(packet[key])
            h.withheld(1)
            h.send(2, 10.2)
            require(h.output(2).objects[0].track_id > previous, 'Session reused ID')
        elif name == 'clock_not_ready':
            h.send(1, clock=False)
            require(h.withheld(1) == 'CLOCK_NOT_READY', 'Uninitialized clock accepted')
            packet = h.send(2)
            h.withheld(2)
            h.send(3, corrupt=lambda p: setattr(p['ego'].header, 'stamp', deepcopy(packet['ego'].header.stamp)))
            require(h.withheld(3) == 'EGO_CLOCK_NOT_ADVANCED', 'Frozen stamp accepted as a new sample')
            h.send(4, clock_offset_ns=500_000_000)
            require(h.withheld(4) == 'EGO_STAMP_STALE', 'Stale timestamp accepted')
        elif name == 'slow_compute_and_locked_configuration':
            original = FusionTracking.update
            def slow(core, *args, **kwargs):
                time.sleep(0.45)
                return original(core, *args, **kwargs)
            FusionTracking.update = slow
            try:
                h.send(1)
                require(h.withheld(1) == 'COMPUTE_DEADLINE', 'Late computation published a normal result')
            finally:
                FusionTracking.update = original
            require(not h.node.set_parameters([Parameter('reply_timeout', value=0.5)])[0].successful,
                    'Configuration changed without restart')
        return h.result()
    finally:
        h.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/day6')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='fusion_ros_', dir=args.output_root))
    names = ('nominal_and_arrival_order', 'received_empty', 'missing_each_input',
        'invalid_frames_and_layouts', 'unknown_context', 'unknown_feet', 'missing_tf',
        'late_within_budget', 'deadline_and_duplicate_ego', 'loss_and_new_id',
        'big_endian_row_padding', 'nan_and_no_support', 'session_restart',
        'clock_not_ready', 'slow_compute_and_locked_configuration')
    cases = []
    for name in names:
        case = dict(name=name, status='failed')
        try:
            case['observations'] = run_case(name)
            case['status'] = 'passed'
            print('PASS '+name, flush=True)
        except Exception as error:
            case['error'], case['traceback'] = str(error), traceback.format_exc()
            print(case['traceback'], flush=True)
            if rclpy.ok():
                rclpy.shutdown()
        cases.append(case)
    passed = all(c['status'] == 'passed' for c in cases)
    (out/'summary.json').write_text(json.dumps(dict(status='passed' if passed else 'failed',
        scope='Synthetic ROS transport/TF, supplied boxes and ground/feet fixtures; no sensor accuracy',
        cases=cases), ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print('RESULT_DIR='+str(out), flush=True)
    print('FUSION_ROS_CHECK_PASS' if passed else 'FUSION_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
