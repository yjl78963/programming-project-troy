#!/usr/bin/env python3
"""Actual AEB + Supervisor nodes, synthetic inputs, no sensors/vehicle/GT."""
import argparse
from copy import deepcopy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import tempfile
import time
import traceback

import yaml
from diagnostic_msgs.msg import DiagnosticArray
from pp_msgs.msg import DrivingMode, Object, ObjectArray, SensorHealth, SensorStatus, SpeedRequest, ZoneInfo
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from check_supervisor_ros import Harness, require
from pp_safety.aeb_node import AebNode


class AebHarness(Harness):
    def __init__(self, method='aeb'):
        super().__init__(method)
        root = Path(__file__).resolve().parents[1]
        config = yaml.safe_load((root/'src/pp_bringup/config/aeb_baseline.yaml').read_text())
        self.aeb = AebNode(parameter_overrides=[Parameter(k, value=v) for k, v in
                            config['aeb_baseline']['ros__parameters'].items()])
        self.executor.add_node(self.aeb)
        self.requests, self.statuses = [], []
        self.object_pub = self.probe.create_publisher(ObjectArray, '/perception/objects', 20)
        self.clock_pub = self.probe.create_publisher(Clock, '/clock', 20)
        self.request_sub = self.probe.create_subscription(
            SpeedRequest, '/planning/speed_requests', self.requests.append, 20)
        self.status_sub = self.probe.create_subscription(
            DiagnosticArray, '/planning/aeb_status', self.statuses.append, 20)
        self.spin(lambda: self.object_pub.get_subscription_count() >= 1
                  and self.clock_pub.get_subscription_count() >= 2
                  and self.aeb.request_pub.get_subscription_count() >= 2
                  and self.aeb.status_pub.get_subscription_count() >= 1
                  and self.ego_pub.get_subscription_count() >= 2
                  and self.zone_pub.get_subscription_count() >= 2, 4)
        require(self.probe.count_publishers('/planning/speed_requests') == 2,
                'Stop other request publishers in this ROS domain')
        require(not any('/sim/' in sub.topic_name for sub in self.aeb.subscriptions),
                'Unexpected GT subscription')

    def supply(self, ego, people=(), omit=(), header_error=False, risk=None):
        for source, speed in [('zone', 8.0)]+([] if risk is None else [('risk', risk)]):
            msg = SpeedRequest()
            msg.header, msg.tick, msg.source, msg.speed = ego.header, ego.tick, source, speed
            self.req_pub.publish(msg)
        health = SensorHealth()
        health.header, health.tick, health.ego_state_ok = ego.header, ego.tick, True
        health.sensors = [SensorStatus(name=n, ok=True) for n in ('camera_front', 'lidar_top')]
        self.health_pub.publish(health)
        if 'zone' not in omit:
            zone = ZoneInfo()
            zone.header, zone.tick, zone.speed_limit = ego.header, ego.tick, 12.0
            self.zone_pub.publish(zone)
        if 'objects' not in omit:
            array = ObjectArray()
            array.header, array.tick = deepcopy(ego.header), ego.tick
            if header_error:
                array.header.frame_id = 'camera_front'
            q = ego.pose.orientation
            yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
            c, s = math.cos(yaw), math.sin(yaw)
            for identifier, (x, y, vx, vy, age) in enumerate(people, 1):
                obj = Object()
                obj.track_id, obj.class_name, obj.age = identifier, 'person', age
                obj.position.x = ego.pose.position.x+c*x-s*y
                obj.position.y = ego.pose.position.y+s*x+c*y
                obj.position.z = ego.pose.position.z
                obj.velocity.x, obj.velocity.y = c*vx-s*vy, s*vx+c*vy
                obj.distance, obj.confidence, obj.num_points = math.hypot(x, y), 0.9, 8
                array.objects.append(obj)
            self.object_pub.publish(array)

    def send(self, tick, people=(), speed=5.0, yaw=0.0, before=False,
             clock=True, mutate=None, **kwargs):
        ego = self.ego(tick, speed)
        ego.pose.position.x, ego.pose.position.y = 100.0, 20.0
        ego.pose.orientation.z, ego.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        if mutate:
            mutate(ego)
        if clock:
            self.clock_pub.publish(Clock(clock=ego.header.stamp))
            self.spin(lambda: self.node.get_clock().now().nanoseconds == self.node.stamp_ns(ego)
                      and self.aeb.get_clock().now().nanoseconds == self.aeb.stamp(ego))
        if before:
            self.supply(ego, people, **kwargs)
            self.flush(0.02)
        self.ego_pub.publish(ego)
        self.flush(0.02)
        if not before:
            self.supply(ego, people, **kwargs)
        return ego

    def aeb_requests(self, tick):
        return [m for m in self.requests if m.source == 'aeb_baseline' and m.tick == tick]

    def expect(self, tick, speed, emergency, stopped=False):
        target, mode = self.wait_frame(tick)
        require(abs(target.speed-speed) < 1e-5 and target.emergency == emergency,
                'Incorrect target speed/emergency')
        require((mode.mode in (DrivingMode.MRM, DrivingMode.MRC)) if stopped else
                mode.mode == DrivingMode.NORMAL, 'Incorrect supervisor state')

    def denied(self, tick, reason):
        self.expect(tick, 0.0, True, stopped=True)
        self.flush()
        require(not self.aeb_requests(tick), 'Unavailable inputs produced an AEB request')
        require(any(reason in item.message for msg in self.statuses for item in msg.status
                    if any(v.key == 'tick' and v.value == str(tick) for v in item.values)),
                'Expected diagnostic reason: '+reason)

    def result(self):
        result = super().result()
        result['aeb_requests'] = [dict(tick=m.tick, speed=m.speed, emergency=m.emergency,
                                       reason=m.reason, frame=m.header.frame_id,
                                       stamp_ns=self.aeb.stamp(m))
                                  for m in self.requests if m.source == 'aeb_baseline']
        result['diagnostics'] = [dict((v.key, v.value) for v in item.values)
                                 for msg in self.statuses for item in msg.status]
        return result

    def close(self):
        self.executor.remove_node(self.aeb)
        self.aeb.destroy_node()
        super().close()


def empty(h):
    ego = h.send(1, before=True)
    h.expect(1, 8.0, False)
    msg = h.aeb_requests(1)[0]
    require(msg.speed == 12.0 and msg.header == ego.header and msg.reason == 'RECEIVED_EMPTY',
            'Empty array/header/cap contract failed')
    require(not h.aeb.set_parameters([Parameter('ttc_threshold', value=3.0)])[0].successful,
            'Runtime configuration changed')


def ttc(h):
    h.send(1, [(7.3, 0.0, 0.0, 0.0, 2)])
    h.expect(1, 0.0, True)
    require(h.aeb_requests(1)[0].reason == 'AEB_TTC', 'Wrong TTC reason')


def transforms(h):
    h.send(1, [(7.3, 0.0, 2.0, 0.0, 2)], yaw=math.pi/2)
    h.expect(1, 8.0, False)  # Relative speed = 2-5=-3; TTC=5/3 > 1.5.
    h.send(2, [(7.3, 0.0, 0.0, 0.0, 2)], yaw=math.pi/2)
    h.expect(2, 0.0, True)


def crossing(h):
    h.send(1, [(8.0, 10.0, 0.0, -2.0, 2)])
    h.expect(1, 8.0, False)
    h.send(2, [(8.0, 3.0, 0.0, -2.0, 2)])
    h.expect(2, 0.0, True)


def late(h, expired=False):
    ego = h.send(1, omit=('objects',))
    h.flush(0.65 if expired else 0.1)
    if expired:
        h.ego_pub.publish(ego)  # A duplicate must not reopen the tick.
    h.supply(ego)
    if expired:
        h.denied(1, 'REPLY_DEADLINE')
    else:
        h.expect(1, 8.0, False)


def quality(h):
    h.send(1, [(7.3, 0.0, 0.0, 0.0, 1)])
    h.denied(1, 'PERSON_OBSERVATION_UNCONFIRMED')


def known_urgent(h):
    h.send(1, [(7.3, 0.0, 0.0, 0.0, 2), (20.0, 0.0, 0.0, 0.0, 1)])
    h.expect(1, 0.0, True)
    require(h.aeb_requests(1)[0].reason == 'AEB_TTC_WITH_UNCONFIRMED_INPUTS',
            'Confirmed urgent person was masked by uncertain input')


def reset(h):
    h.send(1, omit=('objects',), speed=0.0)
    h.denied(1, 'REPLY_DEADLINE')
    for tick in range(2, 8):
        h.send(tick, speed=0.0)
        h.expect(tick, 0.0, True, stopped=True)
    h.reset_reason('RESET_ACCEPTED')
    h.send(8, speed=0.0)
    h.expect(8, 8.0, False)


def separation(h):
    h.send(1, [(7.3, 0.0, 0.0, 0.0, 2)], risk=3.0)
    h.expect(1, 3.0, False)
    h.spin(lambda: bool(h.aeb_requests(1)))
    require(h.aeb_requests(1)[0].emergency, 'AEB node did not trigger in separation test')


def restart(h):
    h.send(10)
    h.expect(10, 8.0, False)
    h.send(1, omit=('objects',))
    h.flush(0.7)
    h.denied(1, 'REPLY_DEADLINE')


def frozen(h):
    h.send(1)
    h.expect(1, 8.0, False)
    h.send(2, mutate=lambda e: setattr(e.header, 'stamp', h.ego(1).header.stamp))
    h.denied(2, 'EGO_CLOCK_NOT_ADVANCED')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/day9')
    parser.add_argument('--label', default='laptop')
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='aeb_ros_', dir=args.output_root))
    tests = [('empty_and_configuration', empty), ('person_ttc', ttc),
             ('map_rotation_and_absolute_velocity', transforms), ('crossing_time_overlap', crossing),
             ('missing_objects', lambda h: (h.send(1, omit=('objects',)), h.denied(1, 'REPLY_DEADLINE'))),
             ('missing_zone_info', lambda h: (h.send(1, omit=('zone',)), h.denied(1, 'REPLY_DEADLINE'))),
             ('within_deadline', late), ('expired_and_duplicate', lambda h: late(h, True)),
             ('wrong_frame', lambda h: (h.send(1, header_error=True), h.denied(1, 'INPUT_HEADER_MISMATCH'))),
             ('invalid_quaternion', lambda h: (h.send(1, mutate=lambda e: setattr(e.pose.orientation, 'w', 0.0)),
                                               h.denied(1, 'INVALID_EGO_POSE_OR_SPEED'))),
             ('low_track_age', quality), ('known_urgent_with_uncertain', known_urgent),
             ('turning_rejected', lambda h: (h.send(1, mutate=lambda e: setattr(e, 'yaw_rate', 0.2)),
                                            h.denied(1, 'PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED'))),
             ('missing_clock', lambda h: (h.send(1, clock=False), h.denied(1, 'REPLY_DEADLINE'))),
             ('frozen_clock', frozen), ('recovery_requires_reset', reset),
             ('proposed_aeb_separation', separation), ('session_restart', restart)]
    report = dict(execution_label=args.label, observed_at_utc=datetime.now(timezone.utc).isoformat(),
                  scope='synthetic AEB ROS protocol; NOT real sensor accuracy or braking performance', cases=[])
    for name, function in tests:
        h = None
        item = dict(name=name, status='failed')
        try:
            h = AebHarness('proposed' if name == 'proposed_aeb_separation' else 'aeb')
            function(h)
            item['status'] = 'passed'
            print('PASS '+name, flush=True)
        except Exception as error:
            item.update(error=str(error), traceback=traceback.format_exc())
            print('FAIL '+name+': '+str(error), flush=True)
        finally:
            if h:
                item['observations'] = h.result()
                h.close()
            else:
                import rclpy
                if rclpy.ok():
                    rclpy.shutdown()
        report['cases'].append(item)
    passed = all(c['status'] == 'passed' for c in report['cases'])
    report['status'] = 'passed' if passed else 'failed'
    (out/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    (out/'summary.md').write_text('# AEB ROS synthetic check\n\n'+'\n'.join(
        '- '+c['name']+': '+c['status']+' '+c.get('error', '') for c in report['cases'])+'\n')
    print('RESULT_DIR='+str(out), flush=True)
    print('AEB_ROS_CHECK_PASS' if passed else 'AEB_ROS_CHECK_FAIL', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
