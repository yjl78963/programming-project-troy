"""Per-tick integration log: which stage answered for each tick, and why.

    ros2 run pp_integration integ_watch --ros-args -p use_sim_time:=true \
        -p csv:=$HOME/pp_runs/integ/s2_d25m.csv

Joins by tick: /ego/state, /perception/detections, /perception/fusion_status,
/perception/objects, /system/health, /planning/zone_info, /planning/speed_requests (zone, risk,
aeb_baseline), /planning/risk, /control/target_speed, /system/mode. Also the walkers' GT
from /sim/gt/actors when the bag has it: gt_child_dist / gt_child_px = nearest *visible* walker
(nearest walker when none is visible), gt_walkers = every walker 'id:dist:px' (S7 has two).
fusion_tracks = tracker state after the tick from pp_integration's fusion_status (id:hits:
observed:x:y:points). Velocity delay from the CSV: scripts/velocity_delay.py. Writes the CSV and prints a summary when
/ego/state stops for `idle_exit` s (bag finished) or on Ctrl+C.
"""

from collections import Counter, OrderedDict
import csv
import math
import os
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray
from pp_msgs.msg import (ActorArray, Detection2DArray, DrivingMode, EgoState, ObjectArray,
                         RiskState, SensorHealth, SpeedRequest, TargetSpeed, ZoneInfo)

MODES = {0: 'NORMAL', 1: 'SCHOOL_ZONE', 2: 'MRM', 3: 'MRC', 4: 'DEGRADED'}
DECISIONS = {0: 'FREE', 1: 'OCCLUSION_STOPPABLE', 2: 'OCCLUSION_PASS_FIRST', 3: 'PEDESTRIAN_YIELD'}
COLUMNS = ['tick', 'route_s', 'ego_speed', 'gt_child_dist', 'gt_child_px', 'n_det', 'max_score', 'fusion',
           'n_obj', 'obj_dist', 'health_ok', 'zone_type', 'n_occ', 'zone_v', 'zone_reason',
           'risk_status', 'risk_v', 'risk_em', 'risk_reason', 'risk_decision', 'aeb_v', 'aeb_reason',
           'target_v', 'target_em', 'target_src', 'mode', 'mode_reason', 'gt_walkers',
           'fusion_tracks', 'ego_wall', 'target_wall']


class IntegWatch(Node):
    def __init__(self):
        super().__init__('integ_watch')
        self.declare_parameter('csv', '')
        self.declare_parameter('idle_exit', 5.0)
        self.csv_path = os.path.expanduser(self.get_parameter('csv').value)
        self.idle_exit = float(self.get_parameter('idle_exit').value)
        self.rows = OrderedDict()
        self.last_ego_wall = None
        self.done = False
        # observation-only tool: best effort subscribers match both reliable and best-effort
        # publishers and never back-pressure the pipeline (not an operating-path QoS)
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub = lambda t, n, cb: self.create_subscription(t, n, cb, qos)
        sub(EgoState, '/ego/state', self.on_ego)
        sub(ActorArray, '/sim/gt/actors', self.on_gt)
        sub(Detection2DArray, '/perception/detections', self.on_det)
        sub(DiagnosticArray, '/perception/fusion_status', self.on_fusion)
        sub(ObjectArray, '/perception/objects', self.on_obj)
        sub(SensorHealth, '/system/health', self.on_health)
        sub(ZoneInfo, '/planning/zone_info', self.on_zone)
        sub(SpeedRequest, '/planning/speed_requests', self.on_req)
        sub(RiskState, '/planning/risk', self.on_risk)
        sub(DiagnosticArray, '/planning/risk_status', self.on_risk_status)
        sub(TargetSpeed, '/control/target_speed', self.on_target)
        sub(DrivingMode, '/system/mode', self.on_mode)
        self.ego_xy = {}
        # steady clock: with use_sim_time the sim clock stops when the bag ends
        self.create_timer(0.5, self.check_idle, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('watching; csv=' + (self.csv_path or '(none)'))

    def row(self, tick):
        tick = int(tick)
        r = self.rows.get(tick)
        if r is None:
            r = self.rows[tick] = {c: '' for c in COLUMNS}
            r['tick'] = tick
        return r

    def on_ego(self, m):
        r = self.row(m.tick)
        r['route_s'], r['ego_speed'] = round(m.route_s, 2), round(m.speed, 3)
        r['ego_wall'] = time.monotonic()
        self.ego_xy[m.tick] = (m.pose.position.x, m.pose.position.y)
        self.last_ego_wall = time.monotonic()

    def on_gt(self, m):
        xy = self.ego_xy.get(m.tick)
        kids = [a for a in m.actors if a.type == 'walker']
        if xy is None or not kids:
            return
        w = sorted((math.hypot(a.pose.position.x - xy[0], a.pose.position.y - xy[1]),
                    a.visible_pixels, a.carla_id) for a in kids)
        d, px, _ = next((k for k in w if k[1] > 0), w[0])
        r = self.row(m.tick)
        r['gt_child_dist'], r['gt_child_px'] = round(d, 2), px
        r['gt_walkers'] = ';'.join(f'{i}:{dd:.2f}:{p}' for dd, p, i in sorted(w, key=lambda k: k[2]))

    def on_det(self, m):
        r = self.row(m.tick)
        r['n_det'] = len(m.detections)
        r['max_score'] = round(max((d.score for d in m.detections), default=0.0), 2)

    def on_fusion(self, m):
        for s in m.status:
            tick = next((kv.value for kv in s.values if kv.key == 'tick'), None)
            if tick is not None:
                r = self.row(tick)
                r['fusion'] = s.message
                tracks = next((kv.value for kv in s.values if kv.key == 'tracks'), None)
                if tracks is not None:
                    r['fusion_tracks'] = tracks

    def on_risk_status(self, m):
        for s in m.status:
            tick = next((kv.value for kv in s.values if kv.key == 'tick'), None)
            if tick is not None:
                self.row(tick)['risk_status'] = s.message

    def on_obj(self, m):
        r = self.row(m.tick)
        people = [o for o in m.objects if o.class_name == 'person']
        r['n_obj'] = len(m.objects)
        r['obj_dist'] = round(min((o.distance for o in people), default=float('nan')), 2)

    def on_health(self, m):
        self.row(m.tick)['health_ok'] = int(m.ego_state_ok and all(s.ok for s in m.sensors))

    def on_zone(self, m):
        r = self.row(m.tick)
        r['zone_type'], r['n_occ'] = m.zone_type, len(m.occlusions)

    def on_req(self, m):
        r = self.row(m.tick)
        key = {'zone': 'zone', 'risk': 'risk', 'aeb_baseline': 'aeb'}.get(m.source)
        if key is None:
            return
        r[key + '_v'], r[key + '_reason'] = round(m.speed, 3), m.reason
        if key == 'risk':
            r['risk_em'] = int(m.emergency)

    def on_risk(self, m):
        self.row(m.tick)['risk_decision'] = DECISIONS.get(m.decision, m.decision)

    def on_target(self, m):
        r = self.row(m.tick)
        r['target_v'], r['target_em'], r['target_src'] = round(m.speed, 3), int(m.emergency), m.source
        r['target_wall'] = time.monotonic()

    def on_mode(self, m):
        r = self.row(m.tick)
        r['mode'], r['mode_reason'] = MODES.get(m.mode, m.mode), m.reason

    def check_idle(self):
        if (not self.done and self.last_ego_wall is not None
                and time.monotonic() - self.last_ego_wall > self.idle_exit):
            self.finish()
            raise SystemExit

    def finish(self):
        if self.done:
            return
        self.done = True
        rows = [r for r in self.rows.values() if r['route_s'] != '']
        if not rows:
            print('no /ego/state received')
            return
        for r in rows:
            if r['ego_wall'] != '' and r['target_wall'] != '':
                r['latency_ms'] = round((r['target_wall'] - r['ego_wall']) * 1000.0, 1)
            else:
                r['latency_ms'] = ''
            r.pop('ego_wall'), r.pop('target_wall')
        cols = [c for c in COLUMNS if c not in ('ego_wall', 'target_wall')] + ['latency_ms']
        if self.csv_path:
            os.makedirs(os.path.dirname(self.csv_path) or '.', exist_ok=True)
            with open(self.csv_path, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=cols)
                w.writeheader()
                w.writerows(rows)
        n = len(rows)
        has = lambda k: sum(1 for r in rows if r[k] != '')
        print(f'\n=== integ_watch: {n} ticks (tick {rows[0]["tick"]}..{rows[-1]["tick"]}) ===')
        for k, label in (('n_det', 'detections'), ('fusion', 'fusion status'),
                         ('risk_status', 'risk status'),
                         ('n_obj', 'objects'), ('health_ok', 'health'),
                         ('zone_type', 'zone_info'), ('zone_v', 'zone request'),
                         ('risk_v', 'risk request'), ('target_v', 'target_speed'),
                         ('mode', 'mode')):
            print(f'  {label:<14} {has(k):5d} / {n}')
        for k, label in (('fusion', 'fusion'), ('zone_reason', 'zone'), ('risk_status', 'risk status'),
                         ('risk_reason', 'risk request'), ('risk_decision', 'risk decision'),
                         ('target_src', 'target source'), ('mode_reason', 'mode reason')):
            c = Counter(r[k] for r in rows if r[k] != '')
            if c:
                print(f'  [{label}] ' + ', '.join(f'{v}x {key}' for key, v in c.most_common(10)))
        em = [r['tick'] for r in rows if r['target_em'] == 1]
        if em:
            print(f'  emergency target: {len(em)} ticks, first tick {em[0]}')
        lat = sorted(r['latency_ms'] for r in rows if r['latency_ms'] != '')
        if lat:
            print(f'  ego -> target latency: median {lat[len(lat)//2]:.1f} ms, '
                  f'p95 {lat[int(len(lat)*0.95)-1 if len(lat) > 1 else 0]:.1f} ms, max {lat[-1]:.1f} ms')
        if self.csv_path:
            print(f'  csv: {self.csv_path}')


def main(args=None):
    rclpy.init(args=args)
    node = IntegWatch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
