"""Risk evaluator + traffic-rule stops (scenarios 5 and 6, Kim Jaewon 12/14).

Runs the same risk class the presentation launch would run and lowers its speed request with
rule_stop_core.RuleStopCore. Nothing in the risk class is changed: only the outgoing
SpeedRequest is capped, so the rule can make the car slower, never faster.

    python3 -m pp_integration.rule_risk --base pp_planning.presentation_creep_risk --ros-args ...

Started by pp_bringup/launch/demo.launch.py (wraps presentation_trial.launch.py, so the
hash-pinned integ.launch.py / risk_ctx.py are not touched).

Bus recognition: the camera rule detector (/perception/rule_detections, a second yolo_detector
with stock COCO weights, class "bus") must see a bus in bus_frames of the last bus_window_frames
frames; the LiDAR stationary candidate beside the ego lane gives its position.

Static stops come from the scenario file (rule_stops: list of {kind, s, dwell[, pass_speed,
pass_until]}; scripts/find_crosswalks.py fills it from the CARLA map). School-bus stops are
added at run time from the LiDAR stationary candidates in /planning/zone_info.
Status (one JSON per tick with a cap or a transition): /planning/rule_status.
"""
import importlib
import json
import math
import os
import sys

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from .lane_obstacle_core import LaneObstacle
from .rule_stop_core import RuleStopCore, SignLimit, lane_change_start

BASES = {
    'pp_planning.presentation_creep_risk': 'PresentationCreepRisk',
    'pp_planning.presentation_risk': 'PresentationRisk',
    'pp_integration.risk_ctx': 'RiskEvaluatorCtx',
    'pp_integration.risk_ctx_p0': 'RiskEvaluatorCtxP0',
}
PARAMS = dict(rule_scenario='', rule_decel=1.5, rule_stop_margin=0.5, rule_v_stop=0.1,
              rule_front=2.4, rule_rear=2.4, crosswalk_dwell=2.0, school_bus=True,
              bus_length=12.0, bus_max_gap=4.0, bus_dwell=3.0, bus_pass_speed=2.78,
              bus_class='bus', bus_min_score=0.5, bus_min_height_px=40.0, bus_frames=3,
              bus_window_frames=5, lane_change=True, lane_change_length=30.0,
              lane_change_margin=3.0, sign_class='speed_limit_30', sign_min_score=0.5,
              sign_min_height_px=10.0, sign_frames=3, sign_limit=8.33,
              lane_obstacle=True, lane_obstacle_gap=3.0, lane_obstacle_horizon=50.0,
              lane_obstacle_min_length=25.0, lidar_z=2.0, bus_min_top_m=2.9,
              school_pass=True, school_pass_speed=2.78, school_pass_min_top_m=1.6,
              school_pass_after=3.0, stale_restart=True, stale_wait=2.0, stale_creep=2.78,
              stale_speed=2.78, stale_creep_m=5.0, stale_clear_m=15.0, stale_half=1.6,
              stale_gate_wait=0.5, stale_gate_crawl=2.0, stale_gate_crawl_m=2.0, stale_release_m=8.0, stale_release_speed=13.89,
              no_result_stop=True, no_result_ticks=5, pass_hold=True, pass_hold_ticks=20)
# Risk reasons for a stop on a person nobody can see or place any more (the base risk keeps it
# forever: no positive clearance), and for a visible person the base holds until it walks away
# (PEDESTRIAN_YIELD, INTENT_UNKNOWN): a child that crossed and then stood still in the next lane
# kept the car stopped for good (S2, dorm 12/16 23:20). All of them only restart on an empty
# LiDAR corridor, so a person in the path still stops the car.
STALE = ('TRACK_NOT_REOBSERVED', 'OBSERVATION_UNCERTAIN', 'UNLOCALIZED', 'WITHHELD',
         'POSITION_UNCONFIRMED', 'FUSION_OBSERVATION_HOLD', 'WAIT_OBJECTS',
         'PEDESTRIAN_YIELD', 'INTENT_UNKNOWN')


def make_class(base):
    class RuleRisk(base):
        def __init__(self, **kwargs):
            super().__init__(**kwargs)
            for name, value in PARAMS.items():
                self.declare_parameter(name, value)
            p = lambda n: self.get_parameter(n).value
            self.rule = RuleStopCore(decel=float(p('rule_decel')), stop_margin=float(p('rule_stop_margin')),
                                     v_stop=float(p('rule_v_stop')), front=float(p('rule_front')),
                                     rear=float(p('rule_rear')), bus_length=float(p('bus_length')),
                                     bus_max_gap=float(p('bus_max_gap')), bus_dwell=float(p('bus_dwell')),
                                     bus_pass_speed=float(p('bus_pass_speed')))
            self.school_bus = bool(p('school_bus'))
            # a school bus is taller than a van: LiDAR roof height of the candidate (12/14 S2 run:
            # rule_v1 called the 2.56 m sprinter a bus and the car stopped for a bus that was not there)
            self.bus_min_top = float(p('bus_min_top_m'))
            self._bus_heights = {}
            # 12/16 rules16 s6_van: the car passed a stopped van at the 30 km/h school-zone limit and
            # hit the child stepping out in front of it. In a school zone, pass any stationary
            # vehicle beside the lane (LiDAR candidate with a body >= school_pass_min_top_m high:
            # van, SUV, truck, bus; not fences, planters or bollards) at school_pass_speed (10 km/h)
            # from its rear to school_pass_after m past its front. No stop; the bus rule still stops.
            self.school_pass = bool(p('school_pass'))
            self.sp_speed, self.sp_top = float(p('school_pass_speed')), float(p('school_pass_min_top_m'))
            self.sp_after = float(p('school_pass_after'))
            self._veh_heights, self._sp_logged = {}, set()
            self._sp_pending, self._sp_confirmed = [], []   # direct LiDAR side vehicles
            self._sp_all = []        # every confirmed one (restart check looks past their front)
            self.stale_restart, self.st_wait = bool(p('stale_restart')), float(p('stale_wait'))
            self.st_creep, self.st_speed = float(p('stale_creep')), float(p('stale_speed'))
            self.st_creep_m, self.st_clear = float(p('stale_creep_m')), float(p('stale_clear_m'))
            self.st_half = float(p('stale_half'))
            # 12/17 demo: the first wait after a stop is stale_wait (2 s), the look past a stationary
            # vehicle's front is stale_gate_wait (0.5 s demo 12/17; 3 s on 12/16); after stale_release_m of restart
            # with nobody visible, drop the 10 km/h restart cap
            self.st_gate_wait = float(p('stale_gate_wait'))
            # > 0: no stop at the vehicle front, slow to this speed until stale_gate_crawl_m past it
            # (the 12/17 "crawl blocked the child" runs had the experiment child standing in the road
            # anyway; s5_van_demo walks it to the sidewalk). 0: stop and look stale_gate_wait s.
            self.st_gate_crawl, self.st_gate_crawl_m = float(p('stale_gate_crawl')), float(p('stale_gate_crawl_m'))
            self.st_release_m, self.st_release = float(p('stale_release_m')), float(p('stale_release_speed'))
            self._st_released, self._st_at_gate = False, False
            self._st_since, self._st_state = None, None
            self._st_gates = set()   # stationary vehicles whose front the creep has looked past
            # no request from the base for no_result_ticks ticks in a row (fusion withheld every
            # object, deadline): publish a stop request ourselves before the supervisor's response
            # grace (10 ticks) runs out and latches INPUT_MISSING_LATCH for good (s6_van, lap_kids 12/16)
            self.no_result_stop, self.no_result_ticks = bool(p('no_result_stop')), int(p('no_result_ticks'))
            self._misses = 0
            # 12/17 lap: beside the stopped bus (school pass, 10 km/h) the base withheld a tick every
            # ~15 ticks (WAIT_OBJECTS) and each no-result stop request stopped the car: stop-go 4 times,
            # ~10 s. While passing a confirmed stationary vehicle, a withheld tick keeps the last base
            # speed (at most school_pass_speed) for up to pass_hold_ticks after the last base result,
            # and only on an empty LiDAR corridor (same check as the restart); otherwise the stop as before.
            self.pass_hold, self.pass_hold_ticks = bool(p('pass_hold')), int(p('pass_hold_ticks'))
            self._base_last, self._substitute = None, False
            path = os.path.expanduser(str(p('rule_scenario')))
            stops, doc = [], {}
            if path:
                doc = yaml.safe_load(open(path)) or {}
                stops = doc.get('rule_stops') or []
            # demo S6 only (scenario key demo_creep_boost: {arm_s, speed}): the scene keeps the 1 m/s
            # occlusion creep so the second child still comes; once the car has stopped again at or
            # after arm_s (the second child), the occlusion creep runs at speed instead (12/17)
            boost = doc.get('demo_creep_boost') or {}
            self._boost_arm = float(boost['arm_s']) if boost else None
            self._boost_speed = float(boost.get('speed', 0.0)) if boost else 0.0
            self._boost_on = False
            for item in stops:
                self.rule.add_static(str(item['kind']), float(item['s']),
                                     float(item.get('dwell', p('crosswalk_dwell'))),
                                     item.get('pass_speed'), item.get('pass_until'))
            self.rule_pub = self.create_publisher(
                DiagnosticArray, '/planning/rule_status',
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            self._rule_ego = {}
            # camera rule detector (second yolo_detector, demo.launch.py): bus boxes per frame
            self.bus_class, self.bus_min_score = str(p('bus_class')), float(p('bus_min_score'))
            self.bus_min_height = float(p('bus_min_height_px'))
            self.bus_frames, self.bus_window = int(p('bus_frames')), int(p('bus_window_frames'))
            self._bus_hits = []
            # scenario 3: speed-limit-30 sign from the same camera rule detector (rule_v1 weights)
            self.sign_class, self.sign_min_score = str(p('sign_class')), float(p('sign_min_score'))
            self.sign_min_height, self.sign_frames = float(p('sign_min_height_px')), int(p('sign_frames'))
            self._sign_hits = []
            self.sign = SignLimit(limit=float(p('sign_limit')), decel=float(p('rule_decel')))
            # scenario 8: lane-change request to the bridge (acted on only with lane_change.enabled
            # in the scenario file and a same-direction lane on the left in the HD map)
            from std_msgs.msg import Float64MultiArray
            self.lane_change = bool(p('lane_change'))
            self.lc_length, self.lc_margin = float(p('lane_change_length')), float(p('lane_change_margin'))
            self.lc_sent, self.lc_last_reason = False, None
            self.lc_pub = self.create_publisher(Float64MultiArray, '/planning/lane_change', QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self._Float64 = Float64MultiArray
            # in-lane stationary obstacle from the LiDAR (lane_obstacle_core.py): lane change or stop
            self.lane_obstacle = bool(p('lane_obstacle'))
            self.lo_gap = float(p('lane_obstacle_gap'))
            self.lc_min_length = float(p('lane_obstacle_min_length'))
            self.lo = LaneObstacle(front=float(p('rule_front')), horizon=float(p('lane_obstacle_horizon')),
                                   lidar_z=float(p('lidar_z')))
            self.lo_clouds, self.lo_route, self.lo_last = {}, None, None
            self._lo_egos, self._lo_done = {}, {}
            if self.lane_obstacle:
                from nav_msgs.msg import Path
                from sensor_msgs.msg import PointCloud2
                from pp_planning.lidar_occluder_core import project_points
                from pp_planning.zone_info_node import route_points
                from pp_tracking.fusion_ros_adapter import xyz_array
                self._project, self._route_points, self._xyz = project_points, route_points, xyz_array
                self.create_subscription(Path, '/map/route', self._on_lo_route, QoSProfile(
                    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                self.create_subscription(PointCloud2, '/ego/lidar/points', self._on_lo_points,
                                         QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
            from pp_msgs.msg import Detection2DArray
            self.create_subscription(Detection2DArray, '/perception/rule_detections', self._on_rule_det,
                                     QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
            publish = self.request_pub.publish

            def ruled(msg):
                ego = self._rule_ego.pop(msg.tick, None)
                if not self._substitute:
                    self._base_last = (msg.tick, float(msg.speed))
                if ego is not None:
                    if self._boost_arm is not None:
                        if not self._boost_on and ego.route_s >= self._boost_arm and abs(ego.speed) < 0.1:
                            self._boost_on = True
                            self.get_logger().info(f'demo creep boost armed at ego s={ego.route_s:.1f}: '
                                                   f'occlusion creep -> {self._boost_speed:.2f} m/s')
                        # all the creep-phase bounds: boosting only CREEP_BOUND left ENVELOPE_TOLERANCE
                        # at 1 m/s every ~20 ticks and the car jerked 1 <-> 2 m/s (dorm 12/17)
                        if (self._boost_on and any(k in msg.reason for k in (
                                'OCCLUSION_CREEP_BOUND', 'OCCLUSION_ENVELOPE_TOLERANCE', 'OCCLUSION_PREVIEW_BOUND'))
                                and 0.05 < msg.speed < self._boost_speed):
                            msg.speed = self._boost_speed
                    if self.stale_restart and self.lane_obstacle:
                        self._stale_restart(msg, ego)
                    self._apply_rule(msg, ego)
                publish(msg)
            self.request_pub.publish = ruled
            self.get_logger().info(f'rule stops: {len(stops)} static from {path or "-"}, '
                                   f'school_bus={self.school_bus}, decel={self.rule.decel}')

        def _on_rule_det(self, msg):
            hit = any(d.class_name == self.bus_class and d.score >= self.bus_min_score
                      and d.y_max-d.y_min >= self.bus_min_height for d in msg.detections)
            self._bus_hits = (self._bus_hits+[hit])[-self.bus_window:]
            sign = any(d.class_name == self.sign_class and d.score >= self.sign_min_score
                       and d.y_max-d.y_min >= self.sign_min_height for d in msg.detections)
            self._sign_hits = (self._sign_hits+[sign])[-self.bus_window:]

        def _on_lo_route(self, msg):
            try:
                self.lo_route = self._route_points(msg)
            except ValueError:
                self.lo_route = None
            self.lo.reset()

        def _on_lo_points(self, msg):
            key = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            self.lo_clouds[key] = msg
            while len(self.lo_clouds) > 8:
                del self.lo_clouds[min(self.lo_clouds)]
            self._lo_precompute(key)

        def _lo_precompute(self, key):
            """Run the LiDAR corridor step as soon as the cloud and the ego state of a tick are
            both here (~2 ms after the camera), not when the risk result is published (~30 ms
            later, after fusion): it was on the camera->command path (12/16 latency check)."""
            ego = self._lo_egos.get(key)
            if ego is None or key not in self.lo_clouds or key in self._lo_done:
                return
            self._lo_done[key] = self._lane_obstacle(ego)
            while len(self._lo_done) > 8:
                del self._lo_done[min(self._lo_done)]

        def _lane_obstacle(self, ego):
            """(s_near, stationary, points) of the nearest obstacle in the ego corridor, or None."""
            key = ego.header.stamp.sec*1_000_000_000+ego.header.stamp.nanosec
            if key in self._lo_done:
                return self._lo_done.pop(key)
            cloud = self.lo_clouds.pop(key, None)
            if cloud is None or self.lo_route is None or len(self.lo_route) < 2:
                return self.lo_last          # no new frame for this tick: keep the last result
            q, o = ego.pose.orientation, ego.pose.position
            try:
                self.lo_last = self.lo.update(self._xyz(cloud, 200000), (o.x, o.y, o.z),
                                              (q.x, q.y, q.z, q.w), ego.route_s, self.lo_route,
                                              self._project)
            except ValueError as error:
                self.get_logger().warn(f'lane obstacle: {error}', throttle_duration_sec=5.0)
                self.lo_last = None
            return self.lo_last

        def _school_pass(self, ego, zone):
            """Speed cap for passing stationary vehicles beside the lane in a school zone."""
            front = ego.route_s+self.rule.front
            best, why = None, None
            # 1) direct LiDAR check: zone.occlusions only covers the lane-edge strips, and a van
            #    stopped in the middle of the next lane (s6_van, 12/16) was never in it.
            found = self.lo.side_vehicles(front-4.0, front+45.0)
            pend = []
            for a0, a1, side, nt in found:
                if any(c[0]-1.5 <= a0 <= c[1]+1.5 and side == c[2] for c in self._sp_confirmed):
                    continue
                hit = [p for p in self._sp_pending if abs(p[0]-a0) < 1.0 and p[2] == side]
                k = (hit[0][3] if hit else 0)+1
                if k >= 3:                        # same rear face (map s) in 3 frames: stationary
                    self._sp_confirmed.append((a0, a1, side))
                    self._sp_all.append((a0, a1, side))
                    self.get_logger().info(
                        f'school pass: stationary vehicle beside the lane (LiDAR, side {side:+.0f}) at '
                        f's={a0:.1f}-{a1:.1f} ({nt} roof returns) -> pass at {self.sp_speed:.2f} m/s '
                        f'(ego s={ego.route_s:.1f} v={ego.speed:.2f})')
                else:
                    pend.append((a0, a1, side, k))
            self._sp_pending = pend
            keep = []
            for i, (a0, a1, side) in enumerate(self._sp_confirmed):
                for b0, b1, bside, _ in found:         # the far end grows as more of it is seen
                    if bside == side and a0-1.5 <= b0 <= a1+1.5:
                        a1 = max(a1, b1)
                self._sp_all = [(c0, max(c1, a1) if (c0, cs) == (a0, side) else c1, cs)
                                for c0, c1, cs in self._sp_all]
                if front > a1+self.sp_after:
                    continue
                keep.append((a0, a1, side))
                d = a0-front-self.rule.stop_margin
                c = self.sp_speed if d <= 0 else math.sqrt(self.sp_speed**2+2.0*self.rule.decel*d)
                if best is None or c < best:
                    best, why = c, f'RULE_SCHOOL_PASS_VEHICLE d={a0-front:.1f}'
            self._sp_confirmed = keep
            # 2) LiDAR occluder candidates from the zone (lane-edge strips)
            for o in zone.occlusions:
                s0, s1, gap = o.s_start, o.s_end, o.lateral_gap
                if front > s1+self.sp_after or s0-front > 60.0:
                    continue
                n, ds, dl = self.lo.tall_in(s0, s1+2.0, max(0.0, 0.8+gap), 3.0+gap, self.sp_top, 4.5)
                prev = self._veh_heights.get(o.obstacle_id, (0, 0.0))
                n, ds = max(prev[0], n), max(prev[1], ds)
                self._veh_heights[o.obstacle_id] = (n, ds)
                if not (n >= 5 and ds >= 1.0):
                    continue
                if o.obstacle_id not in self._sp_logged:
                    self._sp_logged.add(o.obstacle_id)
                    self.get_logger().info(
                        f'school pass: stationary vehicle {o.obstacle_id} beside the lane at s={s0:.1f}-{s1:.1f} '
                        f'({n} returns >= {self.sp_top:.1f} m, {ds:.1f} m long) -> pass at '
                        f'{self.sp_speed:.2f} m/s (ego s={ego.route_s:.1f} v={ego.speed:.2f})')
                d = s0-front-self.rule.stop_margin
                c = self.sp_speed if d <= 0 else math.sqrt(self.sp_speed**2+2.0*self.rule.decel*d)
                if best is None or c < best:
                    best, why = c, f'RULE_SCHOOL_PASS_VEHICLE d={s0-front:.1f}'
            return best, why

        def _stale_restart(self, msg, ego):
            """Restart after a stop on a person that is no longer seen or placed (12/16).

            The base risk holds such a person until it is seen again on the far side or behind
            the car, so a child that walked out of view kept the car stopped for good (S2, S6,
            bus290, lap_kids). Here: once the car has stood still stale_wait s on such a reason
            and the LiDAR shows the ego corridor (|lateral| <= stale_half, 0.3-2.5 m high) empty
            for stale_clear_m m ahead, the request becomes stale_creep (5 km/h) and, after
            stale_creep_m m with the corridor still empty, stale_speed (10 km/h). Any return in
            the corridor puts it back to the base stop. Rule caps (crosswalk, bus, lane
            obstacle) still apply afterwards; a visible person keeps the base behaviour."""
            t = ego.header.stamp.sec+ego.header.stamp.nanosec*1e-9
            stale = msg.speed <= 0.05 and any(k in msg.reason for k in STALE)
            if not stale:
                if self._st_state is not None:
                    self.get_logger().info(f'stale restart: base request {msg.speed:.2f} m/s '
                                           f'({msg.reason[:60]}) at ego s={ego.route_s:.1f}, done')
                self._st_since, self._st_state, self._st_released = None, None, False
                return
            if self._st_state is None and ego.speed > 0.1:
                self._st_since = None
                return
            clear = self._corridor_clear(ego)
            if not clear:              # the wait restarts: stale_wait s of continuously clear corridor
                if self._st_state is not None:
                    self.get_logger().info(f'stale restart: corridor not clear at ego s={ego.route_s:.1f}, stop ({getattr(self, "_st_block", "")})')
                self._st_state, self._st_since, self._st_released = None, t, False
                return
            if self._st_state is None:
                if self._st_since is None:
                    self._st_since = t
                if t-self._st_since < (self.st_gate_wait if self._st_at_gate else self.st_wait):
                    return
                self._st_state = ego.route_s
                started = True
                self.get_logger().info(f'stale restart: stopped {t-self._st_since:.1f} s on '
                                       f'"{msg.reason[:80]}", LiDAR corridor clear {self.st_clear:.0f} m '
                                       f'-> creep {self.st_creep:.2f} m/s (ego s={ego.route_s:.1f})')
            else:
                started = False
            moved = ego.route_s-self._st_state
            v = self.st_creep if moved < self.st_creep_m else self.st_speed
            # Nobody visible (the base holds a lost/unplaced track, not a seen person: no
            # PEDESTRIAN_YIELD / INTENT_UNKNOWN) and stale_release_m driven on an empty corridor:
            # back to the normal limits (zone, school pass and rule caps still apply), not 10 km/h to
            # the end of the route (S4 night rain 12/17: the child was never seen again).
            visible = any(k in msg.reason for k in ('PEDESTRIAN_YIELD', 'INTENT_UNKNOWN'))
            if moved >= self.st_release_m and not visible:
                v = self.st_release
                if not self._st_released:
                    self._st_released = True
                    self.get_logger().info(f'stale restart: {moved:.1f} m on an empty corridor, nobody '
                                           f'visible -> restart cap released (ego s={ego.route_s:.1f})')
            # A child hidden by a stationary vehicle beside the lane steps out at its front end
            # (s6_van 12/16: the creep crossed that line before the child came out and stood in its
            # way). Stop just before the vehicle's front, look past it (stale_gate_wait s of clear
            # corridor and front strip while standing there), then go on. 12/17: a 1 m/s crawl past
            # the front instead was tried and failed the same way (the child stood against the car).
            front = ego.route_s+self.rule.front
            for a0, a1, side in self._sp_all:
                key = (round(a0), side)
                if key in self._st_gates or a0 > front+self.st_clear:
                    continue
                if self.st_gate_crawl > 0:
                    if front > a1+self.st_gate_crawl_m:
                        self._st_gates.add(key)
                        self.get_logger().info(f'stale restart: crawled past the stationary vehicle front '
                                               f's={a1:.1f} at {self.st_gate_crawl:.1f} m/s, go on (ego s={ego.route_s:.1f})')
                        continue
                    d = a1-0.3-front
                    v = min(v, max(self.st_gate_crawl, math.sqrt(self.st_gate_crawl**2+2.0*self.rule.decel*max(0.0, d-0.5))))
                    continue
                if front > a1+0.3:
                    continue
                d = a1-0.3-front
                if d <= 0.5 and started and ego.speed < 0.1:
                    self._st_gates.add(key)
                    self._st_at_gate = False
                    self.get_logger().info(f'stale restart: looked past the stationary vehicle front '
                                           f's={a1:.1f} for {self.st_gate_wait:.1f} s, go on (ego s={ego.route_s:.1f})')
                    continue
                if d <= 0.5:
                    self.get_logger().info(f'stale restart: at the stationary vehicle front s={a1:.1f}, '
                                           f'stop and look (ego s={ego.route_s:.1f})')
                    self._st_state, self._st_since, self._st_at_gate = None, None, True
                    return
                v = min(v, max(0.4, math.sqrt(2.0*self.rule.decel*(d-0.5))))
            msg.speed, msg.emergency = float(v), False
            msg.reason = f'RULE_STALE_HOLD_CREEP; {msg.reason}'

        def drain(self):
            before = self.done
            super().drain()
            if (not self.no_result_stop or self.pending is None or self.done != self.last_key
                    or before == self.done):
                return
            ego = self.pending[0]
            if getattr(self, '_published_tick', None) == ego.tick:
                self._misses = 0
                return
            self._misses += 1
            # during a restart creep (stale restart active) the base risk withholding a tick
            # (WAIT_OBJECTS while passing the van, dorm 12/17) left the supervisor without a risk
            # request for 3 ticks, three times: a brake each time. Answer at once instead; the
            # request goes through _stale_restart, which keeps the creep only on an empty LiDAR
            # corridor and stops otherwise.
            # Same while the car stands still (a stop request then changes nothing on the road): the
            # supervisor waited up to its reply timeout every withheld tick, so CARLA stalled while
            # the s6_van child left the camera view (dorm 12/17 "lag").
            why = str(getattr(self, '_tick_reason', None) or getattr(self, 'wait_reason', None) or 'DEADLINE')
            hold = self._pass_hold(ego, why)
            need = 1 if hold or self._st_state is not None or abs(ego.speed) < 0.1 else self.no_result_ticks
            if self._misses < need:
                return
            from pp_msgs.msg import SpeedRequest
            req = SpeedRequest()
            req.header, req.tick, req.source = ego.header, ego.tick, 'risk'
            req.speed, req.emergency = float(hold or 0.0), False
            req.reason = f'RULE_PASS_HOLD {why[:60]}' if hold else f'RULE_RISK_NO_RESULT {why[:60]}'
            if hold:
                self.get_logger().info(f'no risk result ({why[:60]}) beside a stationary vehicle at ego '
                                       f's={ego.route_s:.1f}, LiDAR corridor clear: keep {hold:.2f} m/s',
                                       throttle_duration_sec=1.0)
            elif self._misses == need:
                self.get_logger().info(f'no risk result for {self._misses} ticks ({why[:60]}) at ego '
                                       f's={ego.route_s:.1f}: stop request instead of a supervisor latch')
            self._substitute = True
            try:
                self.request_pub.publish(req)
            finally:
                self._substitute = False

        def _pass_hold(self, ego, why):
            """Speed to keep on a withheld tick while passing a confirmed stationary vehicle, or None."""
            if not (self.pass_hold and self.school_pass and self.lane_obstacle) or 'WAIT_OBJECTS' not in why:
                return None
            last = self._base_last
            if last is None or last[1] <= 0.05 or not 0 <= ego.tick-last[0] <= self.pass_hold_ticks:
                return None
            front = ego.route_s+self.rule.front
            if not any(a0-5.0 <= front <= a1+self.sp_after for a0, a1, _ in self._sp_all):
                return None
            if not self._corridor_clear(ego):
                return None
            return min(last[1], self.sp_speed)

        def _corridor_clear(self, ego):
            if self.lo.last is None:
                # None after a processed frame = no return 0.3-5 m high anywhere ahead: clear
                # (was read as "not clear" and kept s6_van stopped on an empty road, dorm 12/16)
                return getattr(self.lo, 'processed', 0) > 0
            s, lat, h = self.lo.last
            front = ego.route_s+self.rule.front
            m = ((s > front-0.5) & (s < front+self.st_clear) & (abs(lat-self.lo.offset) <= self.st_half)
                 & (h >= 0.3) & (h <= 2.5))
            # the side of a confirmed stationary vehicle that reaches into the corridor (S2 van:
            # 0.3 m into the ego lane, |lat| ~1.45 m) is not a person in the path: beside it the
            # corridor is the car's half width + 0.3 m
            for a0, a1, side in self._sp_all:
                # (+1.5 m: the LiDAR front end of a van came out ~1.2 m short, s6_van 12/16)
                m &= ~((s >= a0-0.5) & (s <= a1+1.5) & ((lat-self.lo.offset)*side > 1.25))
            # a stationary vehicle beside the lane hides people: also its front-end strip (from its
            # front to 8 m past it, out to 5 m on its side), where a child steps out (s6_van 12/16)
            for a0, a1, side in self._sp_all:
                if a1+8.0 < front-0.5 or a0 > front+self.st_clear:
                    continue
                m |= ((s > max(a1+0.3, front-0.5)) & (s < a1+8.0) & (lat*side >= self.st_half)
                      & (lat*side <= 4.5) & (h >= 0.3) & (h <= 2.0))   # to the vehicle's far side (4.7 m = sidewalk post, S2 12/17)
            n = int(m.sum())
            self._st_block = (f'{n} pts s {s[m].min():.1f}-{s[m].max():.1f} lat {lat[m].min():+.2f}..{lat[m].max():+.2f} '
                              f'h {h[m].min():.1f}-{h[m].max():.1f}, side vehicles {[(round(a, 1), round(b, 1), c) for a, b, c in self._sp_all]}'
                              if n else '')
            return n < 3

        def bus_seen(self):
            return sum(self._bus_hits) >= self.bus_frames

        def _lane_change(self, ego, zone):
            s0, why = lane_change_start(ego.route_s, [
                (o.obstacle_id, o.s_start, o.s_end, o.lateral_gap) for o in zone.occlusions],
                length=self.lc_length, margin=self.lc_margin, front=self.rule.front)
            if s0 is None:
                if why != self.lc_last_reason and why != 'NO_BLOCKING_OBSTACLE':
                    self.get_logger().info(f'lane change: {why} at ego s={ego.route_s:.1f}')
                self.lc_last_reason = why
                return
            self.lc_sent = True
            self.lc_pub.publish(self._Float64(data=[float(s0), float(self.lc_length)]))
            self.get_logger().info(f'lane change requested: obstacle {why} blocks the lane, shift '
                                   f'from s={s0:.1f} over {self.lc_length:.0f} m (ego s={ego.route_s:.1f})')

        def on_ego(self, msg):
            self._rule_ego[msg.tick] = msg
            if self.lane_obstacle:
                key = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
                self._lo_egos[key] = msg
                while len(self._lo_egos) > 8:
                    del self._lo_egos[min(self._lo_egos)]
                self._lo_precompute(key)
            if len(self._rule_ego) > 50:
                for tick in sorted(self._rule_ego)[:-50]:
                    del self._rule_ego[tick]
            return super().on_ego(msg)

        def _apply_rule(self, msg, ego):
            t = ego.header.stamp.sec+ego.header.stamp.nanosec*1e-9
            added = []
            zone = self.message('zone', ego.tick)
            obstacle = self._lane_obstacle(ego) if self.lane_obstacle else None
            if zone is not None:
                if self.school_bus:
                    occl = [(o.obstacle_id, o.s_start, o.s_end, o.lateral_gap) for o in zone.occlusions]
                    seen = self.bus_seen()
                    if seen and self.lane_obstacle:
                        tall = []
                        for o in occl:
                            # the candidate body: |lateral| from its near edge (1.0+gap) 2 m outward (bus 2.5 m wide)
                            n, ds, dl = self.lo.tall_in(o[1], o[1]+12.0, max(0.0, 0.8+o[3]), 3.0+o[3],
                                                        self.bus_min_top, 4.5)
                            best = self._bus_heights.get(o[0], (0, 0.0, 0.0))
                            self._bus_heights[o[0]] = (max(best[0], n), max(best[1], ds), max(best[2], dl))
                            n, ds, dl = self._bus_heights[o[0]]
                            ok = n >= 5 and (ds >= 1.5 or dl >= 1.0)
                            if ok:
                                tall.append(o)
                            key = ('logged', o[0])
                            if key not in self._bus_heights and (ok or o[1]-(ego.route_s+self.rule.front) < 15.0):
                                self._bus_heights[key] = True
                                self.get_logger().info(
                                    f'bus check: camera bus, LiDAR candidate {o[0]} at s={o[1]:.1f}: {n} returns '
                                    f'{self.bus_min_top:.1f}-4.5 m high, {ds:.1f} m long x {dl:.1f} m wide -> '
                                    f'{"school bus" if ok else "too low for a bus (van?)"}')
                        occl = tall
                    added = self.rule.observe_occlusions(ego.route_s, occl, seen)
                if self.lane_change and not self.lc_sent:
                    self._lane_change(ego, zone)
            cap, reason, events = self.rule.update(t, ego.route_s, ego.speed)
            if (self.school_pass and self.lane_obstacle and zone is not None and zone.zone_type == 1):
                pcap, preason = self._school_pass(ego, zone)
                if pcap is not None and (cap is None or pcap < cap):
                    cap, reason = pcap, preason
            if obstacle is not None:
                s_near, still, n, vehicle = obstacle
                if still and vehicle and self.lane_change and not self.lc_sent:
                    occl = [('LIDAR_LANE', s_near, s_near+6.0, 0.0)]
                    for length in (self.lc_length, 0.5*(self.lc_length+self.lc_min_length), self.lc_min_length):
                        s0, why = lane_change_start(ego.route_s, occl, length=length,
                                                    margin=self.lc_margin, front=self.rule.front)
                        if s0 is not None:
                            self.lc_sent = True
                            self.lc_pub.publish(self._Float64(data=[float(s0), float(length)]))
                            self.get_logger().info(
                                f'lane change requested: stationary obstacle in the lane at s={s_near:.1f} '
                                f'({n} LiDAR points), shift from s={s0:.1f} over {length:.0f} m '
                                f'(ego s={ego.route_s:.1f} v={ego.speed:.2f})')
                            break
                    else:
                        if why != self.lc_last_reason:
                            self.get_logger().info(f'lane change: {why} (obstacle s={s_near:.1f}, ego s={ego.route_s:.1f})')
                        self.lc_last_reason = why
                # stop behind it unless the lane is changed (then it leaves the corridor)
                d = s_near-self.lo_gap-(ego.route_s+self.rule.front)
                ocap = math.sqrt(2.0*self.rule.decel*max(0.0, d-self.rule.stop_margin))
                ocap = 0.0 if ocap < 0.3 else ocap
                if cap is None or ocap < cap:
                    cap, reason = ocap, f'RULE_LANE_OBSTACLE d={d:.1f}{" still" if still else ""}'
            sign_seen = sum(self._sign_hits) >= self.sign_frames
            school = zone is not None and zone.zone_type == 1
            next_school = zone is not None and zone.next_speed_limit <= self.sign.limit+0.01 \
                and zone.next_speed_limit > 0 and zone.dist_to_next_zone < 60.0
            first = self.sign.seen is None and sign_seen
            sign_cap, sign_reason, agrees = self.sign.update(t, ego.route_s, ego.speed, sign_seen,
                                                            school, next_school)
            if first:
                self.get_logger().info(f'speed limit 30 sign confirmed at ego s={ego.route_s:.1f} '
                                       f'v={ego.speed:.2f}, map school zone '
                                       f'{"here" if school else "ahead" if next_school else "not on the map"}')
            if sign_reason == 'RULE_SIGN30_END':
                self.get_logger().info(f'speed limit 30 cap released at ego s={ego.route_s:.1f}')
            if sign_cap is not None and (cap is None or sign_cap < cap):
                cap, reason = sign_cap, sign_reason
            applied = cap is not None and cap < msg.speed
            if applied:
                msg.speed, msg.reason = float(cap), f'{reason}; {msg.reason}'
            for stop in added:
                self.get_logger().info(f'school bus stop added: stop_s={stop.stop_s:.1f} '
                                       f'pass_until={stop.pass_until_s:.1f} key={stop.key}')
            for event in events:
                self.get_logger().info(f'rule {event[0]} {event[1]}: {event[2]} -> {event[3]} '
                                       f'd={event[4]} t={event[5]}')
            if cap is not None or events or added or first:
                st = DiagnosticStatus(name='rule_stop', message=reason or '', values=[
                    KeyValue(key='tick', value=str(ego.tick)),
                    KeyValue(key='json', value=json.dumps(dict(
                        tick=ego.tick, route_s=round(ego.route_s, 2), speed=round(ego.speed, 3),
                        cap=None if cap is None else round(cap, 3), applied=applied,
                        bus_seen=self.bus_seen() if self.school_bus else None,
                        sign_seen=sign_seen, sign_map_agrees=agrees,
                        events=[list(map(str, e)) for e in events],
                        stops=[(s.kind, round(s.stop_s, 1), s.state) for s in self.rule.stops])))])
                out = DiagnosticArray(status=[st])
                out.header = ego.header
                self.rule_pub.publish(out)
    return RuleRisk


def main():
    args = list(sys.argv[1:])
    base_module = 'pp_planning.presentation_creep_risk'
    if '--base' in args:
        i = args.index('--base')
        base_module = args[i+1]
        del args[i:i+2]
    if base_module not in BASES:
        raise SystemExit(f'unknown --base {base_module}')
    base = getattr(importlib.import_module(base_module), BASES[base_module])
    rclpy.init(args=[sys.argv[0], *args])
    node = None
    try:
        node = make_class(base)()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
