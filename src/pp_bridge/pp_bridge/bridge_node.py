#!/usr/bin/env python3
"""carla_bridge — CARLA 0.9.15 <-> ROS 2 Humble (docs/interfaces.md).

Per tick (lockstep):
  1. world.tick()
  2. publish /clock, /ego/camera/front/*, /ego/lidar/points, /ego/state, /tf, /sim/gt/actors
  3. wait for /control/target_speed with the same tick (real-time timeout -> max brake)
  4. apply it through the LocalPlanner (PID) and publish /control/cmd
One-shot (transient_local): /map/route, /map/zones, /map/static_obstacles, /tf_static
"""
import array
import math
import os
import queue
import sys
import time
import traceback
from collections import deque

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from pp_msgs.msg import (Actor, ActorArray, ControlCmd, DrivingMode, EgoState, FaultEvent, Obstacle,
                         ObstacleArray, SimEvent, TargetSpeed, VisibleSegment, VisibleSegmentArray,
                         Zone, ZoneMap)

from . import gt_vis
from .controller import Gains, OwnController

from .conversions import (euler_to_quat, loc_to_ros, make_tf, ros_mount_to_carla, rot_to_ros,
                          to_time_msg, transform_to_pose, vec_to_ros)
from .route import Route
from .scenario import MultiScene, ParkedCrossing, initialize_scenario_velocity
from .dressing import SchoolDressing
from .traffic import Traffic
from .weather import SceneWeather

DT = 0.05
QOS_TICK = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST)
QOS_EVENT = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)  # late joiners (rosbag) get past events
QOS_LATCH = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.TRANSIENT_LOCAL)
GT_VIS_RANGE = 100.0  # m, actors farther than this from the camera are not projected
ZONE_TYPES = {'GENERAL': Zone.GENERAL, 'SCHOOL_ZONE': Zone.SCHOOL_ZONE,
              'RESIDENTIAL': Zone.RESIDENTIAL}


def _bytes_to_uint8_array(b):
    # assigning `bytes` to a uint8[] field is very slow in rclpy (per-element check)
    a = array.array('B')
    a.frombytes(b)
    return a


class CarlaBridge(Node):
    def __init__(self):
        super().__init__('carla_bridge')
        P = self.declare_parameter
        # connection / run
        P('host', '127.0.0.1'); P('port', 2000)
        P('carla_pythonapi', '~/carla/PythonAPI/carla')
        P('scenario_file', '')
        P('ego_blueprint', 'vehicle.lincoln.mkz_2020')
        P('wait_for_command', True)       # lockstep (experiments). false = demo only
        P('command_timeout', 1.0)         # s, real time
        P('command_delay_ticks', 0)
        P('sensor_timeout', 1.0)          # s, real time
        P('realtime', False)              # pace ticks to wall clock (demo / watching)
        P('realtime_rate', 1.0)           # with realtime: sim speed / wall clock (0.25 = 4x slower)
        P('follow_spectator', True)
        P('exit_on_finish', True)
        P('max_ticks', 0)                 # 0 = until route end
        P('max_brake_pid', 0.5)           # LocalPlanner PID brake limit (emergency uses 1.0)
        P('controller', 'lp')             # lp = CARLA LocalPlanner + PID, own = pp_bridge/controller.py
        for k, v in vars(Gains()).items():  # own.* gains (defaults in controller.Gains)
            P(f'own.{k}', float(v))
        P('start_delay', 2.0)             # s (wall) before the first tick: lets rosbag/nodes discover topics
        P('gt_visibility', False)         # instance-segmentation camera -> visible pixels/bbox in /sim/gt/actors
        # sensors (sensors.yaml) — mount in base_link, ROS convention, degrees
        for s, d in (('camera_front', dict(x=1.5, y=0.0, z=1.6)),
                     ('lidar_top', dict(x=0.0, y=0.0, z=2.0))):
            for k in ('x', 'y', 'z'):
                P(f'{s}.{k}', d[k])
            for k in ('roll', 'pitch', 'yaw'):
                P(f'{s}.{k}', 0.0)
        P('camera_front.width', 1280); P('camera_front.height', 720); P('camera_front.fov', 90.0)
        P('lidar_top.channels', 32); P('lidar_top.range', 50.0)
        P('lidar_top.points_per_second', 640000)
        P('lidar_top.upper_fov', 10.0); P('lidar_top.lower_fov', -30.0)
        self.p = lambda n: self.get_parameter(n).value

        api = os.path.expanduser(self.p('carla_pythonapi'))
        if api not in sys.path:
            sys.path.insert(0, api)
        import carla  # noqa: E402
        from agents.navigation.local_planner import LocalPlanner, RoadOption  # noqa: E402
        self.carla, self.LocalPlanner, self.RoadOption = carla, LocalPlanner, RoadOption

        sf = os.path.expanduser(self.p('scenario_file'))
        if not sf or not os.path.isfile(sf):
            raise RuntimeError(f'scenario_file not found: "{sf}"')
        with open(sf) as f:
            self.scn = yaml.safe_load(f)
        self.get_logger().info(f'scenario {self.scn.get("id")} from {sf}')

        # publishers
        self.pub_clock = self.create_publisher(Clock, '/clock', QOS_TICK)
        self.pub_img = self.create_publisher(Image, '/ego/camera/front/image_raw', QOS_TICK)
        self.pub_info = self.create_publisher(CameraInfo, '/ego/camera/front/camera_info', QOS_TICK)
        self.pub_lidar = self.create_publisher(PointCloud2, '/ego/lidar/points', QOS_TICK)
        self.pub_state = self.create_publisher(EgoState, '/ego/state', QOS_TICK)
        self.pub_cmd = self.create_publisher(ControlCmd, '/control/cmd', QOS_TICK)
        self.pub_gt = self.create_publisher(ActorArray, '/sim/gt/actors', QOS_TICK)
        self.pub_seg = self.create_publisher(VisibleSegmentArray, '/sim/gt/segments', QOS_TICK)
        self.pub_event = self.create_publisher(SimEvent, '/sim/events', QOS_EVENT)
        self.pub_fault = self.create_publisher(FaultEvent, '/sim/fault', QOS_EVENT)
        self.faults = [dict(f, active=False, done=False) for f in (self.scn.get('faults') or [])]
        self.vis_checked = False
        self.vis_stats = [0, 0, 0]   # segments, matched to an actor, ticks
        self.collisions = queue.Queue()
        self.pub_route = self.create_publisher(Path, '/map/route', QOS_LATCH)
        self.pub_zones = self.create_publisher(ZoneMap, '/map/zones', QOS_LATCH)
        self.pub_obst = self.create_publisher(ObstacleArray, '/map/static_obstacles', QOS_LATCH)
        self.tf_br = TransformBroadcaster(self)
        self.static_br = StaticTransformBroadcaster(self)
        # subscriptions
        self.cmd_by_tick = {}
        self.latest_cmd = None
        self.create_subscription(TargetSpeed, '/control/target_speed', self._on_cmd, QOS_TICK)
        self.mode = None
        self.create_subscription(DrivingMode, '/system/mode', self._on_mode, QOS_TICK)
        # scenario 8: lane-change request (route s where the shift starts) from the planner
        # (pp_integration/rule_risk.py); acted on only if the scenario has lane_change.enabled
        self.lane_change_req = None
        self.lane_change_done = False
        from std_msgs.msg import Float64MultiArray
        # [s0, length]: the planner picks the shift length it planned with (30 m, shorter if late)
        self.create_subscription(Float64MultiArray, '/planning/lane_change',
                                 lambda m: setattr(self, 'lane_change_req', tuple(float(v) for v in m.data)),
                                 QOS_LATCH)

        # CARLA
        self.client = carla.Client(self.p('host'), self.p('port'))
        self.client.set_timeout(60.0)
        town = self.scn['town']
        world = self.client.get_world()
        if not world.get_map().name.endswith(town):
            self.get_logger().info(f'loading {town} ...')
            world = self.client.load_world(town)
        self.world = world
        self.map = world.get_map()
        self.original_settings = world.get_settings()
        self.ego = None
        self.sensors = []
        self.queues = {}
        self.scenario = None
        self.weather = None
        self.base_lights = 0
        self.traffic = None
        self.dressing = None
        self.evaluation_capture = None

    # ── callbacks ─────────────────────────────────────────
    def _on_cmd(self, msg):
        self.cmd_by_tick[msg.tick] = msg
        self.latest_cmd = msg

    def _on_mode(self, msg):
        self.mode = msg.mode

    # ── setup ─────────────────────────────────────────────
    def setup(self):
        carla, p = self.carla, self.p
        s = self.world.get_settings()
        s.synchronous_mode = True
        s.fixed_delta_seconds = DT
        s.substepping = True
        s.max_substep_delta_time = 0.01
        s.max_substeps = 10
        self.world.apply_settings(s)
        seed = int(self.scn.get('seed', 0))
        self.world.set_pedestrians_seed(seed)
        # weather (S5) before anything is spawned; restored in cleanup()
        self.weather = SceneWeather(carla, self.world, self.scn.get('weather'), self.get_logger())
        self.weather.apply()
        # traffic lights: the stack does not read signals (out of scope). The one-lap route passes
        # signalled junctions, so the scenario can hold every light green ("traffic_lights: green")
        # instead of letting the car run a red light. Restored (unfrozen) in cleanup().
        self.lights_frozen = False
        if str(self.scn.get('traffic_lights', '')).lower() == 'green':
            for tl in self.world.get_actors().filter('traffic.traffic_light'):
                tl.set_state(carla.TrafficLightState.Green)
                tl.set_green_time(10000.0)
            self.world.freeze_all_traffic_lights(True)
            self.lights_frozen = True
            self.get_logger().info('traffic lights: all green and frozen for this scenario')
        self.world.tick()

        # route + ego
        rc = self.scn['route']
        spawn_tf = self.map.get_spawn_points()[rc['start_spawn_index']]
        self.route = Route(carla, self.map, spawn_tf.location, rc['length'], rc.get('step', 2.0),
                           lane_shift=int(rc.get('lane_shift', 0)), turns=rc.get('turns'))
        start_wp = self.route.wps[0]
        # route.ego_offset: ego drives this many m left (+) of the lane centre (R1, own only)
        self.ego_offset = float(rc.get('ego_offset', 0.0))
        if self.ego_offset and p('controller') != 'own':
            raise RuntimeError('route.ego_offset needs controller:=own '
                               '(LocalPlanner follows the lane centre)')
        start_loc, _ = self.route.offset_location(0.0, -self.ego_offset, dz=0.5)
        ego_tf = carla.Transform(start_loc, start_wp.transform.rotation)
        bp = self.world.get_blueprint_library().find(p('ego_blueprint'))
        bp.set_attribute('role_name', 'ego_vehicle')
        self.ego = self.world.spawn_actor(bp, ego_tf)
        self.ego_half_len = self.ego.bounding_box.extent.x
        ls = carla.VehicleLightState
        if self.weather.headlights():
            self.base_lights = int(ls.Position) | int(ls.LowBeam)
            self.ego.set_light_state(ls(self.base_lights))
            self.get_logger().info('ego headlights ON (low beam)')
        self.get_logger().info(f'route {self.route.length:.1f} m from spawn point '
                               f'{rc["start_spawn_index"]} ({len(self.route.wps)} waypoints), '
                               f'road {self.route.start_lane[0]} lane {self.route.start_lane[1]}'
                               + (f', ego line {self.ego_offset:+.2f} m left of lane centre'
                                  if self.ego_offset else ''))

        # scenario actors
        if self.scn.get('events'):   # one-lap route: several occluder / pedestrian events
            self.scenario = MultiScene(carla, self.world, self.route, self.scn, self.get_logger())
            self.scenario.spawn()
            self._log_clearance('as placed', self.scenario.occluder_lateral)
        elif self.scn.get('occluder'):
            self.scenario = ParkedCrossing(carla, self.world, self.route, self.scn, self.get_logger())
            self.scenario.spawn()
            self._log_clearance('as placed', self.scenario.occluder_lateral)
        if self.scn.get('school_dressing'):  # props + children on the sidewalk (12/15)
            self.dressing = SchoolDressing(carla, self.world, self.route, self.scn['school_dressing'],
                                           self.get_logger())
            self.dressing.spawn()
        if self.scn.get('traffic'):  # data-collection scenes: background vehicles + walkers
            self.traffic = Traffic(carla, self.client, self.world, self.scn['traffic'],
                                   seed, self.get_logger())
            self.traffic.spawn(self.ego, self.route)

        # sensors
        self._spawn_sensors()
        for _ in range(int(self.scn.get('settle_ticks', 20))):  # let actors settle on the ground
            self.world.tick()
        if self.scenario:
            self.scenario.check_settled()
            self._log_clearance('after settle', self.scenario.occluder_settled_lateral)
        for q in self.queues.values():
            while not q.empty():
                q.get_nowait()

        # controller, runs inside the bridge: LocalPlanner + PID (lp) or our own (own)
        self.own = None
        self.lp = None
        if p('controller') == 'own':
            phys = self.ego.get_physics_control()
            w = phys.wheels  # positions in cm, world frame: front pair first
            front = ((w[0].position.x + w[1].position.x) / 2, (w[0].position.y + w[1].position.y) / 2)
            rear = ((w[2].position.x + w[3].position.x) / 2, (w[2].position.y + w[3].position.y) / 2)
            wheelbase = math.hypot(front[0] - rear[0], front[1] - rear[1]) / 100.0
            max_steer = float(w[0].max_steer_angle)
            gains = Gains(**{k: float(p(f'own.{k}')) for k in vars(Gains())})
            self.own = OwnController(self.route.drive_xy(self.ego_offset), DT, wheelbase,
                                     max_steer, gains)
            self.own.reset(0.0)
            self.get_logger().info(f'controller: own (Stanley + speed profile + PID), wheelbase '
                                   f'{wheelbase:.2f} m, max steer {max_steer:.0f} deg, gains {vars(gains)}')
        elif p('controller') == 'lp':
            self.lp = self.LocalPlanner(self.ego, opt_dict={
                'dt': DT, 'target_speed': 0.0, 'sampling_radius': 2.0,
                'max_brake': float(p('max_brake_pid'))})
            self.lp.set_global_plan(self.route.global_plan(self.RoadOption),
                                    stop_waypoint_creation=True, clean_queue=True)
            self.get_logger().info('controller: lp (CARLA LocalPlanner + PID)')
        else:
            raise RuntimeError(f'controller must be lp or own, got "{p("controller")}"')
        self.cmd_hist = deque(maxlen=int(p('command_delay_ticks')) + 1)

        stamp = to_time_msg(self.world.get_snapshot().timestamp.elapsed_seconds)
        self._publish_static_tf(stamp)
        self._publish_map(stamp)

    def _spawn_sensors(self):
        carla, p = self.carla, self.p
        lib = self.world.get_blueprint_library()

        def mount(name):
            return [p(f'{name}.{k}') for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]

        cam_bp = lib.find('sensor.camera.rgb')
        cam_bp.set_attribute('image_size_x', str(p('camera_front.width')))
        cam_bp.set_attribute('image_size_y', str(p('camera_front.height')))
        cam_bp.set_attribute('fov', str(p('camera_front.fov')))
        cam_bp.set_attribute('sensor_tick', '0.0')
        cam = self.world.spawn_actor(cam_bp, ros_mount_to_carla(carla, *mount('camera_front')),
                                     attach_to=self.ego)

        li_bp = lib.find('sensor.lidar.ray_cast')
        li_bp.set_attribute('channels', str(p('lidar_top.channels')))
        li_bp.set_attribute('range', str(p('lidar_top.range')))
        li_bp.set_attribute('rotation_frequency', str(1.0 / DT))
        li_bp.set_attribute('points_per_second', str(p('lidar_top.points_per_second')))
        li_bp.set_attribute('upper_fov', str(p('lidar_top.upper_fov')))
        li_bp.set_attribute('lower_fov', str(p('lidar_top.lower_fov')))
        li_bp.set_attribute('sensor_tick', '0.0')
        lidar = self.world.spawn_actor(li_bp, ros_mount_to_carla(carla, *mount('lidar_top')),
                                       attach_to=self.ego)

        for name, sen in (('camera', cam), ('lidar', lidar)):
            q = queue.Queue()
            sen.listen(q.put)
            self.sensors.append(sen)
            self.queues[name] = q

        if p('gt_visibility'):
            ib = lib.find('sensor.camera.instance_segmentation')
            ib.set_attribute('image_size_x', str(p('camera_front.width')))
            ib.set_attribute('image_size_y', str(p('camera_front.height')))
            ib.set_attribute('fov', str(p('camera_front.fov')))
            ib.set_attribute('sensor_tick', '0.0')
            inst = self.world.spawn_actor(ib, ros_mount_to_carla(carla, *mount('camera_front')),
                                          attach_to=self.ego)
            q = queue.Queue()
            inst.listen(q.put)
            self.sensors.append(inst)
            self.queues['inst'] = q
            self.get_logger().info('GT visibility camera (instance segmentation) ON')

        col = self.world.spawn_actor(lib.find('sensor.other.collision'), carla.Transform(),
                                     attach_to=self.ego)
        col.listen(self.collisions.put)
        self.sensors.append(col)

        w, h, fov = p('camera_front.width'), p('camera_front.height'), p('camera_front.fov')
        f = w / (2.0 * math.tan(math.radians(fov) / 2.0))
        self.cam_k = (f, w / 2.0, h / 2.0, w, h)
        ci = CameraInfo()
        ci.header.frame_id = 'camera_front_optical'
        ci.width, ci.height = w, h
        ci.distortion_model = 'plumb_bob'
        ci.d = [0.0] * 5
        ci.k = [f, 0.0, w / 2.0, 0.0, f, h / 2.0, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [f, 0.0, w / 2.0, 0.0, 0.0, f, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.camera_info = ci

    def _publish_static_tf(self, stamp):
        p = self.p
        tfs = []
        for name in ('camera_front', 'lidar_top'):
            xyz = (p(f'{name}.x'), p(f'{name}.y'), p(f'{name}.z'))
            q = euler_to_quat(*(math.radians(p(f'{name}.{k}')) for k in ('roll', 'pitch', 'yaw')))
            tfs.append(make_tf(stamp, 'base_link', name, xyz, q))
        tfs.append(make_tf(stamp, 'camera_front', 'camera_front_optical', (0.0, 0.0, 0.0),
                           euler_to_quat(-math.pi / 2, 0.0, -math.pi / 2)))
        self.static_br.sendTransform(tfs)

    def _log_clearance(self, when, occluder_lateral):
        """Side clearance ego <-> occluder on the driving line (bounding boxes; mirrors stick
        out ~0.2 m more on each car, so keep this >= ~0.5 m)."""
        ego_w = 2.0 * self.ego.bounding_box.extent.y
        clear = occluder_lateral - self.scenario.occluder_width / 2.0 - (ego_w / 2.0 - self.ego_offset)
        msg = (f'side clearance to occluder {clear:.2f} m {when} (boxes, ego width {ego_w:.2f} m, '
               f'ego line {self.ego_offset:+.2f} m)')
        if clear < 0.5:
            self.get_logger().warn(msg + ' < 0.5 m: the ego may touch it')
        else:
            self.get_logger().info(msg)

    def _publish_route(self, stamp):
        # route.xy is the lane centre, or the shifted line after a scenario-8 lane change
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = 'map'
        for (x, y), wp in zip(self.route.xy, self.route.wps):
            ps = PoseStamped()
            ps.header = path.header
            tf = wp.transform
            ps.pose = transform_to_pose(self.carla.Transform(
                self.carla.Location(x=x, y=y, z=tf.location.z), tf.rotation))
            path.poses.append(ps)
        self.pub_route.publish(path)

    def _maybe_lane_change(self, stamp, frame):
        """Scenario 8: shift the route (controller path, route_s, /map/route) into the left lane
        once the planner asks for it. The bridge only checks the HD map (a same-direction lane
        exists on the left); the decision (lane blocked by a stationary vehicle) is the planner's."""
        cfg = self.scn.get('lane_change') or {}
        if self.lane_change_req is None or self.lane_change_done or not cfg.get('enabled'):
            return
        self.lane_change_done = True
        req = self.lane_change_req
        s0 = req[0]
        length = req[1] if len(req) > 1 else float(cfg.get('length', 30.0))
        hold = cfg.get('return_after')       # m in the left lane before coming back (None: stay)
        hold = None if hold is None else float(hold)
        width = self.route.change_lane_left(s0, length, hold)
        if width is None:
            self.get_logger().warn(f'lane change at s={s0:.1f} refused: no same-direction lane on the left')
            self._event(stamp, frame, 'lane_change_refused', 0, s0, 'no left lane')
            return
        if self.own is not None:
            self.own.set_path(self.route.drive_xy(self.ego_offset))
        self._publish_route(stamp)
        back = '' if hold is None else f', back from s={s0 + length + hold:.1f}'
        self.get_logger().info(f'lane change: left {width:.2f} m from s={s0:.1f} over {length:.0f} m{back}')
        self._event(stamp, frame, 'lane_change', 0, s0, f'left {width:.2f} m over {length:.0f} m{back}')

    def _publish_map(self, stamp):
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = 'map'
        self._publish_route(stamp)

        zm = ZoneMap()
        zm.header.stamp = stamp
        zm.header.frame_id = 'map'
        for z in self.scn.get('zones', []):
            zm.zones.append(Zone(type=ZONE_TYPES[z['type']], s_start=float(z['s_start']),
                                 s_end=float(z['s_end']), speed_limit=float(z['speed_limit'])))
        self.pub_zones.publish(zm)

        oa = ObstacleArray()
        oa.header.stamp = stamp
        oa.header.frame_id = 'map'
        if self.scenario:
            for oid, tf, ext in self.scenario.static_obstacles():
                o = Obstacle(id=oid, pose=transform_to_pose(tf))
                o.size.x, o.size.y, o.size.z = 2 * ext.x, 2 * ext.y, 2 * ext.z
                oa.obstacles.append(o)
        self.pub_obst.publish(oa)

    # ── events ────────────────────────────────────────────
    def _event(self, stamp, frame, event, actor_id=0, value=0.0, detail=''):
        m = SimEvent()
        m.header.stamp = stamp
        m.header.frame_id = 'map'
        m.tick = frame
        m.event, m.actor_id, m.value, m.detail = event, int(actor_id), float(value), detail
        self.pub_event.publish(m)
        self.get_logger().info(f'[event] tick {frame} {event} {detail}')

    def _drain_collisions(self, stamp, frame):
        while not self.collisions.empty():
            c = self.collisions.get_nowait()
            if c.other_actor is not None and c.other_actor.id in self.reported_collisions:
                continue
            other = c.other_actor
            oid = other.id if other is not None else 0
            self.reported_collisions.add(oid)  # report each partner once
            imp = c.normal_impulse
            self._event(stamp, frame, 'collision', oid,
                        (imp.x ** 2 + imp.y ** 2 + imp.z ** 2) ** 0.5,
                        f'ego hit {other.type_id if other is not None else "unknown"}')

    # ── ground-truth visibility (evaluation / auto-labeling only) ──
    def _visibility(self, data, actors):
        """-> (segments, {actor_id: segment}). Segments come from the instance-segmentation image;
        each is matched to an actor by 3D bounding-box projection (instance id != actor id)."""
        segs = gt_vis.segments(data.raw_data, data.height, data.width)
        if not segs:
            return segs, {}
        f, cx, cy, w, h = self.cam_k
        w2c = np.array(data.transform.get_inverse_matrix())
        cam = data.transform.location
        projs = []
        for a, kind in actors:
            d = a.get_location().distance(cam)
            if d > GT_VIS_RANGE:
                continue
            corners = [(v.x, v.y, v.z) for v in a.bounding_box.get_world_vertices(a.get_transform())]
            projs.append(dict(id=a.id, kind=kind, dist=d,
                              box=gt_vis.project_box(corners, w2c, f, cx, cy, w, h)))
        matched = gt_vis.match(segs, projs)
        self.vis_stats[0] += len(segs)
        self.vis_stats[1] += len(matched)
        self.vis_stats[2] += 1
        if not self.vis_checked:
            walkers = [a for a, k in actors if k == 'walker']
            wsegs = [sg for sg in segs if sg['tag'] in gt_vis.WALKER_TAGS]
            if len(walkers) == 1 and len(wsegs) == 1:
                # the old single-walker rule (all pedestrian pixels = that walker) must agree
                ok = matched.get(walkers[0].id) is wsegs[0]
                (self.get_logger().info if ok else self.get_logger().warn)(
                    f'GT visibility: projection matching {"agrees with" if ok else "DIFFERS from"} '
                    f'the single-walker rule ({wsegs[0]["pixels"]} px)')
                self.vis_checked = True
        return segs, matched

    def _segments_msg(self, stamp, frame, segs):
        m = VisibleSegmentArray()
        m.header.stamp = stamp
        m.header.frame_id = 'camera_front_optical'
        m.tick = frame
        for sg in segs:
            m.segments.append(VisibleSegment(semantic_tag=sg['tag'], instance_id=sg['inst'],
                                             actor_id=sg['actor'], pixels=sg['pixels'],
                                             bbox=sg['bbox']))
        return m

    # ── fault injection (F1 camera drop, F3 lidar drop) ──
    def _update_faults(self, stamp, frame, sim_rel):
        for f in self.faults:
            if f['done']:
                continue
            if not f['active']:
                start = ('start_s' in f and self.route_s >= f['start_s']) or \
                        ('start_time' in f and sim_rel >= f['start_time'])
                if start:
                    f['active'], f['t0'] = True, sim_rel
                    self._fault_msg(stamp, frame, f, True)
            elif f.get('duration') is not None and sim_rel - f['t0'] >= f['duration']:
                f['active'], f['done'] = False, True
                self._fault_msg(stamp, frame, f, False)

    def _fault_msg(self, stamp, frame, f, active):
        m = FaultEvent()
        m.header.stamp = stamp
        m.tick = frame
        m.fault_id, m.target, m.active = f['id'], f['target'], active
        self.pub_fault.publish(m)
        self.get_logger().warn(f'[fault] tick {frame} {f["id"]} {f["target"]} '
                               f'{"START" if active else "END"} (route_s {self.route_s:.1f} m)')

    def _dropped(self, target):
        return any(f['active'] and f['target'] == target for f in self.faults)

    # ── per-tick messages ─────────────────────────────────
    def _image_msg(self, data, stamp):
        arr = np.frombuffer(data.raw_data, dtype=np.uint8).reshape(data.height, data.width, 4)
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera_front_optical'
        msg.height, msg.width = data.height, data.width
        msg.encoding = 'bgr8'
        msg.step = data.width * 3
        msg.data = _bytes_to_uint8_array(np.ascontiguousarray(arr[:, :, :3]).tobytes())
        return msg

    def _lidar_msg(self, data, stamp):
        pts = np.frombuffer(data.raw_data, dtype=np.float32).reshape(-1, 4).copy()
        pts[:, 1] *= -1.0
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = 'lidar_top'
        msg.height, msg.width = 1, pts.shape[0]
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * pts.shape[0]
        msg.is_dense = True
        msg.data = _bytes_to_uint8_array(pts.tobytes())
        return msg

    def _ego_state(self, stamp, frame, tf):
        e = self.ego
        fwd = tf.get_forward_vector()
        dot = lambda a, b: a.x * b.x + a.y * b.y + a.z * b.z  # noqa: E731
        msg = EgoState()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.tick = frame
        msg.pose = transform_to_pose(tf)
        msg.speed = dot(e.get_velocity(), fwd)
        msg.accel = dot(e.get_acceleration(), fwd)
        msg.yaw_rate = -math.radians(e.get_angular_velocity().z)
        msg.route_s = self.route_s
        msg.lane_index = 0
        msg.lane_count = 1
        return msg

    def _scene_actors(self):
        out = []
        for a in self.world.get_actors():
            if a.id == self.ego.id:
                continue
            if a.type_id.startswith('walker.'):
                out.append((a, 'walker'))
            elif a.type_id.startswith('vehicle.'):
                out.append((a, 'vehicle'))
        return out

    def _gt_actors(self, stamp, frame, actors, matched=None):
        msg = ActorArray()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.tick = frame
        for a, kind in actors:
            ext = a.bounding_box.extent
            tf = a.get_transform()
            # walker origin is at body center -> shift to bottom center
            act = Actor(carla_id=a.id, type=kind,
                        pose=transform_to_pose(tf, z_offset=-ext.z if kind == 'walker' else 0.0),
                        velocity=vec_to_ros(a.get_velocity()))
            act.size.x, act.size.y, act.size.z = 2 * ext.x, 2 * ext.y, 2 * ext.z
            sg = matched.get(a.id) if matched else None
            if sg is not None:
                act.visible_pixels = sg['pixels']
                act.visible_bbox = sg['bbox']
            msg.actors.append(act)
        return msg

    # ── command ───────────────────────────────────────────
    def _wait_command(self, frame):
        if not self.p('wait_for_command'):
            rclpy.spin_once(self, timeout_sec=0.0)
            return self.latest_cmd
        deadline = time.monotonic() + self.p('command_timeout')
        while time.monotonic() < deadline:
            if frame in self.cmd_by_tick:
                cmd = self.cmd_by_tick.pop(frame)
                for t in [t for t in self.cmd_by_tick if t < frame]:
                    del self.cmd_by_tick[t]
                return cmd
            rclpy.spin_once(self, timeout_sec=0.002)
        return None

    def _apply(self, cmd, frame, stamp):
        carla = self.carla
        self.cmd_hist.append(cmd)
        use = self.cmd_hist[0] if len(self.cmd_hist) == self.cmd_hist.maxlen else None
        if self.traffic is not None and self.traffic.ego_autopilot:
            ctrl = self.ego.get_control()   # Traffic Manager drives; commands are not applied
            m = ControlCmd()
            m.header.stamp = stamp
            m.tick = frame
            m.throttle, m.brake, m.steer = float(ctrl.throttle), float(ctrl.brake), float(ctrl.steer)
            self.pub_cmd.publish(m)
            return
        if cmd is None and self.p('wait_for_command'):
            self.timeouts += 1
            self.get_logger().warn(f'tick {frame}: no /control/target_speed within '
                                   f'{self.p("command_timeout")} s -> max brake (bug: check supervisor)')
            ctrl = carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
        elif use is None:
            ctrl = carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
        elif self.own is not None:
            tf = self.ego.get_transform()
            fwd = tf.get_forward_vector()
            vel = self.ego.get_velocity()
            v = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z
            yaw_rate = math.radians(self.ego.get_angular_velocity().z)  # CARLA sign (clockwise +)
            thr, brk, st = self.own.step(tf.location.x, tf.location.y, tf.rotation.yaw, v, yaw_rate,
                                         use.speed, bool(use.emergency))
            ctrl = carla.VehicleControl(throttle=float(thr), brake=float(brk), steer=float(st))
        elif use.emergency:
            self.lp.set_speed(0.0)
            ctrl = self.lp.run_step()
            ctrl.throttle, ctrl.brake = 0.0, 1.0
        else:
            self.lp.set_speed(max(0.0, use.speed) * 3.6)  # LocalPlanner takes km/h
            ctrl = self.lp.run_step()
        hazard = self.mode in (DrivingMode.MRM, DrivingMode.MRC)
        if hazard != self.hazard_on:
            ls = carla.VehicleLightState
            blink = int(ls.LeftBlinker) | int(ls.RightBlinker)
            self.ego.set_light_state(ls(self.base_lights | blink if hazard else self.base_lights))
            self.hazard_on = hazard
        self.ego.apply_control(ctrl)
        m = ControlCmd()
        m.header.stamp = stamp
        m.tick = frame
        m.throttle, m.brake, m.steer = float(ctrl.throttle), float(ctrl.brake), float(ctrl.steer)
        m.hazard_lights = hazard
        self.pub_cmd.publish(m)

    def _route_done(self):
        if self.own is not None:
            tf = self.ego.get_transform()
            return self.own.done(tf.location.x, tf.location.y, tf.rotation.yaw)
        return self.lp.done()

    # ── main loop ─────────────────────────────────────────
    def run(self):
        from .evaluation_capture import EvaluationCapture
        self.evaluation_capture = EvaluationCapture.from_environment()
        p = self.p
        n, misses, self.timeouts, self.hazard_on = 0, 0, 0, False
        self.route_s = 0.0
        self.reported_collisions = set()
        started = False
        sim_start = None
        t0 = next_wall = time.perf_counter()
        spectator = self.world.get_spectator()
        if p('start_delay') > 0:
            self.get_logger().info(f'waiting {p("start_delay"):.1f} s for subscribers ...')
            end = time.monotonic() + p('start_delay')
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
        initialize_scenario_velocity(self.ego,self.own,self.carla,self.scn)
        while rclpy.ok():
            frame = self.world.tick()
            evaluation_start_ns = time.monotonic_ns() if self.evaluation_capture else 0
            snap = self.world.get_snapshot()
            sim_t = snap.timestamp.elapsed_seconds
            stamp = to_time_msg(sim_t)
            self.pub_clock.publish(Clock(clock=stamp))

            sensor_wait_start_ns = time.monotonic_ns() if self.evaluation_capture else None
            got = {}
            for name, q in self.queues.items():
                try:
                    while True:
                        d = q.get(timeout=p('sensor_timeout'))
                        if d.frame == frame:
                            got[name] = d
                            break
                except queue.Empty:
                    misses += 1
                    self.get_logger().warn(f'tick {frame}: {name} sensor timeout')
            sensor_wait_end_ns = time.monotonic_ns() if self.evaluation_capture else None
            self._maybe_lane_change(stamp, frame)
            tf = self.ego.get_transform()
            self.route_s = self.route.project(tf.location.x, tf.location.y)
            if -0.05 < self.route_s < 0.0:
                # standing on the first route point: float noise gave s = -1.5e-5 (12/14 Town01
                # spawn 234) and zone/occlusion/risk reject s < 0 (INVALID_POSITION: no start)
                self.route_s = 0.0
            if sim_start is None:
                sim_start = sim_t
            self._update_faults(stamp, frame, sim_t - sim_start)
            decision_start_ns=time.monotonic_ns() if self.evaluation_capture else None
            if 'camera' in got and not self._dropped('camera_front'):
                self.pub_img.publish(self._image_msg(got['camera'], stamp))
                self.camera_info.header.stamp = stamp
                self.pub_info.publish(self.camera_info)
            if 'lidar' in got and not self._dropped('lidar_top'):
                self.pub_lidar.publish(self._lidar_msg(got['lidar'], stamp))
            actors = self._scene_actors()
            segs, matched = self._visibility(got['inst'], actors) if 'inst' in got else (None, None)

            self.tf_br.sendTransform(make_tf(stamp, 'map', 'base_link', loc_to_ros(tf.location),
                                             euler_to_quat(*rot_to_ros(tf.rotation))))
            self.pub_state.publish(self._ego_state(stamp, frame, tf))
            self.pub_gt.publish(self._gt_actors(stamp, frame, actors, matched))
            if segs is not None:
                self.pub_seg.publish(self._segments_msg(stamp, frame, segs))

            publish_end_ns = time.monotonic_ns() if self.evaluation_capture else None
            if not started:
                started = True
                variant = self.scn.get('variant')
                self._event(stamp, frame, 'scenario_start', 0, 0.0,
                            f'{self.scn.get("id")}{" " + variant if variant else ""} '
                            f'seed {self.scn.get("seed", 0)}')
                w = self.weather.applied
                self._event(stamp, frame, 'weather', 0, w.sun_altitude_angle,
                            f'{self.weather.label}: precipitation {w.precipitation:.0f}, '
                            f'wetness {w.wetness:.0f}, fog {w.fog_density:.0f}, '
                            f'headlights {"on" if self.base_lights else "off"}')
            self._drain_collisions(stamp, frame)
            if self.dressing is not None:
                self.dressing.update(frame, DT)
            if self.scenario:
                v_ego = self.ego.get_velocity()
                fwd = tf.get_forward_vector()
                v_fwd = v_ego.x * fwd.x + v_ego.y * fwd.y + v_ego.z * fwd.z
                for wid, gap in self.scenario.update(frame, sim_t, self.route_s + self.ego_half_len, v_fwd):
                    self._event(stamp, frame, 'pedestrian_trigger', wid, gap,
                                f'gap {gap:.2f} m, ego {v_fwd:.2f} m/s')

            command = self._wait_command(frame)
            decision_end_ns=time.monotonic_ns() if self.evaluation_capture else None
            self._apply(command, frame, stamp)
            if self.evaluation_capture:
                evaluation_end_ns = time.monotonic_ns()
                self.evaluation_capture.record(self, snap, stamp, actors,
                    evaluation_start_ns, evaluation_end_ns,
                    command is not None and int(command.tick) == int(frame),
                    visibility_available='inst' in got,decision_start_ns=decision_start_ns,decision_end_ns=decision_end_ns,
                    stage_times=dict(sensor_wait_start_ns=sensor_wait_start_ns,sensor_wait_end_ns=sensor_wait_end_ns,
                        publish_start_ns=decision_start_ns,publish_end_ns=publish_end_ns),
                    perception_inputs_current=('camera' in got and 'lidar' in got and not self._dropped('camera_front') and not self._dropped('lidar_top')))

            if p('follow_spectator'):
                back = tf.location - tf.get_forward_vector() * 10 + self.carla.Location(z=5)
                spectator.set_transform(self.carla.Transform(
                    back, self.carla.Rotation(pitch=-20, yaw=tf.rotation.yaw)))

            n += 1
            if n % 100 == 0:
                el = time.perf_counter() - t0
                self.get_logger().info(
                    f'{n} ticks, route_s {self.route_s:.1f}/{self.route.length:.1f} m, '
                    f'{n / el:.1f} ticks/s, sensor misses {misses}, cmd timeouts {self.timeouts}'
                    + (f', own: cross-track {self.own.last.get("cross_track", 0.0):+.2f} m, '
                       f'profile {self.own.last.get("v_prof", 0.0):.2f} m/s' if self.own is not None else '')
                    + (f', GT segments/tick {self.vis_stats[0] / self.vis_stats[2]:.1f} '
                       f'(matched to actors {self.vis_stats[1] / self.vis_stats[2]:.1f})'
                       if self.vis_stats[2] else ''))
            max_ticks = int(self.scn.get('max_ticks') or p('max_ticks') or 0)
            if max_ticks and n >= max_ticks:
                self.get_logger().info('max_ticks reached')
                break
            if p('exit_on_finish') and self._route_done() and \
                    self.ego.get_velocity().length() < 0.1:
                self._event(stamp, frame, 'route_finished', 0, self.route_s, 'route finished')
                time.sleep(0.2)  # let late subscribers (rosbag) receive the last messages
                break
            if p('realtime'):
                # realtime_rate < 1 leaves slow nodes time to answer inside a tick
                # (P0 startup supervisor counts a tick only if its inputs arrive before the next one)
                next_wall += DT / max(float(p('realtime_rate')), 0.01)
                sl = next_wall - time.perf_counter()
                if sl > 0:
                    time.sleep(sl)
                else:
                    next_wall = time.perf_counter()
        if self.scenario:
            self.get_logger().info(f'scenario summary: {self.scenario.summary()}')

    def cleanup(self):
        if self.evaluation_capture is not None:
            try:
                self.evaluation_capture.close()
            except Exception as error:
                self.get_logger().error(f'evaluation receipt close failed: {error}')
        try:
            if self.traffic is not None:
                self.traffic.destroy()
            for s in self.sensors:
                s.stop()
                s.destroy()
            if self.dressing is not None:
                self.dressing.destroy()
            if self.scenario:
                self.scenario.destroy()
            if self.ego is not None:
                self.ego.destroy()
            self.world.tick()
        finally:
            if getattr(self, 'lights_frozen', False):
                try:
                    self.world.freeze_all_traffic_lights(False)
                    self.world.reset_all_traffic_lights()
                except RuntimeError as e:
                    self.get_logger().error(f'traffic light restore failed: {e}')
            if self.weather is not None:
                try:
                    self.weather.restore()
                except RuntimeError as e:
                    self.get_logger().error(f'weather restore failed: {e}')
            self.world.apply_settings(self.original_settings)
            self.get_logger().info('settings restored, actors destroyed')


def main():
    rclpy.init()
    node = None
    rc = 0
    try:
        node = CarlaBridge()
        node.setup()
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        rc = 1
    finally:
        if node is not None:
            try:
                node.cleanup()
            except Exception:  # noqa: BLE001
                traceback.print_exc()
                rc = 1
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    # Everything is cleaned up. Skip interpreter finalization: freeing leftover carla objects
    # (sensor callbacks, lights) at that point can abort with a GIL error (exit code -6).
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(rc)


if __name__ == '__main__':
    main()
