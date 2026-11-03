"""Scenario actors placed along the route.

ParkedCrossing (S2/S3/S5/S6): a parked vehicle at the right edge of the lane, and (optionally) a
child pedestrian hidden just past its front end. When the ego front gets within `trigger_distance`
(route distance) of the crossing line, the pedestrian walks left across the lane at `speed`.
The same trigger rule is applied regardless of how the ego slows down (README §7).

occluder keys:
  blueprint        vehicle blueprint id (S6: truck / bus)
  s | front_s      route distance of the bounding-box center, or of the front end. Use front_s to
                   keep the crossing line fixed while changing the occluder length (S2 vs S6).
  placement        shoulder (default): at the right edge of the ego lane, `lane_intrusion` m inside it
                   right_lane: centered in the lane to the right of the ego lane (stopped bus/truck,
                   S6), shifted by `lane_offset` m (+ = further right)
  lane_intrusion   m of the occluder inside the ego lane (placement: shoulder)
  spawn_dz         m above the road when placed
  physics          true (default): settles with hand brake. false: fixed in place (kinematic),
                   use if a large vehicle tilts on the curb.
"""
import math


class ParkedCrossing:
    def __init__(self, carla, world, route, cfg, logger):
        self.carla = carla
        self.world = world
        self.route = route
        self.cfg = cfg
        self.log = logger
        self.occluder = None
        self.walker = None
        self.cross_s = None
        self.cross_dir = None
        self.walk_start = None
        self.triggered = False
        self.stopped = False
        self.trigger_tick = None
        self.trigger_sim_time = None
        self.tag = f'[{cfg.get("id", "S?")}]'
        self.occluder_target = None
        self.occluder_front_s = None

    # ── spawn ──────────────────────────────────────────────
    def spawn(self):
        carla, world = self.carla, self.world
        lib = world.get_blueprint_library()
        oc = self.cfg['occluder']

        if ('s' in oc) == ('front_s' in oc):
            raise RuntimeError('occluder: give exactly one of "s" (center) or "front_s" (front end)')
        bp = self._vehicle_blueprint(lib, oc['blueprint'])
        if bp.has_attribute('role_name'):
            bp.set_attribute('role_name', 'occluder')
        wp0 = self.route.waypoint_at(oc.get('s', oc.get('front_s')))
        # spawn high above first to read the bounding box, then move into place
        tmp = carla.Transform(wp0.transform.location + carla.Location(z=50.0),
                              wp0.transform.rotation)
        self.occluder = world.spawn_actor(bp, tmp)
        self.occluder.set_simulate_physics(False)
        bb = self.occluder.bounding_box
        ext = bb.extent
        length, width, height = 2.0 * ext.x, 2.0 * ext.y, 2.0 * ext.z
        center_s = oc['s'] if 's' in oc else oc['front_s'] - ext.x
        self.occluder_front_s = center_s + ext.x
        placement = oc.get('placement', 'shoulder')
        if placement == 'shoulder':
            lateral = wp0.lane_width / 2.0 + width / 2.0 - oc.get('lane_intrusion', 0.3)
        elif placement == 'right_lane':
            rl = wp0.get_right_lane()
            if rl is None or rl.lane_type != carla.LaneType.Driving:
                raise RuntimeError('occluder placement right_lane: no driving lane right of the route '
                                   '(use route.lane_shift: 1 to drive in the inner lane)')
            lateral = wp0.lane_width / 2.0 + rl.lane_width / 2.0 + oc.get('lane_offset', 0.0)
        else:
            raise RuntimeError(f'occluder.placement must be shoulder | right_lane, got "{placement}"')
        gap = lateral - width / 2.0 - wp0.lane_width / 2.0
        loc, wp = self.route.offset_location(center_s, lateral, dz=oc.get('spawn_dz', 0.3))
        # place the bounding-box center (not the actor origin) at the target; matters for long
        # vehicles whose mesh origin is not at the box center
        f, r = wp.transform.get_forward_vector(), wp.transform.get_right_vector()
        bx, by = bb.location.x, bb.location.y
        origin = carla.Location(x=loc.x - f.x * bx - r.x * by, y=loc.y - f.y * bx - r.y * by,
                                z=loc.z)
        self.occluder.set_transform(carla.Transform(origin, wp.transform.rotation))
        self.occluder_target = (loc.x, loc.y)
        self.physics = bool(oc.get('physics', True))
        if self.physics:
            self.occluder.set_simulate_physics(True)
            self.occluder.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
        self.occluder_lateral = lateral
        self.log.info(f'occluder {bp.id} center s={center_s:.2f} m, front s={self.occluder_front_s:.2f} m, '
                      f'{length:.2f}x{width:.2f}x{height:.2f} m (LxWxH), '
                      f'bbox offset ({bx:.2f}, {by:.2f}) m, lateral {lateral:.2f} m right of lane '
                      f'center (lane width {wp.lane_width:.2f} m, {placement}; bbox edge '
                      f'{gap:+.2f} m from the ego lane edge, - = inside), physics {self.physics}')

        pc = self.cfg.get('pedestrian')
        if not pc or not pc.get('enabled', True):
            self.log.info('no pedestrian (S3-type run)')
            return

        wbp = self._walker_blueprint(lib, pc.get('blueprint', 'child'))
        if wbp.has_attribute('is_invincible'):
            wbp.set_attribute('is_invincible', 'false')
        if wbp.has_attribute('role_name'):
            wbp.set_attribute('role_name', 'hidden_pedestrian')
        self.cross_s = self.occluder_front_s + pc.get('ahead_of_occluder', 0.6)
        ped_lat = lateral + width / 2.0 + pc.get('side_gap', 0.3)
        ploc, pwp = self.route.offset_location(self.cross_s, ped_lat, dz=1.0)
        prot = carla.Rotation(yaw=pwp.transform.rotation.yaw - 90.0)  # facing the road (left)
        self.walker = world.try_spawn_actor(wbp, carla.Transform(ploc, prot))
        if self.walker is None:
            raise RuntimeError(
                f'pedestrian spawn failed at s={self.cross_s:.1f}, lateral {ped_lat:.2f} m '
                f'(blocked by a building/pole?). Change occluder.s or pedestrian.side_gap.')
        r = pwp.transform.get_right_vector()
        n = math.hypot(r.x, r.y)
        self.cross_dir = carla.Vector3D(x=-r.x / n, y=-r.y / n, z=0.0)  # toward the left
        self.log.info(f'pedestrian {wbp.id} at s={self.cross_s:.1f} m, lateral {ped_lat:.2f} m; '
                      f'trigger at {pc["trigger_distance"]:.1f} m, speed {pc["speed"]:.2f} m/s')

    @staticmethod
    def _vehicle_blueprint(lib, name):
        exact = [b for b in lib.filter(name) if b.id == name]
        if exact:
            return exact[0]
        vehicles = list(lib.filter('vehicle.*'))
        big = sorted(b.id for b in vehicles if b.has_attribute('base_type') and
                     b.get_attribute('base_type').as_str().lower() in ('truck', 'bus', 'van'))
        hint = big if big else sorted(b.id for b in vehicles)
        raise RuntimeError(f'vehicle blueprint "{name}" not found. candidates: {", ".join(hint)}')

    def check_settled(self, max_drift=0.3, max_tilt=5.0):
        """After the settle ticks: warn if the occluder slid or tilted (e.g. a bus on the curb)."""
        if self.occluder is None or self.occluder_target is None:
            return
        tf = self.occluder.get_transform()
        bb = self.occluder.bounding_box
        f, r = tf.get_forward_vector(), tf.get_right_vector()
        cx = tf.location.x + f.x * bb.location.x + r.x * bb.location.y
        cy = tf.location.y + f.y * bb.location.x + r.y * bb.location.y
        drift = math.hypot(cx - self.occluder_target[0], cy - self.occluder_target[1])
        tilt = max(abs(tf.rotation.roll), abs(tf.rotation.pitch))
        msg = f'occluder settled: drift {drift:.2f} m, roll {tf.rotation.roll:.1f}, pitch {tf.rotation.pitch:.1f} deg'
        if drift > max_drift or tilt > max_tilt:
            self.log.warn(msg + ' -> check placement (lane_intrusion / spawn_dz, or physics: false)')
        else:
            self.log.info(msg)

    def _walker_blueprint(self, lib, name):
        if name != 'child':
            return lib.find(name)
        kids = [b for b in lib.filter('walker.pedestrian.*')
                if b.has_attribute('age') and b.get_attribute('age').as_str() == 'child']
        if not kids:
            raise RuntimeError('no child walker blueprint found')
        kids.sort(key=lambda b: b.id)
        return kids[0]

    # ── per tick ───────────────────────────────────────────
    def update(self, frame, sim_time, ego_front_s):
        if self.walker is None:
            return
        pc = self.cfg['pedestrian']
        if not self.triggered and self.cross_s - ego_front_s <= pc['trigger_distance']:
            self.triggered = True
            self.trigger_tick = frame
            self.trigger_sim_time = sim_time
            self.walk_start = self.walker.get_location()
            self.log.info(f'{self.tag} pedestrian triggered: tick {frame}, sim {sim_time:.2f} s, '
                          f'gap {self.cross_s - ego_front_s:.2f} m')
        if self.triggered and not self.stopped:
            cur = self.walker.get_location()
            walked = (cur.x - self.walk_start.x) * self.cross_dir.x + \
                     (cur.y - self.walk_start.y) * self.cross_dir.y
            if walked >= pc.get('cross_distance', 7.0):
                self.stopped = True
                self.walker.apply_control(self.carla.WalkerControl(speed=0.0))
                self.log.info(f'{self.tag} pedestrian finished crossing at tick {frame}')
            else:
                self.walker.apply_control(
                    self.carla.WalkerControl(direction=self.cross_dir, speed=float(pc['speed'])))

    # ── info ───────────────────────────────────────────────
    def static_obstacles(self):
        """[(id, carla.Transform of bbox center, carla.Vector3D extent)] — prior info (experiment assumption)."""
        if self.occluder is None:
            return []
        tf = self.occluder.get_transform()
        bb = self.occluder.bounding_box
        f, r, u = tf.get_forward_vector(), tf.get_right_vector(), tf.get_up_vector()
        b = bb.location
        c = self.carla.Location(x=tf.location.x + f.x * b.x + r.x * b.y + u.x * b.z,
                                y=tf.location.y + f.y * b.x + r.y * b.y + u.y * b.z,
                                z=tf.location.z + f.z * b.x + r.z * b.y + u.z * b.z)
        return [(self.occluder.id, self.carla.Transform(c, tf.rotation), bb.extent)]

    def summary(self):
        return {
            'occluder_id': self.occluder.id if self.occluder else None,
            'occluder_blueprint': self.occluder.type_id if self.occluder else None,
            'occluder_front_s': self.occluder_front_s,
            'walker_id': self.walker.id if self.walker else None,
            'cross_s': self.cross_s,
            'trigger_tick': self.trigger_tick,
            'trigger_sim_time': self.trigger_sim_time,
        }

    def destroy(self):
        for a in (self.walker, self.occluder):
            if a is not None:
                try:
                    a.destroy()
                except RuntimeError:
                    pass
