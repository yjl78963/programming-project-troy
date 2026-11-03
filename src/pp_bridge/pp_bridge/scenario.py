"""Scenario actors placed along the route.

ParkedCrossing (S2/S3): a parked vehicle at the right edge of the lane, and (optionally) a child
pedestrian hidden just past its front end. When the ego front gets within `trigger_distance`
(route distance) of the crossing line, the pedestrian walks left across the lane at `speed`.
The same trigger rule is applied regardless of how the ego slows down (README §7).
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

    # ── spawn ──────────────────────────────────────────────
    def spawn(self):
        carla, world = self.carla, self.world
        lib = world.get_blueprint_library()
        oc = self.cfg['occluder']

        bp = lib.find(oc['blueprint'])
        if bp.has_attribute('role_name'):
            bp.set_attribute('role_name', 'occluder')
        wp = self.route.waypoint_at(oc['s'])
        # spawn high above first to read the bounding box, then move into place
        tmp = carla.Transform(wp.transform.location + carla.Location(z=50.0), wp.transform.rotation)
        self.occluder = world.spawn_actor(bp, tmp)
        self.occluder.set_simulate_physics(False)
        ext = self.occluder.bounding_box.extent
        length, width = 2.0 * ext.x, 2.0 * ext.y
        lateral = wp.lane_width / 2.0 + width / 2.0 - oc.get('lane_intrusion', 0.3)
        loc, wp = self.route.offset_location(oc['s'], lateral, dz=oc.get('spawn_dz', 0.3))
        self.occluder.set_transform(carla.Transform(loc, wp.transform.rotation))
        self.occluder.set_simulate_physics(True)
        self.occluder.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
        self.occluder_lateral = lateral
        self.log.info(f'occluder {oc["blueprint"]} at s={oc["s"]:.1f} m, '
                      f'{length:.1f}x{width:.1f} m, lateral {lateral:.2f} m right of lane center '
                      f'(lane width {wp.lane_width:.2f} m)')

        pc = self.cfg.get('pedestrian')
        if not pc or not pc.get('enabled', True):
            self.log.info('no pedestrian (S3-type run)')
            return

        wbp = self._walker_blueprint(lib, pc.get('blueprint', 'child'))
        if wbp.has_attribute('is_invincible'):
            wbp.set_attribute('is_invincible', 'false')
        if wbp.has_attribute('role_name'):
            wbp.set_attribute('role_name', 'hidden_pedestrian')
        self.cross_s = oc['s'] + length / 2.0 + pc.get('ahead_of_occluder', 0.6)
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
            self.log.info(f'[S2] pedestrian triggered: tick {frame}, sim {sim_time:.2f} s, '
                          f'gap {self.cross_s - ego_front_s:.2f} m')
        if self.triggered and not self.stopped:
            cur = self.walker.get_location()
            walked = (cur.x - self.walk_start.x) * self.cross_dir.x + \
                     (cur.y - self.walk_start.y) * self.cross_dir.y
            if walked >= pc.get('cross_distance', 7.0):
                self.stopped = True
                self.walker.apply_control(self.carla.WalkerControl(speed=0.0))
                self.log.info(f'[S2] pedestrian finished crossing at tick {frame}')
            else:
                self.walker.apply_control(
                    self.carla.WalkerControl(direction=self.cross_dir, speed=float(pc['speed'])))

    # ── info ───────────────────────────────────────────────
    def static_obstacles(self):
        """[(id, carla.Transform of bbox center, carla.Vector3D extent)] — prior info (experiment assumption)."""
        if self.occluder is None:
            return []
        tf = self.occluder.get_transform()
        return [(self.occluder.id, tf, self.occluder.bounding_box.extent)]

    def summary(self):
        return {
            'occluder_id': self.occluder.id if self.occluder else None,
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
