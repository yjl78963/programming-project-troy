"""Background traffic for data-collection scenes (training data for the detector).

YAML:
    max_ticks: 1200                 # run length (no route-end stop with the autopilot)
    traffic:
      vehicles: 30                  # Traffic Manager autopilot, spawn points within vehicle_radius
      vehicle_radius: 120.0         # m from the ego route
      vehicle_types: [car, van, truck, bus, motorcycle, bicycle]   # blueprint base_type
      walkers: 60                   # AI walkers, spawned and walking within walker_radius
      walker_radius: 40.0
      child_ratio: 0.3
      cross_factor: 0.3             # share of walkers that may cross roads anywhere
      ego_autopilot: true           # ego follows the route with the Traffic Manager (stops for
                                    # cars / lights); false = bridge LocalPlanner + stub speed
      tm_port: 8000

Everything is seeded (scenario seed): blueprint / spawn choices, Traffic Manager, pedestrians.
"""
import random


class Traffic:
    def __init__(self, carla, client, world, cfg, seed, logger):
        self.carla, self.client, self.world = carla, client, world
        self.cfg = cfg or {}
        self.seed = int(seed)
        self.log = logger
        self.port = int(self.cfg.get('tm_port', 8000))
        self.tm = None
        self.vehicles, self.walkers, self.controllers = [], [], []
        self.ego = None

    # ── helpers ────────────────────────────────────────────
    def _near(self, loc, pts, r):
        r2 = r * r
        return any((loc.x - x) ** 2 + (loc.y - y) ** 2 < r2 for x, y in pts)

    def _batch(self, cmds):
        ids = []
        for res in self.client.apply_batch_sync(cmds, False):
            ids.append(None if res.error else res.actor_id)
        return ids

    # ── spawn ──────────────────────────────────────────────
    def spawn(self, ego, route):
        carla, world, cfg = self.carla, self.world, self.cfg
        rng = random.Random(self.seed)
        self.tm = self.client.get_trafficmanager(self.port)
        self.tm.set_synchronous_mode(True)
        self.tm.set_random_device_seed(self.seed)
        self.tm.set_global_distance_to_leading_vehicle(2.5)
        pts = route.xy[::3]
        ego_loc = ego.get_location()
        lib = world.get_blueprint_library()

        # vehicles near the route
        types = set(cfg.get('vehicle_types', ['car', 'van', 'truck', 'bus', 'motorcycle', 'bicycle']))
        vbps = [b for b in lib.filter('vehicle.*')
                if b.has_attribute('base_type') and b.get_attribute('base_type').as_str().lower() in types]
        vbps.sort(key=lambda b: b.id)
        sps = [sp for sp in world.get_map().get_spawn_points()
               if self._near(sp.location, pts, float(cfg.get('vehicle_radius', 120.0)))
               and sp.location.distance(ego_loc) > 15.0]
        rng.shuffle(sps)
        n_v = min(int(cfg.get('vehicles', 30)), len(sps))
        cmds = []
        for sp in sps[:n_v]:
            bp = rng.choice(vbps)
            if bp.has_attribute('color'):
                bp.set_attribute('color', rng.choice(bp.get_attribute('color').recommended_values))
            bp.set_attribute('role_name', 'background')
            cmds.append(carla.command.SpawnActor(bp, sp).then(
                carla.command.SetAutopilot(carla.command.FutureActor, True, self.port)))
        self.vehicles = [i for i in self._batch(cmds) if i is not None]

        # walkers near the route
        world.set_pedestrians_cross_factor(float(cfg.get('cross_factor', 0.3)))
        wr = float(cfg.get('walker_radius', 40.0))
        n_w = int(cfg.get('walkers', 60))
        locs, tries, misses, waits = [], 0, 0, 0
        while len(locs) < n_w and tries < n_w * 200:
            tries += 1
            loc = world.get_random_location_from_navigation()
            if loc is None:
                # right after load_world the navigation mesh can be not ready yet (11/05: first
                # Town01 scene got 0 locations) -> let the server run a few frames and retry
                misses += 1
                if not locs and misses % 200 == 0 and waits < 40:
                    waits += 1
                    if world.get_settings().synchronous_mode:
                        world.tick()
                    else:
                        world.wait_for_tick()
                continue
            if loc is not None and self._near(loc, pts, wr) and loc.distance(ego_loc) > 5.0:
                locs.append(loc)
        adults, kids = [], []
        for b in lib.filter('walker.pedestrian.*'):
            age = b.get_attribute('age').as_str() if b.has_attribute('age') else 'adult'
            (kids if age == 'child' else adults).append(b)
        adults.sort(key=lambda b: b.id)
        kids.sort(key=lambda b: b.id)
        child_ratio = float(cfg.get('child_ratio', 0.3))
        cmds, speeds = [], []
        for loc in locs:
            bp = rng.choice(kids if kids and rng.random() < child_ratio else adults)
            if bp.has_attribute('is_invincible'):
                bp.set_attribute('is_invincible', 'false')
            speeds.append(rng.uniform(0.9, 1.8))
            cmds.append(carla.command.SpawnActor(bp, carla.Transform(loc + carla.Location(z=1.0))))
        ids = self._batch(cmds)
        walker_speed = [(i, s) for i, s in zip(ids, speeds) if i is not None]
        self.walkers = [i for i, _ in walker_speed]
        cbp = lib.find('controller.ai.walker')
        cids = self._batch([carla.command.SpawnActor(cbp, carla.Transform(), wid)
                            for wid in self.walkers])
        self.controllers = [c for c in cids if c is not None]
        world.tick()  # controllers need a tick before start()
        for cid, (_, sp) in zip(cids, walker_speed):
            if cid is None:
                continue
            c = world.get_actor(cid)
            c.start()
            dest = None
            for _ in range(50):
                d = world.get_random_location_from_navigation()
                if d is not None and self._near(d, pts, wr):
                    dest = d
                    break
            c.go_to_location(dest or world.get_random_location_from_navigation())
            c.set_max_speed(sp)
        if n_w and len(self.walkers) < n_w:
            self.log.warning(f'traffic: only {len(self.walkers)} of {n_w} walkers '
                             f'({len(locs)} locations, {misses} empty navigation queries, '
                             f'{waits} wait ticks)')
        self.log.info(f'traffic: {len(self.vehicles)} vehicles (of {n_v} tried, {len(sps)} spawn points '
                      f'near the route), {len(self.walkers)} walkers (of {len(locs)} locations found)')

        if cfg.get('ego_autopilot', True):
            self.ego = ego
            ego.set_autopilot(True, self.port)
            self.tm.auto_lane_change(ego, False)
            self.tm.ignore_lights_percentage(ego, float(cfg.get('ego_ignore_lights', 0.0)))
            if hasattr(self.tm, 'set_path'):
                self.tm.set_path(ego, [w.transform.location for w in route.wps[::2]])  # dense: no wrong turn at junctions
            self.log.info('ego: Traffic Manager autopilot along the route')

    @property
    def ego_autopilot(self):
        return self.ego is not None

    # ── cleanup ────────────────────────────────────────────
    def destroy(self):
        carla, world = self.carla, self.world
        for cid in self.controllers:
            c = world.get_actor(cid)
            if c is not None:
                try:
                    c.stop()
                except RuntimeError:
                    pass
        # autopilot off and one tick before destroy (otherwise CARLA may abort on exit)
        off = [carla.command.SetAutopilot(i, False, self.port) for i in self.vehicles]
        if self.ego is not None:
            off.append(carla.command.SetAutopilot(self.ego.id, False, self.port))
        if off:
            self.client.apply_batch_sync(off, False)
        world.tick()
        self.client.apply_batch_sync(
            [carla.command.DestroyActor(i) for i in self.controllers + self.walkers + self.vehicles], False)
        world.tick()
        if self.tm is not None:
            self.tm.set_synchronous_mode(False)
        self.vehicles, self.walkers, self.controllers, self.ego = [], [], [], None
        self.log.info('traffic destroyed')

