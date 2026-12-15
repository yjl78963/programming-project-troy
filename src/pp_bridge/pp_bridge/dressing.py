"""School-zone dressing along the route (Kim Jaewon 12/15): props and children on the sidewalk.

CARLA 0.9.15 has no school-zone assets that can be placed at run time (no school building, red
pavement or yellow fence without rebuilding the map), so the scene is dressed with stock props
placed on the sidewalk beside the route and children walking along the sidewalk. Nothing is put
on the road: the stack must see a realistic school street, not new obstacles.

Scenario key `school_dressing` (optional):
  props:     list of {blueprint, s, [until_s, every], side: right|left, at: kerb|middle|back, yaw,
             place: sidewalk|road, ground: bool, dz}  place road = on the ego lane centre;
             ground = spawn dz above world.ground_projection (needed for imported props)
             one prop at route distance s, or one every `every` m from s to until_s.
             at: kerb = 0.4 m inside the sidewalk from the road, middle = sidewalk centre,
             back = 0.4 m from the far edge of the sidewalk. yaw: degrees added to the road heading.
  children:  list of {count, s_start, s_end, side: right|left, speed: [min, max], span: m, seed,
             at: kerb|middle|back (default: middle or back at random)}
             children (walker blueprints with age=child) on the sidewalk, each walking back and
             forth over `span` m along the sidewalk. They never step off the sidewalk.
A spot where a prop or child cannot be placed (pole, tree, building) is skipped and logged.
"""
import math
import random


class SchoolDressing:
    def __init__(self, carla, world, route, cfg, logger):
        self.carla = carla
        self.world = world
        self.map = world.get_map()
        self.route = route
        self.cfg = cfg or {}
        self.log = logger
        self.props = []
        self.kids = []       # dicts: walker, dir, walked, span, speed

    # sidewalk waypoint beside the route at distance s (None if the road has no sidewalk there)
    def _sidewalk(self, s, side):
        cur = self.route.waypoint_at(s)
        left = side == 'left'
        for _ in range(8):
            nxt = cur.get_left_lane() if left else cur.get_right_lane()
            if nxt is None:
                return None
            if nxt.lane_type == self.carla.LaneType.Sidewalk:
                return nxt
            # left/right are relative to each lane's own direction: after crossing the centre line
            # into the opposite direction, "outward" is the other side
            if (nxt.lane_id > 0) != (cur.lane_id > 0):
                left = not left
            cur = nxt
        return None

    def _sidewalk_location(self, sw, s, at, dz=0.0):
        """Point across the sidewalk: kerb (road side), middle or back (far side)."""
        c = self.route.waypoint_at(s).transform.location
        tl = sw.transform.location
        ax, ay = tl.x - c.x, tl.y - c.y          # route centre -> sidewalk centre = away from the road
        n = math.hypot(ax, ay) or 1.0
        half = sw.lane_width / 2.0
        off = {'kerb': -(half - 0.4), 'middle': 0.0, 'back': half - 0.4}[at]
        return self.carla.Location(x=tl.x + ax / n * off, y=tl.y + ay / n * off, z=tl.z + dz)

    def spawn(self):
        lib = self.world.get_blueprint_library()
        skipped = 0
        for item in self.cfg.get('props', []):
            try:
                bp = lib.find(item['blueprint'])
            except (IndexError, RuntimeError):
                # imported school-zone props exist only after the package is installed in ~/carla
                self.log.warn(f"school dressing: no blueprint {item['blueprint']} (package not installed?)")
                continue
            side = item.get('side', 'right')
            s0 = float(item['s'])
            s1 = float(item.get('until_s', s0))
            every = float(item.get('every', 1e9))
            s = s0
            road = item.get('place') == 'road'
            ground = road or bool(item.get('ground', False))
            dz = float(item.get('dz', 0.01 if road else (0.03 if ground else 0.05)))
            while s <= s1 + 1e-6:
                sw = None if road else self._sidewalk(s, side)
                if sw is None and not road:
                    skipped += 1
                else:
                    if road:
                        # on the ego lane at route distance s (flat patches such as red pavement)
                        loc = self.route.waypoint_at(s).transform.location
                        loc = self.carla.Location(x=loc.x, y=loc.y, z=loc.z + dz)
                    else:
                        loc = self._sidewalk_location(sw, s, item.get('at', 'middle'), dz=dz)
                    if ground:
                        # imported props collide with the ground when spawned at its height:
                        # put the origin dz above the projected ground
                        gp = self.world.ground_projection(
                            self.carla.Location(x=loc.x, y=loc.y, z=loc.z + 2.0), 5.0)
                        if gp is not None:
                            loc = self.carla.Location(x=loc.x, y=loc.y, z=gp.location.z + dz)
                    yaw = self.route.waypoint_at(s).transform.rotation.yaw + float(item.get('yaw', 0.0))
                    a = self.world.try_spawn_actor(bp, self.carla.Transform(loc, self.carla.Rotation(yaw=yaw)))
                    if a is None:
                        skipped += 1
                    else:
                        self.props.append(a)
                s += every
        groups = self.cfg.get('children') or []
        if isinstance(groups, dict):
            groups = [groups]
        for kc in groups:
            kids_bp = [b for b in lib.filter('walker.pedestrian.*')
                       if b.has_attribute('age') and b.get_attribute('age').as_str() == 'child']
            kids_bp.sort(key=lambda b: b.id)
            rng = random.Random(int(kc.get('seed', 1)))
            lo, hi = kc.get('speed', [1.0, 1.3])
            side = kc.get('side', 'right')
            n = int(kc.get('count', 6))
            s0, s1 = float(kc['s_start']), float(kc['s_end'])
            for i in range(n):
                s = s0 + (s1 - s0) * (i + 0.5) / n
                sw = self._sidewalk(s, side)
                if sw is None or not kids_bp:
                    skipped += 1
                    continue
                bp = kids_bp[i % len(kids_bp)]
                if bp.has_attribute('is_invincible'):
                    bp.set_attribute('is_invincible', 'false')
                if bp.has_attribute('role_name'):
                    bp.set_attribute('role_name', 'dressing_child')
                at = rng.choice(['middle', 'back'])
                at = kc.get('at', at)
                loc = self._sidewalk_location(sw, s, at, dz=1.0)
                w = self.world.try_spawn_actor(bp, self.carla.Transform(loc, sw.transform.rotation))
                if w is None:
                    skipped += 1
                    continue
                self.kids.append(dict(walker=w, dir=rng.choice([1, -1]), walked=0.0,
                                      span=float(kc.get('span', 20.0)), speed=rng.uniform(lo, hi),
                                      vec=None))
        self.log.info(f'school dressing: {len(self.props)} props, {len(self.kids)} children on the '
                      f'sidewalk ({skipped} spots skipped: no sidewalk or blocked)')

    def update(self, frame, dt):
        """Children walk along their sidewalk, turning round every `span` m."""
        for k in self.kids:
            w = k['walker']
            if k['vec'] is None or frame % 10 == 0:
                cur = w.get_location()
                sw = self.map.get_waypoint(cur, project_to_road=True, lane_type=self.carla.LaneType.Sidewalk)
                if sw is None:
                    w.apply_control(self.carla.WalkerControl(speed=0.0))
                    continue
                nxt = sw.next(2.0) if k['dir'] > 0 else sw.previous(2.0)
                drv = self.map.get_waypoint(cur, project_to_road=True, lane_type=self.carla.LaneType.Driving)
                near_road = drv is not None and math.hypot(
                    cur.x - drv.transform.location.x, cur.y - drv.transform.location.y) < drv.lane_width / 2.0 + 0.5
                if not nxt or near_road or (nxt and nxt[0].is_junction):
                    w.apply_control(self.carla.WalkerControl(speed=0.0))
                    k['dir'] = -k['dir']
                    k['walked'] = 0.0
                    k['vec'] = None
                    continue
                t = nxt[0].transform.location
                # keep the child's own offset inside the sidewalk: aim parallel to the sidewalk
                dx, dy = t.x - sw.transform.location.x, t.y - sw.transform.location.y
                n = math.hypot(dx, dy) or 1.0
                k['vec'] = self.carla.Vector3D(x=dx / n, y=dy / n, z=0.0)
            w.apply_control(self.carla.WalkerControl(direction=k['vec'], speed=k['speed']))
            k['walked'] += k['speed'] * dt
            if k['walked'] >= k['span']:
                k['dir'] = -k['dir']
                k['walked'] = 0.0
                k['vec'] = None

    def destroy(self):
        for a in self.props + [k['walker'] for k in self.kids]:
            try:
                a.destroy()
            except RuntimeError:
                pass
        self.props, self.kids = [], []
