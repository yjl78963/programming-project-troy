"""School-zone dressing along the route (Kim Jaewon 12/15): props and children on the sidewalk.

CARLA 0.9.15 has no school-zone assets that can be placed at run time (no school building, red
pavement or yellow fence without rebuilding the map), so the scene is dressed with stock props
placed on the sidewalk beside the route and children walking along the sidewalk. Nothing is put
on the road: the stack must see a realistic school street, not new obstacles.

Scenario key `school_dressing` (optional):
  props:     list of {blueprint, s, [until_s, every], side: right|left, at: kerb|middle|back, yaw,
             place: sidewalk|road, lateral, ground: bool, dz}  place road = on the ego lane centre
             (lateral m to the right);
             ground = spawn dz above world.ground_projection (needed for imported props)
             one prop at route distance s, or one every `every` m from s to until_s.
             at: kerb = 0.4 m inside the sidewalk from the road, middle = sidewalk centre,
             back = 0.4 m from the far edge of the sidewalk. yaw: degrees added to the road heading.
  zone_marking: {s_start, s_end, entry_len, crosswalks: [s], bus_stop_s, speed_circle_every,
             paint_yaw}  v6 package: red lanes on every driving lane (both directions) at the
             entry, around the crosswalks (stripes left bare) and the bus stop, 30 circles,
             start / end / slow marks, footprints + yellow carpet at the crosswalks.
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
                        loc, _ = self.route.offset_location(s, float(item.get('lateral', 0.0)), dz)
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
        if self.cfg.get('zone_marking'):
            skipped += self._zone_marking(lib, self.cfg['zone_marking'])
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

    # ---- school-zone road marking (v6 package, 12/16) ------------------------------------------
    def _route_s(self, x, y):
        """Global (not hinted) projection on the route: (s, distance). Route.project keeps a search
        hint for the ego, so it must not be used for arbitrary points."""
        best = (float('inf'), 0.0)
        xy, cum = self.route.xy, self.route.cum
        for i in range(len(xy) - 1):
            (x0, y0), (x1, y1) = xy[i], xy[i + 1]
            dx, dy = x1 - x0, y1 - y0
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / seg2))
            d2 = (x - x0 - t * dx) ** 2 + (y - y0 - t * dy) ** 2
            if d2 < best[0]:
                best = (d2, cum[i] + t * math.sqrt(seg2))
        return best[1], math.sqrt(best[0])

    def _crosswalk_span(self, s_hint):
        """(s_near, s_far) of the map crosswalk polygon crossing the route just after s_hint."""
        pts = self.map.get_crosswalks()
        polys, cur = [], []
        for p in pts:
            cur.append((p.x, p.y))
            if len(cur) > 1 and math.dist(cur[0], cur[-1]) < 1e-3:
                polys.append(cur[:-1])
                cur = []
        best = None
        for poly in polys:
            proj = [self._route_s(x, y) for x, y in poly]
            if min(d for _, d in proj) > 12.0:
                continue
            ss = [sv for sv, _ in proj]
            lo, hi = min(ss), max(ss)
            if hi - lo > 10.0 or not (s_hint - 3.0 <= lo <= s_hint + 6.0):
                continue
            if best is None or abs(lo - s_hint) < abs(best[0] - s_hint):
                best = (lo, hi)
        return best or (s_hint + 1.0, s_hint + 5.0)

    def _driving_lanes(self, s):
        """[(waypoint, ours)] for every driving lane of the road at route distance s, both
        directions (ours = same direction as the route)."""
        base = self.route.waypoint_at(s)
        if base.is_junction:
            return []
        out = [(base, True)]
        for first_left in (True, False):
            cur, left = base, first_left
            for _ in range(8):
                nxt = cur.get_left_lane() if left else cur.get_right_lane()
                if nxt is None or nxt.lane_type != self.carla.LaneType.Driving:
                    break
                if (nxt.lane_id > 0) != (cur.lane_id > 0):
                    left = not left
                out.append((nxt, (nxt.lane_id > 0) == (base.lane_id > 0)))
                cur = nxt
        return out

    def _spawn_on_lane(self, bp, wp, s_off, yaw_add, dz):
        """bp on lane waypoint wp moved s_off m along that lane's own direction."""
        if abs(s_off) > 0.01:
            nx = wp.next(s_off) if s_off > 0 else wp.previous(-s_off)
            if not nx:
                return None
            wp = nx[0]
        loc = wp.transform.location
        gp = self.world.ground_projection(self.carla.Location(x=loc.x, y=loc.y, z=loc.z + 2.0), 5.0)
        z = (gp.location.z if gp is not None else loc.z) + dz
        tf = self.carla.Transform(self.carla.Location(x=loc.x, y=loc.y, z=z),
                                  self.carla.Rotation(yaw=wp.transform.rotation.yaw + yaw_add))
        a = self.world.try_spawn_actor(bp, tf)
        if a is not None:
            self.props.append(a)
        return a

    def _zone_marking(self, lib, zc):
        """Red lanes (every driving lane, both directions) at the zone entry, around crosswalks and
        at the school-bus stop, plus the painted marks of the v6 package. Returns spots skipped."""
        def find(name):
            try:
                return lib.find('static.prop.' + name)
            except (IndexError, RuntimeError):
                self.log.warn(f'zone marking: no blueprint static.prop.{name}')
                return None
        red, circle, start, end, slow = (find(n) for n in (
            'schoolzoneredlane', 'schoolzonespeedcircle', 'schoolzonestartmark',
            'schoolzoneendmark', 'schoolzoneslowmark'))
        paint_yaw = float(zc.get('paint_yaw', 0.0))   # yaw added to the lane direction for paint
        s0, s1 = float(zc['s_start']), float(zc['s_end'])
        tile = float(zc.get('tile', 10.0))
        skipped = 0
        red_s = set()          # route s of the red tile centres (marks on red go 1 cm higher)

        def red_tiles(centres):
            nonlocal skipped
            for c in centres:
                for wp, ours in self._driving_lanes(c):
                    if red is None or self._spawn_on_lane(red, wp, 0.0, paint_yaw,
                                                          0.01) is None:
                        skipped += 1
                red_s.add(round(c, 1))

        def dz_at(s):
            return 0.02 if any(abs(s - c) <= tile / 2 for c in red_s) else 0.01

        # red intervals (route s), merged, with the crosswalk stripes cut out, then tiled
        crossings = [self._crosswalk_span(float(cs)) for cs in zc.get('crosswalks', [])]
        want = [(s0, s0 + float(zc.get('entry_len', 30.0)))]
        want += [(lo - 20.0, hi + 10.0) for lo, hi in crossings]
        bus = zc.get('bus_stop_s')
        if bus is not None:
            bus = float(bus)
            want.append((bus - 10.0, bus + 20.0))
        want.sort()
        merged = []
        for lo, hi in want:
            if merged and lo <= merged[-1][1]:
                merged[-1] = (merged[-1][0], max(merged[-1][1], hi))
            else:
                merged.append((lo, hi))
        segs = []
        for lo, hi in merged:
            parts = [(lo, hi)]
            for clo, chi in crossings:
                nxt = []
                for a, b in parts:
                    if chi + 0.3 <= a or clo - 0.3 >= b:
                        nxt.append((a, b))
                        continue
                    if clo - 0.3 > a:
                        nxt.append((a, clo - 0.3))
                    if chi + 0.3 < b:
                        nxt.append((chi + 0.3, b))
                parts = nxt
            segs += parts
        centres = []
        for a, b in segs:
            n = int((b - a) // tile)
            centres += [a + tile / 2 + k * tile for k in range(n)]
            if b - a - n * tile >= 3.0:          # remainder: one more tile flush with the end
                centres.append(b - tile / 2)
        red_tiles(centres)

        def paint(bp, s, ours_only, opp_only=False, s_off_ours=0.0, s_off_opp=0.0):
            nonlocal skipped
            if bp is None:
                return
            for wp, ours in self._driving_lanes(s):
                if (ours_only and not ours) or (opp_only and ours):
                    continue
                if self._spawn_on_lane(bp, wp, s_off_ours if ours else s_off_opp,
                                       paint_yaw, dz_at(s)) is None:
                    skipped += 1

        # our direction: 30 circle and "start" inside the entry, "end" before the exit
        paint(circle, s0 + 5.0, True)
        paint(start, s0 + 12.0, True)
        paint(end, s1 - 8.0, True)
        # opposite direction drives towards decreasing s: its entry is s_end, its exit s0
        paint(circle, s1 - 5.0, False, opp_only=True)
        paint(start, s1 - 12.0, False, opp_only=True)
        paint(end, s0 + 8.0, False, opp_only=True)
        def off_stripes(sv, step):
            # move a mark off any crosswalk stripes (two crossings 21 m apart overlap)
            for clo, chi in crossings:
                if clo - 1.5 <= sv <= chi + 1.5:
                    return (chi + 2.0) if step > 0 else (clo - 2.0)
            return sv
        for lo, hi in crossings:
            paint(slow, off_stripes(lo - 18.5, +1), True)       # start of the red before the crossing
            paint(slow, off_stripes(hi + 8.5, -1), False, opp_only=True)
        every = zc.get('speed_circle_every')
        if every:
            busy = [(s0, s0 + 30.0)] + [(lo - 25.0, hi + 15.0) for lo, hi in crossings]
            if bus is not None:
                busy.append((bus - 15.0, bus + 25.0))
            s = s0 + float(every)
            while s < s1 - 20.0:
                if not any(a <= s <= b for a, b in busy):
                    paint(circle, s, True)
                s += float(every)
        # crosswalk waiting spots on the right sidewalk: footprints (toes to the road) and carpet
        fp, carpet = find('schoolzonefootprints'), find('schoolzoneyellowcarpet')
        for lo, _ in crossings:
            sw = self._sidewalk(lo - 1.0, 'right')
            if sw is None:
                skipped += 1
                continue
            yaw = self.route.waypoint_at(lo - 1.0).transform.rotation.yaw
            for bp, at, add, dz in ((carpet, 'middle', 0.0, 0.03), (fp, 'kerb', -90.0, 0.04)):
                if bp is None:
                    continue
                loc = self._sidewalk_location(sw, lo - 1.0, at)
                gp = self.world.ground_projection(self.carla.Location(x=loc.x, y=loc.y, z=loc.z + 2.0), 5.0)
                if gp is not None:
                    loc = self.carla.Location(x=loc.x, y=loc.y, z=gp.location.z + dz)
                a = self.world.try_spawn_actor(bp, self.carla.Transform(loc, self.carla.Rotation(yaw=yaw + add)))
                if a is None:
                    skipped += 1
                else:
                    self.props.append(a)
        self.log.info(f'zone marking: red tiles at {sorted(red_s)}, crosswalks {crossings}, '
                      f'{skipped} spots skipped')
        return skipped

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
