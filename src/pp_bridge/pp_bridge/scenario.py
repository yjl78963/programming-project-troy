"""Scenario actors placed along the route.

ParkedCrossing (S2/S3/S5/S6): a parked vehicle at the right edge of the lane, and (optionally) a
child pedestrian hidden just past its front end. When the ego front gets within `trigger_distance`
(route distance) of the crossing line, the pedestrian walks left across the lane at `speed`.
The same trigger rule is applied regardless of how the ego slows down (README §7).

pedestrian | pedestrians (S7: a list, crossed in order). Per pedestrian:
  enabled, blueprint (child | walker id), ahead_of_occluder, side_gap, trigger_distance, speed,
  cross_distance  as in S2
  after_previous   true: armed only after the previous pedestrian finished crossing (S7)
  min_ego_speed    m/s, also require ego speed >= this (S7 "right after restarting"; 0 = off)
  enter_after_previous  true: wait out of sight (behind the ego start) and step into the start spot
                   only when the previous pedestrian has finished crossing (implies after_previous).
                   11/05: a second child placed 1.2 m further out was visible from 58 m (up to 111 px)
                   through the gap in front of the van; this keeps it exactly as hidden as the first.
  A pedestrian whose crossing line the ego front has already passed is never triggered.
  The trigger stays the same rule for every method (proposed / AEB / fixed slow); if the ego
  never gets there (stopped for good, collided), the pedestrian is simply never triggered.

occluder keys:
  blueprint        vehicle blueprint id (S6: truck / bus)
  s | front_s      route distance of the bounding-box center, or of the front end. Use front_s to
                   keep the crossing line fixed while changing the occluder length (S2 vs S6).
  placement        shoulder (default): at the right edge of the ego lane, `lane_intrusion` m inside it
                   right_lane: centered in the lane to the right of the ego lane (stopped bus/truck,
                   S6), shifted by `lane_offset` m (+ = further right)
                   ego_lane: centered in the ego lane, shifted by `lane_offset` m (+ = right):
                   a broken-down vehicle that blocks the lane (S8, lane change)
  lane_intrusion   m of the occluder inside the ego lane (placement: shoulder)
  spawn_dz         m above the road when placed
  physics          true (default): settles with hand brake. false: fixed in place (kinematic),
                   use if a large vehicle tilts on the curb.
"""
import math


def initialize_scenario_velocity(ego,controller,carla,cfg):
    """Identical initial condition for every method; not a planning input."""
    value=cfg.get('initial_ego_speed_mps',0.)
    if type(value) not in (int,float) or not math.isfinite(value) or not 0<=value<=8.33:
        raise ValueError('INVALID_INITIAL_EGO_SPEED')
    if value:
        forward=ego.get_transform().get_forward_vector()
        ego.apply_control(carla.VehicleControl(throttle=0.,brake=0.,hand_brake=False))
        ego.set_target_velocity(carla.Vector3D(x=forward.x*value,y=forward.y*value,z=forward.z*value))
        if controller is not None:controller.reset(value)
    return float(value)

class ParkedCrossing:
    def __init__(self, carla, world, route, cfg, logger):
        self.carla = carla
        self.world = world
        self.route = route
        self.cfg = cfg
        self.log = logger
        self.occluder = None
        self.peds = []          # list of dict, crossing order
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
        elif placement == 'ego_lane':
            lateral = oc.get('lane_offset', 0.0)
        else:
            raise RuntimeError(f'occluder.placement must be shoulder | right_lane | ego_lane, got "{placement}"')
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
        self.occluder_width = width
        self.occluder_settled_lateral = lateral
        self.log.info(f'occluder {bp.id} center s={center_s:.2f} m, front s={self.occluder_front_s:.2f} m, '
                      f'{length:.2f}x{width:.2f}x{height:.2f} m (LxWxH), '
                      f'bbox offset ({bx:.2f}, {by:.2f}) m, lateral {lateral:.2f} m right of lane '
                      f'center (lane width {wp.lane_width:.2f} m, {placement}; bbox edge '
                      f'{gap:+.2f} m from the ego lane edge, - = inside), physics {self.physics}')

        if 'pedestrian' in self.cfg and 'pedestrians' in self.cfg:
            raise RuntimeError('give either "pedestrian" (one) or "pedestrians" (list), not both')
        cfgs = self.cfg.get('pedestrians') or [self.cfg.get('pedestrian') or {}]
        cfgs = [pc for pc in cfgs if pc and pc.get('enabled', True)]
        if not cfgs:
            self.log.info('no pedestrian (S3-type run)')
            return
        for i, pc in enumerate(cfgs):
            if i == 0 and pc.get('after_previous'):
                raise RuntimeError('pedestrians[0].after_previous: there is no previous pedestrian')
            wbp = self._walker_blueprint(lib, pc.get('blueprint', 'child'))
            if wbp.has_attribute('is_invincible'):
                wbp.set_attribute('is_invincible', 'false')
            if wbp.has_attribute('role_name'):
                wbp.set_attribute('role_name', 'hidden_pedestrian')
            cross_s = self.occluder_front_s + pc.get('ahead_of_occluder', 0.6)
            ped_lat = lateral + width / 2.0 + pc.get('side_gap', 0.3)
            ploc, pwp = self.route.offset_location(cross_s, ped_lat, dz=1.0)
            prot = carla.Rotation(yaw=pwp.transform.rotation.yaw - 90.0)  # facing the road (left)
            target = carla.Transform(ploc, prot)
            enter = bool(pc.get('enter_after_previous'))
            if enter and i == 0:
                raise RuntimeError('pedestrians[0].enter_after_previous: there is no previous pedestrian')
            if enter:   # wait beside the ego start, behind the camera, until the previous one crossed
                hold, _ = self.route.offset_location(0.0, ped_lat + 0.5 * i, dz=1.0)
                walker = world.try_spawn_actor(wbp, carla.Transform(hold, prot))
            else:
                walker = world.try_spawn_actor(wbp, target)
            if walker is None:
                raise RuntimeError(
                    f'pedestrian {i} spawn failed at s={cross_s:.1f}, lateral {ped_lat:.2f} m (blocked '
                    f'by a building/pole or another pedestrian?). Change ahead_of_occluder / side_gap.')
            r = pwp.transform.get_right_vector()
            n = math.hypot(r.x, r.y)
            self.peds.append(dict(
                cfg=pc, walker=walker, cross_s=cross_s,
                cross_dir=carla.Vector3D(x=-r.x / n, y=-r.y / n, z=0.0),   # toward the left
                walk_start=None, triggered=False, stopped=False, trigger_tick=None,
                trigger_sim_time=None, target=target, enter=enter, entered_tick=None))
            cond = (' after the previous one crossed' if pc.get('after_previous') or enter else '') + \
                (' (waits out of sight, enters then)' if enter else '') + \
                (f', ego >= {pc["min_ego_speed"]:.1f} m/s' if pc.get('min_ego_speed') else '')
            self.log.info(f'pedestrian {i} {wbp.id} at s={cross_s:.1f} m, lateral {ped_lat:.2f} m; '
                          f'trigger at {pc["trigger_distance"]:.1f} m{cond}, speed {pc["speed"]:.2f} m/s')

    # first pedestrian, for single-pedestrian callers
    @property
    def walker(self):
        return self.peds[0]['walker'] if self.peds else None

    @property
    def cross_s(self):
        return self.peds[0]['cross_s'] if self.peds else None

    @property
    def triggered(self):
        return bool(self.peds) and self.peds[0]['triggered']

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
        dx, dy = cx - self.occluder_target[0], cy - self.occluder_target[1]
        drift = math.hypot(dx, dy)
        # split along the route at the occluder: along (+ = forward), toward_ego (+ = into the lane)
        wp = self.route.waypoint_at(self.occluder_front_s - bb.extent.x)
        wf, wr = wp.transform.get_forward_vector(), wp.transform.get_right_vector()
        along = dx * wf.x + dy * wf.y
        toward_ego = -(dx * wr.x + dy * wr.y)
        self.occluder_settled_lateral = self.occluder_lateral - toward_ego
        tilt = max(abs(tf.rotation.roll), abs(tf.rotation.pitch))
        msg = (f'occluder settled: drift {drift:.2f} m (along {along:+.2f}, toward ego lane '
               f'{toward_ego:+.2f}), roll {tf.rotation.roll:.1f}, pitch {tf.rotation.pitch:.1f} deg')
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
    def update(self, frame, sim_time, ego_front_s, ego_speed=0.0):
        """Returns [(walker_id, gap_m)] for pedestrians triggered this tick."""
        new = []
        for i, ped in enumerate(self.peds):
            pc = ped['cfg']
            gap = ped['cross_s'] - ego_front_s
            prev_done = i > 0 and self.peds[i - 1]['stopped']
            if ped['enter'] and ped['entered_tick'] is None:
                if prev_done:
                    ped['walker'].set_transform(ped['target'])
                    ped['entered_tick'] = frame
                    self.log.info(f'{self.tag} pedestrian {i} entered its start spot at tick {frame}')
                continue
            armed = (not (pc.get('after_previous') or ped['enter']) or prev_done)
            if ped['enter'] and frame - ped['entered_tick'] < 3:   # let it settle on the ground
                armed = False
            if (not ped['triggered'] and armed and 0.0 < gap <= pc['trigger_distance']
                    and ego_speed >= pc.get('min_ego_speed', 0.0)):
                ped.update(triggered=True, trigger_tick=frame, trigger_sim_time=sim_time,
                           walk_start=ped['walker'].get_location())
                new.append((ped['walker'].id, gap))
                self.log.info(f'{self.tag} pedestrian {i} triggered: tick {frame}, sim {sim_time:.2f} s, '
                              f'gap {gap:.2f} m, ego {ego_speed:.2f} m/s')
            if ped['triggered'] and not ped['stopped']:
                cur, st, d = ped['walker'].get_location(), ped['walk_start'], ped['cross_dir']
                walked = (cur.x - st.x) * d.x + (cur.y - st.y) * d.y
                if walked >= pc.get('cross_distance', 7.0):
                    ped['stopped'] = True
                    ped['walker'].apply_control(self.carla.WalkerControl(speed=0.0))
                    self.log.info(f'{self.tag} pedestrian {i} finished crossing at tick {frame}')
                else:
                    ped['walker'].apply_control(
                        self.carla.WalkerControl(direction=d, speed=float(pc['speed'])))
        return new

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
            'trigger_tick': self.peds[0]['trigger_tick'] if self.peds else None,
            'trigger_sim_time': self.peds[0]['trigger_sim_time'] if self.peds else None,
            'pedestrians': [{'walker_id': d['walker'].id, 'cross_s': round(d['cross_s'], 2),
                             'trigger_tick': d['trigger_tick'], 'crossed': d['stopped']}
                            for d in self.peds],
        }

    def destroy(self):
        for a in [d['walker'] for d in self.peds] + [self.occluder]:
            if a is not None:
                try:
                    a.destroy()
                except RuntimeError:
                    pass


class MultiScene:
    """Several ParkedCrossing events on one route (one-lap demo route, Kim Jaewon 12/14).

    Scenario key `events`: a list of {name, occluder, pedestrian | pedestrians}, each the same
    keys as a single-event scenario. Same interface as ParkedCrossing for the bridge; the side
    clearance log uses the first event."""

    def __init__(self, carla, world, route, cfg, logger):
        self.items = []
        for i, ev in enumerate(cfg['events']):
            sub = {k: v for k, v in cfg.items() if k not in ('events', 'occluder', 'pedestrian', 'pedestrians')}
            sub.update({k: ev[k] for k in ('occluder', 'pedestrian', 'pedestrians') if k in ev})
            sub['id'] = f'{cfg.get("id", "LAP")}:{ev.get("name", i)}'
            self.items.append(ParkedCrossing(carla, world, route, sub, logger))

    def spawn(self):
        for item in self.items:
            if item.cfg.get('occluder'):
                item.spawn()

    def __getattr__(self, name):
        # occluder_lateral / occluder_width / occluder_settled_lateral / occluder_front_s / walker
        items = self.__dict__.get('items') or []
        if not items:
            raise AttributeError(name)
        return getattr(items[0], name)

    def check_settled(self):
        for item in self.items:
            item.check_settled()

    def update(self, frame, sim_time, ego_front_s, ego_speed=0.0):
        new = []
        for item in self.items:
            new += item.update(frame, sim_time, ego_front_s, ego_speed)
        return new

    def static_obstacles(self):
        return [o for item in self.items for o in item.static_obstacles()]

    def summary(self):
        return {'events': [dict(name=item.cfg['id'], **item.summary()) for item in self.items]}

    def destroy(self):
        for item in self.items:
            item.destroy()
