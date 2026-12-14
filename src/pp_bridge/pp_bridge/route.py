"""Fixed route along the CARLA road network (lane follow, straightest branch at junctions)."""
import math


def _yaw_diff_deg(a, b):
    d = (a - b + 180.0) % 360.0 - 180.0
    return abs(d)


def _choose(options, wp, turn):
    """Branch toward `turn`: look 15 m down each option and compare the heading change
    (CARLA yaw grows clockwise seen from above, so a right turn is a positive change)."""
    yaw = wp.transform.rotation.yaw

    def change(w):
        far = w.next(15.0)
        end = far[0] if far else w
        return (end.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0
    if turn == 'right':
        return max(options, key=change)
    if turn == 'left':
        return min(options, key=change)
    if turn == 'straight':
        return min(options, key=lambda w: abs(change(w)))
    raise ValueError(f'route.turns: {turn!r} is not left / right / straight')


class Route:
    def __init__(self, carla, cmap, start_location, length, step=2.0, lane_shift=0, turns=None):
        """lane_shift: lanes to the left (+) / right (-) of the start lane, same direction only
        (S6: ego in the inner lane, large vehicle stopped in the outer lane).
        turns: choices at successive branch points, each 'left' | 'right' | 'straight'; after
        the list (or without it) the straightest branch, as before (one-lap route, 12/14)."""
        self.carla = carla
        wp = cmap.get_waypoint(start_location, project_to_road=True,
                               lane_type=carla.LaneType.Driving)
        for _ in range(abs(int(lane_shift))):
            nb = wp.get_left_lane() if lane_shift > 0 else wp.get_right_lane()
            if nb is None or nb.lane_type != carla.LaneType.Driving or \
                    (nb.lane_id > 0) != (wp.lane_id > 0):
                raise RuntimeError(f'route.lane_shift {lane_shift}: no same-direction driving lane '
                                   f'next to road {wp.road_id} lane {wp.lane_id}')
            wp = nb
        self.start_lane = (wp.road_id, wp.lane_id)
        self.turns_used = []     # [(route s of the branch point, choice)]
        wps = [wp]
        total = 0.0
        while total < length:
            nxt = wp.next(step)
            if not nxt:
                break
            yaw = wp.transform.rotation.yaw
            if len(nxt) > 1 and turns and len(self.turns_used) < len(turns):
                wp = _choose(nxt, wp, turns[len(self.turns_used)])
                self.turns_used.append((round(total, 1), turns[len(self.turns_used)]))
            else:
                nxt.sort(key=lambda w: _yaw_diff_deg(w.transform.rotation.yaw, yaw))
                wp = nxt[0]
            total += wps[-1].transform.location.distance(wp.transform.location)
            wps.append(wp)
        self.wps = wps
        self.xy = [(w.transform.location.x, w.transform.location.y) for w in wps]
        self.cum = [0.0]
        for i in range(1, len(self.xy)):
            (x0, y0), (x1, y1) = self.xy[i - 1], self.xy[i]
            self.cum.append(self.cum[-1] + math.hypot(x1 - x0, y1 - y0))
        self._hint = 0
        self.shift = None      # (s0, length, width): scenario 8 lane change to the left lane

    def shift_at(self, s):
        """Lateral shift (m, + = left) of the route at route distance s: 0 before s0, a half
        cosine over `length` m, then the full lane width (lateral acceleration peak
        pi^2/2 * width * v^2 / length^2: 3.5 m over 30 m at 8.33 m/s is 1.3 m/s^2). With a hold
        distance the route comes back to the original lane after it (overtaking: out, past the
        obstacle, back in) over the same length."""
        if self.shift is None:
            return 0.0
        s0, length, width = self.shift[:3]
        hold = self.shift[3] if len(self.shift) > 3 else None
        if s <= s0:
            return 0.0
        if s < s0 + length:
            return width * (1.0 - math.cos(math.pi * (s - s0) / length)) / 2.0
        if hold is None or s <= s0 + length + hold:
            return width
        s1 = s0 + length + hold
        if s >= s1 + length:
            return 0.0
        return width * (1.0 + math.cos(math.pi * (s - s1) / length)) / 2.0

    def change_lane_left(self, s0, length, hold=None):
        """Shift the route into the left lane from s0 (scenario 8); with `hold` (m) come back
        after it. Returns the lane width or None if there is no same-direction driving lane on
        the left over the whole manoeuvre. route.xy / cum (used by project() and /map/route)
        follow the shifted line; wps stay the original lane centre (scenario placement)."""
        width = None
        end = s0 + 2.0 * length + hold if hold is not None else s0 + length + 10.0
        for s in [s0 + k * 2.0 for k in range(int((end - s0) / 2.0) + 1)]:
            wp = self.waypoint_at(min(s, self.length))
            nb = wp.get_left_lane()
            if nb is None or nb.lane_type != self.carla.LaneType.Driving or \
                    (nb.lane_id > 0) != (wp.lane_id > 0):
                return None
            width = width or wp.lane_width
        self.shift = (float(s0), float(length), float(width)) + \
            ((float(hold),) if hold is not None else ())
        base = [(w.transform.location.x, w.transform.location.y, w.transform.get_right_vector())
                for w in self.wps]
        xy = []
        for (x, y, r), c in zip(base, self.cum):
            d = self.shift_at(c)
            xy.append((x - r.x * d, y - r.y * d))
        self.xy = xy
        cum = [0.0]
        for i in range(1, len(xy)):
            cum.append(cum[-1] + math.hypot(xy[i][0] - xy[i - 1][0], xy[i][1] - xy[i - 1][1]))
        self.cum = cum
        return width

    @property
    def length(self):
        return self.cum[-1]

    def waypoint_at(self, s):
        """carla.Waypoint at route distance s (m)."""
        s = max(0.0, min(s, self.length))
        i = 0
        while i + 1 < len(self.cum) and self.cum[i + 1] <= s:
            i += 1
        rem = s - self.cum[i]
        wp = self.wps[i]
        if rem > 0.05:
            nxt = wp.next(rem)
            if nxt:
                yaw = wp.transform.rotation.yaw
                nxt.sort(key=lambda w: _yaw_diff_deg(w.transform.rotation.yaw, yaw))
                wp = nxt[0]
        return wp

    def offset_location(self, s, lateral, dz=0.0):
        """Location at route distance s, shifted `lateral` m to the right (CARLA right vector)."""
        wp = self.waypoint_at(s)
        tf = wp.transform
        r = tf.get_right_vector()
        loc = self.carla.Location(x=tf.location.x + r.x * lateral,
                                  y=tf.location.y + r.y * lateral,
                                  z=tf.location.z + dz)
        return loc, wp

    def drive_xy(self, offset_left=0.0):
        """Route points shifted `offset_left` m to the left of the lane centre (+ = left).
        Used as the ego's driving line (route.ego_offset, R1: pass a van that sticks into the
        lane). Scenario placement and route_s still use the lane centre."""
        if not offset_left:
            return list(self.xy)
        out = []
        for (x, y), w in zip(self.xy, self.wps):
            r = w.transform.get_right_vector()
            out.append((x - r.x * offset_left, y - r.y * offset_left))
        return out

    def project(self, x, y):
        """Route distance s of point (x, y) in CARLA coords (searches near the last result).

        Before the first point / after the last point, s is extended along the first / last
        segment (s < 0 before the start, s > length past the end) instead of being clamped.
        Same definition as pp_planning RouteProjector, so /ego/state.route_s matches the
        projection of the ego pose onto /map/route (11/07 rehearsal: EGO_ROUTE_MISMATCH past the
        route end when route_s was clamped at the length).
        """
        n = len(self.xy)
        lo = max(0, self._hint - 10)
        hi = min(n - 1, self._hint + 60)
        best_d2, best_s, best_i = float('inf'), 0.0, self._hint
        for i in range(lo, hi):
            (x0, y0), (x1, y1) = self.xy[i], self.xy[i + 1]
            dx, dy = x1 - x0, y1 - y0
            seg2 = dx * dx + dy * dy
            raw = 0.0 if seg2 == 0 else ((x - x0) * dx + (y - y0) * dy) / seg2
            t = max(0.0, min(1.0, raw))
            px, py = x0 + t * dx, y0 + t * dy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best_d2:
                if (i == 0 and raw < 0.0) or (i == n - 2 and raw > 1.0):
                    t = raw  # extend beyond the route ends
                best_d2, best_i = d2, i
                best_s = self.cum[i] + t * math.sqrt(seg2)
        self._hint = best_i
        return best_s

    def global_plan(self, road_option):
        """[(waypoint, RoadOption)] for agents LocalPlanner."""
        return [(w, road_option.LANEFOLLOW) for w in self.wps]
