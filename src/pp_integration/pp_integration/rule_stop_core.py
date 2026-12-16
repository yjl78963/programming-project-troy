"""Traffic-rule stops for scenarios 5 and 6 (Kim Jaewon, 12/14). No ROS.

Scenario 5, unsignalled crosswalk in a school zone (Road Traffic Act art. 27 (7)):
    stop before the stop line whether or not anyone is there, then go on.
Scenario 6, stopped children's school bus (art. 51 (1)(2)):
    a vehicle in the bus lane or the lane next to it stops briefly, checks, then passes slowly.

The risk node's own rule input is one bool per tick and maps True to an immediate 0 m/s cap
(risk_integration.py). A bool can't say *where* to stop, so this module gives a speed cap
instead: v_cap(d) = sqrt(2 a (d - stop_margin)) with d = distance from the front bumper to the
stop line. The risk request is lowered to that cap (rule_risk.py), the supervisor still takes
the minimum of all requests, so the rule can only make the car slower, never faster.

Stop lifecycle: APPROACH -> HOLD (speed < v_stop, kept dwell s) -> PASS (optional slow cap until
pass_until_s) -> DONE. A stop that the car overruns by more than overrun_m without stopping is
marked MISSED (logged, no cap: braking hard past the line is worse than going on).
"""
import math
from dataclasses import dataclass, field

APPROACH, HOLD, PASS, DONE, MISSED = 'APPROACH', 'HOLD', 'PASS', 'DONE', 'MISSED'


@dataclass
class RuleStop:
    kind: str                  # CROSSWALK | SCHOOL_BUS
    stop_s: float              # m along route: where the front bumper must stop
    dwell: float               # s held below v_stop
    pass_speed: float = None   # m/s cap after the hold (None = no cap)
    pass_until_s: float = None # m along route the *rear* bumper must pass to end the slow cap
    key: object = None
    state: str = APPROACH
    hold_start: float = None
    log: list = field(default_factory=list)


class RuleStopCore:
    def __init__(self, *, decel=1.5, stop_margin=0.5, v_stop=0.1, front=2.4, rear=2.4,
                 overrun=1.5, lookahead=60.0, bus_length=12.0, bus_max_gap=4.0, bus_window=50.0,
                 bus_stop_gap=2.0, bus_dwell=3.0, bus_pass_speed=2.78, bus_pass_margin=2.0):
        for name, value in dict(decel=decel, stop_margin=stop_margin, v_stop=v_stop, front=front,
                                rear=rear, overrun=overrun, lookahead=lookahead).items():
            if not math.isfinite(value) or value < 0 or (name == 'decel' and value <= 0):
                raise ValueError(f'INVALID_RULE_PARAMETER:{name}')
        self.decel, self.stop_margin, self.v_stop = decel, stop_margin, v_stop
        self.front, self.rear, self.overrun, self.lookahead = front, rear, overrun, lookahead
        self.bus = dict(length=bus_length, window=bus_window, max_gap=bus_max_gap, stop_gap=bus_stop_gap,
                        dwell=bus_dwell, pass_speed=bus_pass_speed, pass_margin=bus_pass_margin)
        self.stops = []
        self.seen_bus = set()

    def add_static(self, kind, stop_s, dwell, pass_speed=None, pass_until_s=None):
        if not math.isfinite(stop_s) or not math.isfinite(dwell) or dwell < 0:
            raise ValueError('INVALID_RULE_STOP')
        self.stops.append(RuleStop(kind, float(stop_s), float(dwell), pass_speed, pass_until_s,
                                   key=(kind, round(float(stop_s), 1))))

    def observe_occlusions(self, ego_s, occlusions, bus_seen):
        """occlusions: iterable of (obstacle_id, s_start, s_end, lateral_gap) from the LiDAR
        stationary candidates (/planning/zone_info). bus_seen: the camera rule detector saw a bus
        in enough recent frames. The LiDAR candidate extent is a fixed 6 m (lidar_occluder_core
        recovery), so the *camera* says "bus" and the LiDAR says *where*: the nearest stationary
        candidate beside the ego lane (0 < gap <= bus_max_gap) still ahead of the front bumper
        becomes the stop, its rear edge s_start the reference. Returns the stops added."""
        if not bus_seen or any(st.kind == 'SCHOOL_BUS' and st.state not in (DONE, MISSED)
                               for st in self.stops):
            return []      # one bus at a time: the camera still sees the bus being handled
        best = None
        for oid, s_start, s_end, gap in occlusions:
            if oid in self.seen_bus or not all(map(math.isfinite, (s_start, s_end, gap))):
                continue
            if not 0 < gap <= self.bus['max_gap']:
                continue
            stop_s = s_start-self.bus['stop_gap']
            if stop_s < ego_s+self.front or s_start > ego_s+self.front+self.bus['window']:
                continue     # already alongside (too late), or too far to match the camera
            if best is None or s_start < best[1]:
                best = (oid, s_start, s_end)
        if best is None:
            return []
        oid, s_start, s_end = best
        self.seen_bus.add(oid)
        far = max(s_end, s_start+self.bus['length'])
        stop = RuleStop('SCHOOL_BUS', s_start-self.bus['stop_gap'], self.bus['dwell'],
                        self.bus['pass_speed'], far+self.bus['pass_margin'], key=('SCHOOL_BUS', oid))
        self.stops.append(stop)
        return [stop]

    def update(self, t, ego_s, speed):
        """t: sim time (s). Returns (cap m/s or None, reason or None, transitions list)."""
        cap, reason, events = None, None, []
        front, rear = ego_s+self.front, ego_s-self.rear
        for stop in self.stops:
            before = stop.state
            d = stop.stop_s-front
            if stop.state == APPROACH:
                if d < -self.overrun:
                    stop.state = MISSED
                elif abs(speed) < self.v_stop and d <= self.stop_margin+1.5:
                    stop.state, stop.hold_start = HOLD, t
                elif d <= self.lookahead:
                    c = math.sqrt(2*self.decel*max(0., d-self.stop_margin))
                    cap, reason = _lower(cap, reason, c, f'RULE_{stop.kind}_APPROACH d={d:.1f}')
            if stop.state == HOLD:
                if t-stop.hold_start >= stop.dwell:
                    stop.state = PASS if stop.pass_speed is not None else DONE
                else:
                    cap, reason = _lower(cap, reason, 0., f'RULE_{stop.kind}_HOLD')
            if stop.state == PASS:
                if stop.pass_until_s is None or rear > stop.pass_until_s:
                    stop.state = DONE
                else:
                    cap, reason = _lower(cap, reason, stop.pass_speed, f'RULE_{stop.kind}_PASS')
            if stop.state != before:
                events.append((stop.kind, stop.key, before, stop.state, round(d, 2), round(t, 2)))
        return cap, reason, events


class SignLimit:
    """Scenario 3: a "speed limit 30" sign seen by the camera caps the speed to `limit`, ramping
    down from the speed when it was seen at `decel` (no distance needed), and holds until the ego
    leaves the map's school zone after having been in it, or `hold` m after the sign if the map
    has no zone (sign only). Map and sign agreement is reported, not required (either one alone
    already slows the car: the map through zone_manager, the sign through this cap)."""

    def __init__(self, *, limit=8.33, decel=1.5, hold=200.0):
        self.limit, self.decel, self.hold = limit, decel, hold
        self.seen = None          # (t, s, v) when first confirmed
        self.in_zone = False
        self.done = False

    def update(self, t, ego_s, speed, sign_seen, zone_is_school, map_next_school):
        """-> (cap or None, reason or None, map_agrees or None)"""
        if self.done:
            return None, None, None
        if self.seen is None:
            if not sign_seen:
                return None, None, None
            self.seen = (t, ego_s, max(speed, self.limit))
        t0, s0, v0 = self.seen
        self.in_zone = self.in_zone or zone_is_school
        if (self.in_zone and not zone_is_school) or (not self.in_zone and ego_s-s0 > self.hold):
            self.done = True
            return None, 'RULE_SIGN30_END', None
        cap = max(self.limit, v0-self.decel*(t-t0))
        agrees = bool(zone_is_school or map_next_school)
        return cap, f'RULE_SIGN30 map={"agree" if agrees else "none"}', agrees


def lane_change_start(ego_s, occlusions, *, length=30.0, margin=3.0, front=2.4, horizon=60.0):
    """Scenario 8: a stationary LiDAR candidate that overlaps the ego line (lateral_gap 0) blocks
    the lane. Returns (s0, obstacle_id) where the route shift to the left lane must start so it is
    complete `margin` m before the obstacle rear reaches the front bumper, or (None, reason).
    The bridge checks the HD map for a same-direction left lane and refuses otherwise."""
    blocked = [(s_start, oid) for oid, s_start, s_end, gap in occlusions
               if math.isfinite(s_start) and gap == 0 and s_start > ego_s+front]
    if not blocked:
        return None, 'NO_BLOCKING_OBSTACLE'
    s_start, oid = min(blocked)
    if s_start-(ego_s+front) > horizon:
        return None, 'BLOCKED_TOO_FAR'
    s0 = s_start-margin-front-length
    if s0 < ego_s+1.0:
        return None, 'BLOCKED_TOO_CLOSE'
    return s0, oid


def _lower(cap, reason, value, why):
    return (value, why) if cap is None or value < cap else (cap, reason)
