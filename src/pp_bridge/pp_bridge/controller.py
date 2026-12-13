"""Own vehicle controller (replaces the CARLA LocalPlanner when `controller: own`).

Lateral:      Stanley at the front axle, with a steering-rate limit.
Longitudinal: jerk- and acceleration-limited speed profile toward the Supervisor target,
              then PI on (profile speed - measured speed) added to the profile acceleration, and
              the measured CARLA map (longitudinal_map.py) turns that acceleration into throttle.
              Deceleration is made by lowering the throttle (engine braking); the brake, which is
              nearly on/off in CARLA, only finishes a stop below brake_speed, holds, and acts in
              emergencies or when coasting is far too weak.
Emergency:    full brake, profile reset to the measured speed (same as the LocalPlanner path).

Pure Python on plain floats (CARLA world frame: x forward-east, y right/south, yaw deg clockwise
seen from above), so it can be tuned offline (scripts/tune_controller.py) and used in the bridge.
All gains are parameters (bridge.yaml `own.*`).
"""
import math
from dataclasses import dataclass

from .longitudinal_map import coast_accel, throttle_for

BRAKE_START = 0.05   # first brake value when the brake comes on (below that CARLA barely differs)


@dataclass
class Gains:
    # lateral
    k_stanley: float = 2.0        # cross-track gain
    k_soft: float = 2.0           # m/s, softening term (low speed)
    k_yaw_damp: float = 0.10      # s, yaw-rate damping on the heading term
    k_curv_ff: float = 1.0        # path-curvature feed-forward (1 = kinematic atan(L*kappa))
    curv_lookahead: float = 6.0   # m ahead of the front axle over which curvature is averaged
    max_steer_rate: float = 1.5   # normalized steer units per second
    # speed profile
    a_max: float = 1.5            # m/s^2, acceleration limit
    d_max: float = 3.0            # m/s^2, deceleration limit (non-emergency, incl. MRM)
    j_max: float = 3.0            # m/s^3, jerk limit
    k_v: float = 2.0              # 1/s, profile acceleration demand per m/s of speed gap
    a_min: float = 0.5            # m/s^2, least profile accel while |gap| > 0.05 m/s (no slow tail)
    prof_lead: float = 1.0        # m/s, profile may lead the measured speed by at most this
    decel_lead: float = 0.2       # m/s, while slowing down the profile stays at most this above v
    # PI on speed -> acceleration command (m/s^2), then the measured throttle map
    kp_a: float = 1.5             # (m/s^2) per (m/s)
    ki_a: float = 0.3             # (m/s^2) per (m/s * s)
    i_max_a: float = 1.5          # m/s^2, integral clamp (cruise only, so a wide clamp is safe)
    i_cruise_a: float = 0.2       # m/s^2, integrate only while |profile accel| is below this (cruise);
                                  # 11/05 own_v4: integral built up during gear-shift lag overshot 0.47 m/s
    # actuators (outside emergencies). 11/05 CARLA calibration: coast -1.8..-4.7 m/s^2,
    # brake 0.02 already -4.6 (3 m/s) .. -21 (5.5..8.3 m/s, peak)
    thr_rate: float = 0.8         # throttle increase per second
    thr_rate_down: float = 1.5    # throttle decrease per second (engine braking comes in smoothly)
    brk_rate: float = 1.0         # brake increase per second (release is free)
    brake_speed: float = 1.0      # m/s, below this the brake finishes a stop (profile at 0)
    brake_margin: float = 2.5     # m/s^2, brake while moving only if the command is this far below coasting
    brake_min: float = 0.05       # brake used for that rare case
    hold_brake: float = 0.3       # brake while finishing the stop / standing with target 0
    stand_speed: float = 0.3      # m/s, below this the vehicle counts as standing
    # end of route: stop there like the LocalPlanner does (11/05 S2 run drove past the end at 30 km/h)
    end_margin: float = 2.0       # m before the last route point where the speed cap reaches 0
    end_decel: float = 2.0        # m/s^2 used for the cap (below d_max so the jerk-limited profile keeps up)
    # target is an upper bound (legal limit, e.g. school zone 30 km/h), not a value to hover around:
    # track it from below. 11/09 S1 run tracked 8.33 m/s at up to +0.17 m/s (30.6 km/h in the zone).
    cap_margin: float = 0.3       # m/s subtracted from the target at and above cap_full_speed
    cap_start_speed: float = 2.5  # m/s, low margin at or below this
    cap_full_speed: float = 5.0   # m/s, full margin from here; linear in between
    # 11/10 S3 creep run: the 1.0 m/s side-occlusion creep bound was tracked at up to 1.027 m/s and
    # each crossing tripped STOPPING_ENVELOPE_EXCEEDED (emergency stop, ~9 stop-go cycles).
    cap_low_margin: float = 0.1   # m/s subtracted at and below cap_start_speed (at most half the target)
    # restarting from a standstill toward a low bound overshoots (throttle needed to get moving):
    # for crawl bounds (<= cap_guard_max, e.g. the 1.0 m/s occlusion creep) the throttle is cut at
    # once (no rate limit) close to the bound, and brake_min is added if the speed still rises just
    # below it. Not for higher bounds: the 2.0 m/s fixed-slow baseline averaged ~1.5 m/s with it.
    cap_guard: float = 0.30       # m/s below the requested low bound: throttle 0
    cap_guard_brake: float = 0.10 # m/s below the requested low bound, speed still rising: + brake_min
    cap_guard_max: float = 1.0    # m/s, the guard applies to bounds up to this
    # 11/16 closed_s3_prop_cb1: the guard above made a limit cycle in the creep zone (bound 1.0 m/s,
    # mean 0.40 m/s, 19 cycles of 0.9 -> 0.02 m/s in one tick): brake_min stops the car dead at
    # crawl speed, then the throttle has to restart it. Taper mode (> 0): the throttle ceiling fades
    # linearly from full at (bound - cap_guard) to 0 at (bound - cap_guard_brake) with no brake;
    # the brake only comes on within cap_guard_last of the bound while the speed still rises.
    # 0 = previous behaviour (11/12 presentation version).
    cap_guard_taper: float = 0.0  # 0: brake-pulse guard, > 0: throttle taper
    cap_guard_last: float = 0.03  # m/s below the bound: last-resort brake_min (taper mode only)


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class OwnController:
    def __init__(self, path_xy, dt, wheelbase, max_steer_deg, gains=None):
        """path_xy: route points [(x, y)] in CARLA world coords (2 m spacing is fine)."""
        if len(path_xy) < 2:
            raise ValueError('path needs at least 2 points')
        self.xy = list(path_xy)
        self.cum = [0.0]
        for i in range(1, len(self.xy)):
            (x0, y0), (x1, y1) = self.xy[i - 1], self.xy[i]
            self.cum.append(self.cum[-1] + math.hypot(x1 - x0, y1 - y0))
        self.dt = dt
        self.L = wheelbase
        self.max_steer = math.radians(max_steer_deg)
        self.g = gains or Gains()
        self.v_prof = 0.0
        self.a_prof = 0.0
        self._v_prev = 0.0
        self.i_err = 0.0
        self.prev_err = 0.0
        self.steer = 0.0
        self.thr, self.brk = 0.0, 0.0     # last applied commands (rate limits)
        self._thr_limited = False
        self._hint = 0
        self.last = {}            # diagnostics of the last step (cross-track, heading error, ...)

    # ── path geometry ────────────────────────────────────
    def _nearest(self, x, y):
        n = len(self.xy)
        lo, hi = max(0, self._hint - 10), min(n - 1, self._hint + 60)
        best = (float('inf'), self._hint, 0.0)
        for i in range(lo, hi):
            (x0, y0), (x1, y1) = self.xy[i], self.xy[i + 1]
            dx, dy = x1 - x0, y1 - y0
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / seg2))
            d2 = (x - x0 - t * dx) ** 2 + (y - y0 - t * dy) ** 2
            if d2 < best[0]:
                best = (d2, i, t)
        self._hint = best[1]
        return best[1], best[2]

    def progress(self, x, y, yaw_deg):
        """Route distance s of the front axle (m)."""
        fx, fy = self._front(x, y, yaw_deg)
        i, t = self._nearest(fx, fy)
        return self.cum[i] + t * (self.cum[i + 1] - self.cum[i])

    def done(self, x, y, yaw_deg, margin=1.0):
        return self.progress(x, y, yaw_deg) >= self.cum[-1] - margin

    def _front(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)
        return x + 0.5 * self.L * math.cos(yaw), y + 0.5 * self.L * math.sin(yaw)

    # ── lateral: Stanley ─────────────────────────────────
    def _steer(self, x, y, yaw_deg, v, yaw_rate):
        g = self.g
        yaw = math.radians(yaw_deg)
        fx, fy = self._front(x, y, yaw_deg)
        i, t = self._nearest(fx, fy)
        (x0, y0), (x1, y1) = self.xy[i], self.xy[i + 1]
        path_yaw = math.atan2(y1 - y0, x1 - x0)
        px, py = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
        # +90 deg from the tangent = vehicle's right in CARLA (y right): positive steer side
        nx, ny = -math.sin(path_yaw), math.cos(path_yaw)
        e = (px - fx) * nx + (py - fy) * ny          # > 0: path is to the right of the front axle
        head = _wrap(path_yaw - yaw) - g.k_yaw_damp * yaw_rate
        ff = g.k_curv_ff * math.atan(self.L * self._curvature(i, t))
        delta = ff + head + math.atan2(g.k_stanley * e, g.k_soft + max(v, 0.0))
        cmd = max(-1.0, min(1.0, delta / self.max_steer))
        step = g.max_steer_rate * self.dt
        self.steer += max(-step, min(step, cmd - self.steer))
        self.last.update(cross_track=e, heading_err=_wrap(path_yaw - yaw), delta=delta)
        return self.steer

    def _curvature(self, i, t):
        """Mean signed curvature (1/m, + = right turn) over curv_lookahead m from segment i."""
        s0 = self.cum[i] + t * (self.cum[i + 1] - self.cum[i])
        j = i
        while j + 1 < len(self.cum) - 1 and self.cum[j + 1] < s0 + self.g.curv_lookahead:
            j += 1
        if j == i:
            return 0.0
        (ax, ay), (bx, by) = self.xy[i], self.xy[i + 1]
        (cx, cy), (dx, dy) = self.xy[j], self.xy[j + 1]
        dyaw = _wrap(math.atan2(dy - cy, dx - cx) - math.atan2(by - ay, bx - ax))
        ds = 0.5 * (self.cum[j] + self.cum[j + 1]) - 0.5 * (self.cum[i] + self.cum[i + 1])
        return dyaw / ds if ds > 0.1 else 0.0

    # ── longitudinal: profile + PID ──────────────────────
    def _profile(self, v_ref, v_meas):
        g, dt = self.g, self.dt
        gap = v_ref - self.v_prof
        a_des = g.k_v * gap
        if abs(gap) > 0.05 and abs(a_des) < g.a_min:
            a_des = math.copysign(g.a_min, gap)
        a_des = max(-g.d_max, min(g.a_max, a_des))
        if abs(gap) <= 0.05 and abs(self.a_prof) <= g.j_max * dt:
            self.v_prof, self.a_prof = v_ref, 0.0     # settled
            return
        da = max(-g.j_max * dt, min(g.j_max * dt, a_des - self.a_prof))
        self.a_prof += da
        self.v_prof += self.a_prof * dt
        if self.v_prof <= 0.0:
            self.v_prof, self.a_prof = 0.0, max(0.0, self.a_prof)
        # do not run away from a vehicle that cannot follow (e.g. braking harder than planned)
        if self.v_prof > v_meas + g.prof_lead:
            self.v_prof = v_meas + g.prof_lead

    def _cap_margin(self, v_ref):
        """Margin below the target so the measured speed stays under it.

        low margin (at most half the target) up to cap_start_speed, linear to cap_margin at
        cap_full_speed. A target of 0 stays 0."""
        g = self.g
        if v_ref <= 0.0:
            return 0.0
        low = max(0.0, min(g.cap_low_margin, 0.5 * v_ref))
        if v_ref <= g.cap_start_speed:
            return low
        span = g.cap_full_speed - g.cap_start_speed
        if span <= 0.0:
            return max(low, g.cap_margin)
        frac = min(1.0, (v_ref - g.cap_start_speed) / span)
        return max(0.0, g.cap_low_margin + (g.cap_margin - g.cap_low_margin) * frac)

    def set_path(self, path_xy):
        """Replace the path, same number of points (scenario 8 lane change). Speed profile,
        PID and rate-limit states are kept, so the speed command does not jump."""
        if len(path_xy) != len(self.xy):
            raise ValueError('set_path: point count changed')
        self.xy = list(path_xy)
        self.cum = [0.0]
        for i in range(1, len(self.xy)):
            (x0, y0), (x1, y1) = self.xy[i - 1], self.xy[i]
            self.cum.append(self.cum[-1] + math.hypot(x1 - x0, y1 - y0))

    def reset(self, v_meas):
        self.v_prof, self.a_prof = max(0.0, v_meas), 0.0
        self.i_err, self.prev_err = 0.0, 0.0
        # start from the steady throttle at this speed (matters only when starting while moving)
        self.thr, self.brk = (throttle_for(0.0, v_meas) if v_meas > 0.5 else 0.0), 0.0

    def step(self, x, y, yaw_deg, v, yaw_rate, v_ref, emergency=False):
        """Returns (throttle, brake, steer) for this tick. yaw_rate in rad/s, CARLA sign (clockwise +)."""
        g, dt = self.g, self.dt
        steer = self._steer(x, y, yaw_deg, v, yaw_rate)
        if emergency:
            self.reset(v)
            self.thr, self.brk = 0.0, 1.0
            self.last.update(v_prof=self.v_prof, a_prof=0.0, a_cmd=float('nan'), throttle=0.0, brake=1.0)
            return 0.0, 1.0, steer
        v_ref = max(0.0, v_ref)
        v_cap = v_ref                                   # requested bound, before the margin
        v_ref -= self._cap_margin(v_ref)
        remaining = self.cum[-1] - self.progress(x, y, yaw_deg) - g.end_margin
        v_end = math.sqrt(2.0 * g.end_decel * remaining) if remaining > 0.0 else 0.0
        if v_end < v_ref:
            v_ref = v_end if v_end > 0.3 else 0.0
        self._profile(v_ref, v)
        # slowing down: if the car loses speed faster than planned (downshifts), the profile follows
        slowing = v_ref < self.v_prof - 0.05
        if slowing and self.v_prof > v + g.decel_lead:
            self.v_prof = max(0.0, v + g.decel_lead)
            self.a_prof = min(self.a_prof, 0.0)
        err = self.v_prof - v
        a_cmd = self.a_prof + g.kp_a * err + self.i_err
        coast = coast_accel(v)
        if v_ref == 0.0 and self.v_prof == 0.0:
            # profile has stopped: coast (engine braking) while fast, finish with the brake, hold
            throttle = 0.0
            brake = g.hold_brake if v < g.brake_speed else 0.0
            self.i_err = 0.0
        else:
            throttle = throttle_for(a_cmd, v)
            brake = g.brake_min if (a_cmd < coast - g.brake_margin and v > g.brake_speed) else 0.0
            # anti-windup: no integration toward a side that cannot follow
            at_floor = throttle <= 0.0 and err < 0
            at_ceiling = err > 0 and (self._thr_limited or throttle >= 1.0)
            if not (at_floor or at_ceiling) and abs(self.a_prof) < g.i_cruise_a:
                self.i_err = max(-g.i_max_a, min(g.i_max_a, self.i_err + g.ki_a * err * dt))
        if brake > 0.0:
            throttle = 0.0
        thr_lim = max(self.thr - g.thr_rate_down * dt, min(throttle, self.thr + g.thr_rate * dt))
        if brake > 0.0:
            thr_lim = 0.0
        brk_lim = min(brake, self.brk + g.brk_rate * dt) if brake > 0.0 else 0.0
        if brake > 0.0 and self.brk == 0.0:
            brk_lim = min(brake, max(brk_lim, BRAKE_START))
        if 0.0 < v_cap <= g.cap_guard_max and v >= v_cap - g.cap_guard:
            # hard ceiling for crawl bounds (e.g. creep 1.0 m/s): never push past the requested bound
            self.i_err = min(self.i_err, 0.0)
            if g.cap_guard_taper > 0.0:
                span = max(1e-6, g.cap_guard - g.cap_guard_brake)
                scale = max(0.0, min(1.0, (v_cap - g.cap_guard_brake - v) / span))
                thr_lim = min(thr_lim, throttle * scale)
                if v >= v_cap - g.cap_guard_last and v > self._v_prev:
                    brk_lim = max(brk_lim, g.brake_min)
            else:
                thr_lim = 0.0
                if v >= v_cap - g.cap_guard_brake and v > self._v_prev:
                    brk_lim = max(brk_lim, g.brake_min)
        self._v_prev = v
        self._thr_limited = thr_lim < throttle - 1e-9
        self.thr, self.brk = thr_lim, brk_lim
        self.last.update(v_prof=self.v_prof, a_prof=self.a_prof, a_cmd=a_cmd, throttle=thr_lim,
                         brake=brk_lim, v_end_cap=v_end)
        return thr_lim, brk_lim, steer
