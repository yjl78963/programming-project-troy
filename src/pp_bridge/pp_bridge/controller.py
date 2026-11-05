"""Own vehicle controller (replaces the CARLA LocalPlanner when `controller: own`).

Lateral:      Stanley at the front axle, with a steering-rate limit.
Longitudinal: jerk- and acceleration-limited speed profile toward the Supervisor target,
              then PID on (profile speed - measured speed) + feed-forward of the profile accel,
              mapped to throttle / brake.
Emergency:    full brake, profile reset to the measured speed (same as the LocalPlanner path).

Pure Python on plain floats (CARLA world frame: x forward-east, y right/south, yaw deg clockwise
seen from above), so it can be tuned offline (scripts/tune_controller.py) and used in the bridge.
All gains are parameters (bridge.yaml `own.*`).
"""
import math
from dataclasses import dataclass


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
    # PID on speed
    kp: float = 0.40
    ki: float = 0.10
    kd: float = 0.0
    kff_thr: float = 0.25         # throttle per m/s^2 of positive profile accel (~1/3.5 for the MKZ)
    kff_brk: float = 0.12         # brake per m/s^2 of profile decel (~1/8)
    kff_drag: float = 0.015       # throttle per m/s of speed (rolling + drag at cruise)
    i_max: float = 0.3            # integral clamp (throttle units)
    brake_gain: float = 1.0       # brake per unit of negative command
    max_brake: float = 0.6        # brake limit outside emergencies
    hold_brake: float = 0.3       # brake while standing with target 0
    coast_band: float = 0.03      # |u| below this -> neither throttle nor brake
    # actuator rate limits (outside emergencies). 11/05 CARLA run: full throttle at the start
    # (+5.4 m/s^2 at 4.2 s) and a 0.6 brake step at the end of a stop (-6.3 m/s^2, 47 m/s^3)
    thr_rate: float = 0.8         # throttle increase per second (release is free)
    brk_rate: float = 1.0         # brake increase per second (release is free)
    prof_lead: float = 1.0        # m/s, profile may lead the measured speed by at most this
    roll_brake: float = 0.36      # brake cap while still rolling after the profile reached 0 (~d_max)
    stand_speed: float = 0.3      # m/s, below this the vehicle counts as standing (hold_brake)
    decel_lead: float = 0.2       # m/s, while slowing down the profile stays at most this above v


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
        self.i_err = 0.0
        self.prev_err = 0.0
        self.steer = 0.0
        self.thr, self.brk = 0.0, 0.0     # last applied commands (rate limits)
        self._thr_limited = self._brk_limited = False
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

    def reset(self, v_meas):
        self.v_prof, self.a_prof = max(0.0, v_meas), 0.0
        self.i_err, self.prev_err = 0.0, 0.0

    def step(self, x, y, yaw_deg, v, yaw_rate, v_ref, emergency=False):
        """Returns (throttle, brake, steer) for this tick. yaw_rate in rad/s, CARLA sign (clockwise +)."""
        g = self.g
        steer = self._steer(x, y, yaw_deg, v, yaw_rate)
        if emergency:
            self.reset(v)
            self.thr, self.brk = 0.0, 1.0
            self.last.update(v_prof=self.v_prof, a_prof=0.0, u=-1.0)
            return 0.0, 1.0, steer
        v_ref = max(0.0, v_ref)
        self._profile(v_ref, v)
        # slowing down (target below the profile): never accelerate again. If the car loses speed
        # faster than planned (CARLA downshifts gave -6 m/s^2 with no brake, 11/05), the profile
        # follows it down instead of asking for throttle.
        slowing = v_ref < self.v_prof - 0.05
        if slowing and self.v_prof > v + g.decel_lead:
            self.v_prof = max(0.0, v + g.decel_lead)
            self.a_prof = min(self.a_prof, 0.0)
        err = self.v_prof - v
        # anti-windup: no integration toward a side whose actuator was limited last tick
        limited_up = err > 0 and self.thr > 0 and self._thr_limited
        limited_dn = err < 0 and self.brk > 0 and self._brk_limited
        if not (limited_up or limited_dn):
            self.i_err = max(-g.i_max, min(g.i_max, self.i_err + g.ki * err * self.dt))
        d = (err - self.prev_err) / self.dt
        self.prev_err = err
        ff = g.kff_thr * self.a_prof if self.a_prof > 0 else g.kff_brk * self.a_prof
        if self.v_prof > 0.5:
            ff += g.kff_drag * self.v_prof
        u = ff + g.kp * err + self.i_err + g.kd * d
        if v_ref == 0.0 and self.v_prof == 0.0:
            # profile has stopped: brake to a stand and hold (more brake while still rolling)
            # rolling: no harder than about d_max (rate limit below makes it a ramp); standing: hold
            cap = g.hold_brake if v < g.stand_speed else max(g.hold_brake, g.roll_brake)
            throttle, brake = 0.0, max(g.hold_brake, min(cap, -u * g.brake_gain))
            self.i_err = 0.0
        elif u > g.coast_band and slowing:
            throttle, brake = 0.0, 0.0
            self.i_err = min(self.i_err, 0.0)
        elif u > g.coast_band:
            throttle, brake = min(1.0, u), 0.0
        elif u < -g.coast_band:
            throttle, brake = 0.0, min(g.max_brake, -u * g.brake_gain)
        else:
            throttle, brake = 0.0, 0.0
        thr_lim = min(throttle, self.thr + g.thr_rate * self.dt)
        brk_lim = min(brake, self.brk + g.brk_rate * self.dt)
        self._thr_limited = thr_lim < throttle - 1e-9 or thr_lim >= 1.0
        self._brk_limited = brk_lim < brake - 1e-9 or brk_lim >= g.max_brake
        self.thr, self.brk = thr_lim, brk_lim
        self.last.update(v_prof=self.v_prof, a_prof=self.a_prof, u=u, throttle=thr_lim, brake=brk_lim)
        return thr_lim, brk_lim, steer
