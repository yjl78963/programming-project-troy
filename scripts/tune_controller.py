#!/usr/bin/env python3
"""Offline check of pp_bridge/controller.py on a simple vehicle model (no CARLA, no ROS).

Model: kinematic bicycle, steering and drivetrain first-order lags, throttle/brake -> accel from
the measured CARLA map (pp_bridge/longitudinal_map.py, scripts/calib_longitudinal.py 11/05:
coasting -1.8..-4.7 m/s^2, brake nearly on/off). Below 3 m/s the coasting deceleration is scaled
down with speed. The model is only for picking gains and catching sign errors; final numbers come
from CARLA runs.

    python3 scripts/tune_controller.py              # all cases, summary table
    python3 scripts/tune_controller.py --plot out.png
    python3 scripts/tune_controller.py --scale 0.7  # drivetrain 30 % weaker (robustness)
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'pp_bridge'))
from pp_bridge.controller import Gains, OwnController  # noqa: E402
from pp_bridge.longitudinal_map import accel_brake, accel_throttle  # noqa: E402

DT = 0.05
L = 2.9
MAX_STEER = 70.0


class Car:
    def __init__(self, x, y, yaw_deg, v=0.0, scale=1.0):
        self.x, self.y, self.yaw, self.v = x, y, math.radians(yaw_deg), v
        self.delta, self.a = 0.0, 0.0
        self.scale = scale

    def step(self, thr, brk, steer):
        tgt = steer * math.radians(MAX_STEER)
        self.delta += (tgt - self.delta) * min(1.0, DT / 0.10)
        if brk > 0.0:
            a_cmd = accel_brake(brk, self.v)
        else:
            a_cmd = accel_throttle(thr, self.v)
            a0 = accel_throttle(0.0, self.v)
            a_cmd = a0 + self.scale * (a_cmd - a0)        # --scale: throttle effect stronger/weaker
        if self.v < 3.0 and a_cmd < 0:
            a_cmd *= max(0.2, self.v / 3.0) if brk == 0.0 else 1.0   # coasting fades at walking speed
        if self.v <= 0.05 and a_cmd < 0:
            a_cmd = 0.0
        self.a += (a_cmd - self.a) * min(1.0, DT / 0.20)
        prev = self.v
        self.v = max(0.0, self.v + self.a * DT)
        if self.v == 0.0:
            self.a = max(0.0, self.a)
        yaw_rate = self.v / L * math.tan(self.delta)
        self.yaw += yaw_rate * DT
        self.x += self.v * math.cos(self.yaw) * DT
        self.y += self.v * math.sin(self.yaw) * DT
        return (self.v - prev) / DT, yaw_rate


def path_straight(n=150):
    return [(2.0 * i, 0.0) for i in range(n)]


def path_curve(r=15.0):
    pts = [(2.0 * i, 0.0) for i in range(15)]                    # 28 m straight
    x0 = pts[-1][0]
    for k in range(1, 25):                                       # 90 deg right turn (+y = right)
        th = k * (math.pi / 2) / 24
        pts.append((x0 + r * math.sin(th), r * (1 - math.cos(th))))
    xe, ye = pts[-1]
    pts += [(xe, ye + 2.0 * i) for i in range(1, 25)]
    return pts


def run(case, gains, scale):
    if case == 'start_stop':       # 0 -> 8.33 m/s, MRM stop (target 0) at t = 10 s
        path, car = path_straight(), Car(0, 0, 0, 0, scale)
        ref = lambda t: 8.33 if t < 10 else 0.0  # noqa: E731
        T, em = 16.0, None
    elif case == 'emergency':      # cruising, emergency at t = 6 s
        path, car = path_straight(), Car(0, 0, 0, 8.33, scale)
        ref = lambda t: 8.33  # noqa: E731
        T, em = 9.0, 6.0
    elif case == 'offset':         # 0.5 m left of the lane, 3 deg off, cruising
        path, car = path_straight(), Car(0, -0.5, -3.0, 8.33, scale)
        ref = lambda t: 8.33  # noqa: E731
        T, em = 10.0, None
    elif case == 'creep':          # occlusion creep: slow down from 5 m/s, hold the 1.0 m/s bound
        path, car = path_straight(), Car(0, 0, 0, 5.0, scale)
        ref = lambda t: 5.0 if t < 2 else (1.0 if t < 20 else 0.0)  # noqa: E731
        T, em = 24.0, None
    elif case == 'curve':          # 90 deg turn, r = 15 m at 5 m/s
        path, car = path_curve(), Car(0, 0, 0, 5.0, scale)
        ref = lambda t: 5.0  # noqa: E731
        T, em = 18.0, None
    else:
        raise ValueError(case)
    c = OwnController(path, DT, L, MAX_STEER, gains)
    c.reset(car.v)
    log = []
    t = 0.0
    while t < T:
        emergency = em is not None and t >= em
        thr, brk, st = c.step(car.x, car.y, math.degrees(car.yaw), car.v,
                              getattr(car, 'yr', 0.0), ref(t), emergency)
        acc, car.yr = car.step(thr, brk, st)
        log.append(dict(t=t, v=car.v, a=acc, e=c.last['cross_track'], ref=ref(t),
                        vp=c.last['v_prof'], thr=thr, brk=brk, st=st, x=car.x, y=car.y))
        t += DT
    return log


def metrics(log):
    jerk = [abs(log[i]['a'] - log[i - 1]['a']) / DT for i in range(2, len(log))]
    steady = [r for r in log if r['t'] > 3.0]
    return dict(
        max_e=max(abs(r['e']) for r in log),
        rms_e=math.sqrt(sum(r['e'] ** 2 for r in steady) / max(1, len(steady))),
        max_acc=max(r['a'] for r in log), max_dec=-min(r['a'] for r in log),
        max_jerk=max(jerk) if jerk else 0.0,
        overshoot=max(0.0, max(r['v'] - r['ref'] for r in log if r['ref'] > 0 and r['t'] > 3.0)
                      if any(r['ref'] > 0 and r['t'] > 3.0 for r in log) else 0.0),
        final_v=log[-1]['v'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scale', type=float, default=1.0, help='drivetrain strength factor')
    ap.add_argument('--plot', default='')
    args = ap.parse_args()
    g = Gains()
    cases = ('start_stop', 'emergency', 'offset', 'curve', 'creep')
    logs = {}
    print(f'{"case":11s} {"max|e|":>7s} {"rms e":>6s} {"acc":>5s} {"dec":>5s} {"jerk":>6s} {"over":>5s} {"v_end":>5s}')
    for cs in cases:
        logs[cs] = run(cs, g, args.scale)
        m = metrics(logs[cs])
        print(f'{cs:11s} {m["max_e"]:7.2f} {m["rms_e"]:6.3f} {m["max_acc"]:5.2f} {m["max_dec"]:5.2f} '
              f'{m["max_jerk"]:6.1f} {m["overshoot"]:5.2f} {m["final_v"]:5.2f}')
    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 2, figsize=(11, 10))
        for a, cs in zip(ax.flat, cases):
            lg = logs[cs]
            ts = [r['t'] for r in lg]
            a.plot(ts, [r['v'] for r in lg], label='v')
            a.plot(ts, [r['vp'] for r in lg], '--', label='profile')
            a.plot(ts, [r['ref'] for r in lg], ':', label='target')
            a2 = a.twinx()
            a2.plot(ts, [r['e'] for r in lg], color='tab:red', alpha=0.6, label='cross-track')
            a.set_title(cs)
            a.set_xlabel('s')
            a.set_ylabel('m/s')
            a2.set_ylabel('m')
            a.legend(loc='upper right', fontsize=8)
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print('plot:', args.plot)


if __name__ == '__main__':
    main()
