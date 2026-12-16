#!/usr/bin/env python3
"""Checks for pp_integration/rule_stop_core.py (scenarios 5, 6). No ROS, no CARLA.

A point-mass car follows the cap with |a| <= 3 m/s^2 at 20 Hz (the controller's d_max).
    python3 scripts/check_rule_stop_core.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'pp_integration'))
from pp_integration.rule_stop_core import RuleStopCore, SignLimit, lane_change_start  # noqa: E402

DT = 0.05


def drive(core, v0=8.33, s0=0.0, ticks=1200, limit=8.33, occl=None, bus=True):
    s, v, t, log = s0, v0, 0.0, []
    for _ in range(ticks):
        if occl:
            core.observe_occlusions(s, occl, bus)
        cap, reason, events = core.update(t, s, v)
        target = min(limit, cap if cap is not None else limit)
        a = max(-3.0, min(1.5, (target-v)/DT))
        v = max(0.0, v+a*DT)
        s += v*DT
        t += DT
        log.append((t, s, v, cap, reason, events))
    return log


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + (f'  ({detail})' if detail else ''))
    return ok


def main():
    ok = True
    # 5: crosswalk stop line at s=80 (front bumper); must stop within 0.0..2.0 m before it
    core = RuleStopCore()
    core.add_static('CROSSWALK', 80.0, 2.0)
    log = drive(core)
    holds = [r for r in log if r[4] and 'HOLD' in r[4]]
    stop_front = holds[0][1]+2.4 if holds else None
    ok &= check('crosswalk: stops', bool(holds))
    ok &= check('crosswalk: stop position 0..2 m before line',
                stop_front is not None and 78.0 <= stop_front <= 80.0, f'front at {stop_front}')
    hold_time = len(holds)*DT
    ok &= check('crosswalk: hold about 2 s', 1.9 <= hold_time <= 2.2, f'{hold_time:.2f} s')
    ok &= check('crosswalk: goes on and passes the line', log[-1][1]+2.4 > 85.0, f's={log[-1][1]:.1f}')
    peak = max(abs(b[2]-a[2])/DT for a, b in zip(log, log[1:]) if a[1] < 78)
    ok &= check('crosswalk: decel within the 3 m/s^2 car limit', peak <= 3.0+1e-6, f'{peak:.2f}')
    first_cap = next(r for r in log if r[3] is not None and r[3] < 8.33)
    ok &= check('crosswalk: braking starts 20-30 m before the line',
                20.0 <= 80.0-(first_cap[1]+2.4) <= 30.0, f'{80.0-(first_cap[1]+2.4):.1f} m')

    # overrun: car already past the line -> MISSED, no cap
    core = RuleStopCore()
    core.add_static('CROSSWALK', 10.0, 2.0)
    cap, reason, events = core.update(0.0, 10.0, 8.0)
    ok &= check('crosswalk: overrun is MISSED, no cap', cap is None and events and events[0][3] == 'MISSED')

    # 6: bus seen by the camera, LiDAR candidate (fixed 6 m extent) in the next lane at s=60, gap 2.8 m
    core = RuleStopCore()
    log = drive(core, occl=[(7, 60.0, 66.0, 2.8)])
    holds = [r for r in log if r[4] and 'SCHOOL_BUS_HOLD' in r[4]]
    passes = [r for r in log if r[4] and 'SCHOOL_BUS_PASS' in r[4]]
    ok &= check('bus: stops before the bus rear', bool(holds) and holds[0][1]+2.4 <= 60.0,
                f'front at {holds[0][1]+2.4:.1f}' if holds else '')
    ok &= check('bus: hold about 3 s', 2.9 <= len(holds)*DT <= 3.2, f'{len(holds)*DT:.2f} s')
    vmax = max(r[2] for r in passes) if passes else None
    ok &= check('bus: passes at <= 10 km/h', passes and vmax <= 2.78+0.08, f'{vmax}')
    ok &= check('bus: slow cap ends after the rear bumper passes bus rear+12+2',
                passes and passes[-1][1]-2.4 <= 74.0 + 0.5, f'{passes[-1][1]-2.4:.1f}' if passes else '')
    # camera saw no bus, or the obstacle is in the ego lane (gap 0) -> no stop
    core = RuleStopCore()
    core.observe_occlusions(0.0, [(1, 60.0, 66.0, 2.8)], False)
    core.observe_occlusions(0.0, [(2, 60.0, 66.0, 0.0)], True)
    ok &= check('bus: no camera bus / own-lane obstacle -> no stop', not core.stops)
    # only the nearest candidate, once
    core = RuleStopCore()
    core.observe_occlusions(20.0, [(1, 70.0, 76.0, 2.8), (2, 60.0, 66.0, 2.8)], True)
    core.observe_occlusions(21.0, [(1, 70.0, 76.0, 2.8), (2, 60.0, 66.0, 2.8)], True)
    ok &= check('bus: nearest candidate only, one bus at a time',
                [s.key for s in core.stops] == [('SCHOOL_BUS', 2)], str([s.key for s in core.stops]))
    # 8: lane blocked at s=80 (gap 0); side vehicle (gap 0.5) ignored
    occl = [(3, 80.0, 86.0, 0.0), (4, 60.0, 66.0, 0.5)]
    s0, oid = lane_change_start(0.0, occl)
    ok &= check('lane change: too far at 77.6 m -> wait', s0 is None and oid == 'BLOCKED_TOO_FAR')
    s0, oid = lane_change_start(30.0, occl)
    ok &= check('lane change: start s0 = 80-3-2.4-30 = 44.6', s0 is not None and abs(s0-44.6) < 1e-6 and oid == 3, f'{s0}')
    s0, oid = lane_change_start(45.0, occl)
    ok &= check('lane change: too close -> no shift (risk stops instead)', s0 is None and oid == 'BLOCKED_TOO_CLOSE')
    # 3: sign seen at 13.89 m/s (50 km/h) -> cap ramps to 8.33 at 1.5 m/s^2, ends after the zone
    sign = SignLimit()
    ok &= check('sign: nothing before the sign', sign.update(0, 0, 13.89, False, False, False)[0] is None)
    cap0 = sign.update(1.0, 10, 13.89, True, False, True)
    cap2 = sign.update(3.0, 38, 11.0, False, False, True)
    capz = sign.update(9.0, 80, 8.3, False, True, False)
    ok &= check('sign: ramps down 1.5 m/s^2, map agrees', abs(cap0[0]-13.89) < 1e-6 and abs(cap2[0]-10.89) < 1e-6
                and cap2[2] is True, f'{cap0[0]:.2f} -> {cap2[0]:.2f}')
    ok &= check('sign: holds 30 km/h in the zone', abs(capz[0]-8.33) < 1e-6)
    end = sign.update(15.0, 140, 8.3, False, False, False)
    ok &= check('sign: released after leaving the zone', end[0] is None and end[1] == 'RULE_SIGN30_END')
    # 8: in-lane obstacle from LiDAR points (van rear face at s=68 in the ego lane, ground points)
    try:
        import numpy as np
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'pp_planning'))
        from pp_planning.lidar_occluder_core import project_points
        from pp_integration.lane_obstacle_core import LaneObstacle
        route = [(2.0*i, 0.0) for i in range(60)]

        def cloud(ego_x, lat):
            face = [(x, y, z) for x in (68.0, 68.2, 68.4) for y in np.arange(lat-1, lat+1, 0.2)
                    for z in np.arange(0.1, 2.5, 0.3)]
            ground = [(x, y, 0.0) for x in range(5, 50) for y in (-1, 0, 1)]
            return np.array(face+ground)-np.array((ego_x, 0.0, 2.0))
        lo = LaneObstacle()
        res = [lo.update(cloud(25+0.4*k, 0.0), (25+0.4*k, 0, 0), (0, 0, 0, 1), 25+0.4*k, route, project_points)
               for k in range(4)]
        ok &= check('lane obstacle: van in the lane at s 68, stationary after 4 frames',
                    res[0] is not None and not res[0][1] and res[-1][1] and res[-1][3] and abs(res[-1][0]-68.0) < 0.01, str(res[-1]))
        lo.reset()
        side = [lo.update(cloud(25, 2.3), (25, 0, 0), (0, 0, 0, 1), 25, route, project_points) for _ in range(4)]
        ok &= check('lane obstacle: vehicle beside the lane (inner edge 1.3 m) ignored, ground ignored',
                    side[-1] is None, str(side[-1]))
        # person (0.4 m wide) in the lane: stop cap only, not a vehicle -> no lane change
        lo.reset()
        person = lambda ex: np.array([(60.0, y, z) for y in (-0.2, 0.0, 0.2) for z in np.arange(0.1, 1.3, 0.2)]) \
            - np.array((ex, 0.0, 2.0))
        r = [lo.update(person(30), (30, 0, 0), (0, 0, 0, 1), 30, route, project_points) for _ in range(4)]
        ok &= check('lane obstacle: child in the lane -> obstacle, not a vehicle', r[-1] is not None and not r[-1][3], str(r[-1]))
        # bus vs van height: side face of a 3.3 m bus / 2.56 m van at lateral 2.0..2.5, s 60..72
        def side(top):
            return np.array([(x, 2.2, z) for x in np.arange(60, 72, 0.3) for z in np.arange(0.3, top, 0.25)]) \
                - np.array((30.0, 0.0, 2.0))
        lo.reset(); lo.update(side(3.3), (30, 0, 0), (0, 0, 0, 1), 30, route, project_points)
        nb = lo.tall_in(60, 72, 1.8, 3.0)
        lo.reset(); lo.update(side(2.56), (30, 0, 0), (0, 0, 0, 1), 30, route, project_points)
        nv = lo.tall_in(60, 72, 1.8, 3.0)
        ok &= check('bus check: 3.3 m side has long tall edge, 2.56 m van none', nb[0] >= 5 and nb[1] >= 1.5 and nv[0] == 0,
                    f'bus {nb}, van {nv}')
        # rear face only (ego straight behind, 12/14 S6 run): wide above 2.9 m
        rear = np.array([(60.0, y, z) for y in np.arange(2.2, 4.6, 0.2) for z in np.arange(0.3, 3.3, 0.25)]) \
            - np.array((30.0, 0.0, 2.0))
        lo.reset(); lo.update(rear, (30, 0, 0), (0, 0, 0, 1), 30, route, project_points)
        nr = lo.tall_in(60, 72, 2.0, 5.2)
        ok &= check('bus check: rear face of a bus is wide above 2.9 m', nr[0] >= 5 and nr[2] >= 1.0, str(nr))
    except ImportError as error:
        print(f'SKIP lane obstacle ({error})')
    print('ALL PASS' if ok else 'SOME FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
