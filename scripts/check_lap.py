#!/usr/bin/env python3
"""Check a lap scenario route before driving it (Kim Jaewon 12/14).

Builds the scenario route exactly as the bridge does (pp_bridge Route with route.turns) and
prints where it comes back to its own start, whether it overlaps itself (the risk projector
rejects an ego position that projects equally onto two route parts: AMBIGUOUS_ROUTE_PROJECTION),
the left lane over the lane-change stretch, and the lanes beside each event.

    python3 scripts/check_lap.py scenarios/lap_town10.yaml
CARLA must be running (loads the scenario town if needed). Exit 1 if the route overlaps itself.
"""
import math
import os
import sys

import carla
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'pp_bridge'))
from pp_bridge.route import Route  # noqa: E402


def main():
    scn = yaml.safe_load(open(sys.argv[1]))
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    if world.get_map().name.split('/')[-1] != scn['town']:
        world = client.load_world(scn['town'])
    cmap = world.get_map()
    rc = scn['route']
    start = cmap.get_spawn_points()[rc['start_spawn_index']].location
    # build longer than asked to see where the loop closes
    probe = Route(carla, cmap, start, float(rc['length'])+120.0, rc.get('step', 2.0),
                  lane_shift=int(rc.get('lane_shift', 0)), turns=rc.get('turns'))
    x0, y0 = probe.xy[0]
    close = [(c, math.hypot(x-x0, y-y0)) for (x, y), c in zip(probe.xy, probe.cum) if c > 100.0]
    s_close, d_close = min(close, key=lambda t: t[1])
    print(f'turns used {probe.turns_used}')
    print(f'nearest return to the start: s={s_close:.1f} m, {d_close:.2f} m away')
    route = Route(carla, cmap, start, float(rc['length']), rc.get('step', 2.0),
                  lane_shift=int(rc.get('lane_shift', 0)), turns=rc.get('turns'))
    # self overlap: any point after s 100 within 1.0 m of a point before s 100
    early = [p for p, c in zip(route.xy, route.cum) if c < 100.0]
    late = [(p, c) for p, c in zip(route.xy, route.cum) if c > 100.0]
    worst = min((math.hypot(p[0]-q[0], p[1]-q[1]), c) for p, c in late for q in early)
    print(f'route {route.length:.1f} m; closest approach of the later route to its first 100 m: '
          f'{worst[0]:.2f} m at s={worst[1]:.1f}')
    ok = worst[0] > 1.0
    lc = scn.get('lane_change') or {}
    for ev in scn.get('events', []):
        oc = ev.get('occluder') or {}
        s = oc.get('s', oc.get('front_s'))
        w = route.waypoint_at(s)
        left, right = w.get_left_lane(), w.get_right_lane()
        same = lambda n: n is not None and n.lane_type == carla.LaneType.Driving and (n.lane_id > 0) == (w.lane_id > 0)
        print(f'{ev.get("name")}: s={s} road {w.road_id} lane {w.lane_id} width {w.lane_width:.2f} '
              f'junction={w.is_junction} left_same={same(left)} right_same={same(right)}')
    if lc.get('enabled'):
        bad = [s for s in range(0, 100, 2) if not (lambda w: w.get_left_lane() is not None and
               w.get_left_lane().lane_type == carla.LaneType.Driving and
               (w.get_left_lane().lane_id > 0) == (w.lane_id > 0))(route.waypoint_at(s))]
        print(f'left lane missing at s {bad[:10]}' if bad else 'left lane present over s 0-100')
    print('LAP_OK' if ok else 'LAP_OVERLAPS_ITSELF')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
