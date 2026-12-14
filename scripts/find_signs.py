#!/usr/bin/env python3
"""Find routes that pass a "speed limit 30" sign and write the scenario-3 file (Kim Jaewon 12/14).

Scenario 3: the ego drives at 50 km/h on a general road, passes a speed-limit-30 sign that marks
the start of a school zone, and has to be at 30 km/h from there (camera sign + map zone, see
pp_integration/rule_stop_core.SignLimit). The sign's trigger volume is projected onto every
spawn point's route (pp_bridge.route.Route, same as the bridge); a route qualifies when the
trigger lies on the ego lane (same road and lane id) between --min-s and --max-s.

    python3 scripts/find_signs.py --towns Town01 Town10HD_Opt Town02 \
        --write scenarios/s3_sign_school_entry.yaml
CARLA must be running.
"""
import argparse
import math
import os
import sys

import carla

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'pp_bridge'))
from pp_bridge.route import Route  # noqa: E402


def sign_on_route(route, cmap, sign):
    tf = sign.get_transform()
    trig = tf.transform(sign.trigger_volume.location)
    wp = cmap.get_waypoint(trig, project_to_road=True, lane_type=carla.LaneType.Driving)
    if wp is None:
        return None
    x, y = wp.transform.location.x, wp.transform.location.y
    s = min((math.hypot(x-px, y-py), c) for (px, py), c in zip(route.xy, route.cum))[1]
    rwp = route.waypoint_at(s)
    if (rwp.road_id, rwp.lane_id) != (wp.road_id, wp.lane_id):
        return None
    if rwp.transform.location.distance(wp.transform.location) > 2.0:
        return None
    return s


def write(path, town, spawn, s_sign, length):
    zone_end = s_sign+70.0
    text = f"""# S3 (11/16 plan numbering): school-zone entry marked by a speed-limit-30 sign (Kim Jaewon 12/14).
# General road 50 km/h, the sign at s={s_sign:.1f} m starts a 70 m school zone (30 km/h), general again
# after it. The camera rule detector (rule_v1: speed_limit_30) caps the speed when it reads the sign
# (rule_risk.py SignLimit), the map zone does the same through zone_manager: either one alone slows
# the car; the log says whether they agree. No occluder, no pedestrian.
# Written by scripts/find_signs.py ({town}, spawn {spawn}). Run with lane_width 4.0 on Town01/02.
id: S3SIGN
variant: sign30
road_env: {'R2' if town in ('Town01', 'Town02') else 'R3'}
town: {town}
seed: 1
settle_ticks: 20
max_ticks: 2400

weather:                  # Town01 default is rain 40 / wetness 80: read the sign in clear daylight
  label: clear
  preset: ClearNoon

route:
  start_spawn_index: {spawn}
  length: {length:.1f}
  step: 2.0

zones:
  - {{type: GENERAL,     s_start: 0.0,   s_end: {s_sign:.1f}, speed_limit: 13.89}}
  - {{type: SCHOOL_ZONE, s_start: {s_sign:.1f}, s_end: {zone_end:.1f}, speed_limit: 8.33}}
  - {{type: GENERAL,     s_start: {zone_end:.1f}, s_end: {length:.1f}, speed_limit: 13.89}}
"""
    with open(path, 'w') as f:
        f.write(text)
    print(f'WROTE {path} ({town} spawn {spawn}, sign s {s_sign:.1f}, route {length:.0f} m)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--towns', nargs='+', default=['Town01', 'Town10HD_Opt', 'Town02'])
    ap.add_argument('--min-s', type=float, default=90.0, help='room to reach 50 km/h first')
    ap.add_argument('--max-s', type=float, default=170.0)
    ap.add_argument('--write')
    a = ap.parse_args()
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(180.0)
    for town in a.towns:
        world = client.load_world(town)
        cmap = world.get_map()
        signs = list(world.get_actors().filter('traffic.speed_limit.30'))
        print(f'{town}: {len(signs)} speed-limit-30 signs', flush=True)
        found = []
        for i, sp in enumerate(cmap.get_spawn_points()):
            try:
                route = Route(carla, cmap, sp.location, a.max_s+100.0)
            except RuntimeError:
                continue
            if route.length < a.max_s+90.0:
                continue
            for sign in signs:
                s = sign_on_route(route, cmap, sign)
                if s is not None and a.min_s <= s <= a.max_s:
                    found.append((i, s, sign.id))
                    print(f'  spawn {i:3d}: sign {sign.id} at s {s:.1f}')
        print(f'{town}: SIGN_ROUTES {len(found)}', flush=True)
        if found and a.write:
            i, s, _ = min(found, key=lambda f: abs(f[1]-120.0))
            write(a.write, town, i, s, s+100.0)
            return


if __name__ == '__main__':
    main()
