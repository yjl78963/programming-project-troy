#!/usr/bin/env python3
"""Find crosswalks on a scenario route from the CARLA map (scenario 5, Kim Jaewon 12/14).

Builds the route exactly like the bridge (pp_bridge.route.Route), reads map.get_crosswalks()
and the traffic lights' stop waypoints, and prints, for each crosswalk the route crosses:
route s of its near edge, the stop line s (near edge - stop_gap), whether a traffic light
controls it, and a ready-to-paste `rule_stops:` entry for the scenario yaml.

    python3 scripts/find_crosswalks.py --scenario scenarios/s5_crosswalk_stop.yaml
    python3 scripts/find_crosswalks.py --town Town10HD_Opt --scan 150     # all spawn points:
        # routes of 150 m with an unsignalled crosswalk 40..130 m ahead (candidates for S5)
CARLA must be running; --town / the scenario town is loaded if it is not the current map.
"""
import argparse
import math
import os
import sys

import carla
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'pp_bridge'))
from pp_bridge.route import Route  # noqa: E402


def project(route, x, y):
    best = (float('inf'), 0.0, 0.0)
    for i in range(len(route.xy)-1):
        (x0, y0), (x1, y1) = route.xy[i], route.xy[i+1]
        dx, dy = x1-x0, y1-y0
        seg2 = dx*dx+dy*dy
        if seg2 == 0:
            continue
        t = max(0.0, min(1.0, ((x-x0)*dx+(y-y0)*dy)/seg2))
        px, py = x0+t*dx, y0+t*dy
        d2 = (x-px)**2+(y-py)**2
        if d2 < best[0]:
            seg = math.sqrt(seg2)
            # CARLA is left-handed (y down on the map): + = right of the driving direction
            lateral = ((x-x0)*dy-(y-y0)*dx)/seg*-1.0
            best = (d2, route.cum[i]+t*seg, -lateral)
    return best[1], best[2], math.sqrt(best[0])


def polygons(cmap):
    pts = cmap.get_crosswalks()
    out, cur = [], []
    for p in pts:
        cur.append((p.x, p.y))
        if len(cur) > 1 and math.dist(cur[0], cur[-1]) < 1e-3:
            out.append(cur[:-1])
            cur = []
    if len(cur) > 2:
        out.append(cur)
    return out


def light_stops(world):
    stops = []
    for tl in world.get_actors().filter('traffic.traffic_light'):
        try:
            wps = tl.get_stop_waypoints()
        except RuntimeError:
            wps = []
        for wp in wps:
            loc = wp.transform.location
            stops.append((tl.id, loc.x, loc.y, wp.road_id, wp.lane_id))
    return stops


def crossings(route, polys, stops, stop_gap=1.0, half_lane=1.75):
    rows = []
    for k, poly in enumerate(polys):
        proj = [project(route, x, y) for x, y in poly]
        lats = [p[1] for p in proj]
        ss = [p[0] for p in proj]
        # the crosswalk must reach the ego lane centre line (both sides or inside the lane)
        if not (min(lats) <= half_lane and max(lats) >= -half_lane):
            continue
        if min(p[2] for p in proj) > 12.0:
            continue
        near, far = min(ss), max(ss)
        if near <= 0 or near >= route.length-2:
            continue
        signal = None
        for tl_id, x, y, *_ in stops:
            s, lat, dist = project(route, x, y)
            if abs(lat) <= half_lane+0.5 and near-20.0 <= s <= near+1.0:
                signal = tl_id
                break
        rows.append(dict(index=k, near=round(near, 1), far=round(far, 1),
                         stop_s=round(near-stop_gap, 1), signal=signal))
    return rows


def write_s5(path, town, length, spawn, r):
    # zone from near the start: with a short zone the ego entered it from a 50 km/h road and the
    # zone limit came in late (12/14 run: one tick at 30.2 km/h at the zone entry, s 62.4)
    zone_start = min(10.0, max(5.0, r['stop_s']-45.0))
    zone_end = min(length-5.0, r['far']+30.0)
    text = f"""# S5: unsignalled crosswalk inside a school zone (Road Traffic Act art. 27 (7)): stop before the
# stop line whether or not anyone is crossing, then go on. No pedestrian, no occluder.
# Written by scripts/find_crosswalks.py --scan {length:g} (first unsignalled crosswalk found on {town}).
# Crosswalk s {r['near']}..{r['far']} m, stop line {r['stop_s']} m (1 m before it).
# Run with pp_bringup demo.launch.py (rule_stops:=true). rule_stops:=false = no rule (comparison).
id: S5CW
variant: crosswalk           # S5 in the 11/16 plan; S5 in the final matrix is the weather set
road_env: CW
town: {town}
seed: 1
settle_ticks: 20
max_ticks: 1200

route:
  start_spawn_index: {spawn}
  length: {length:g}
  step: 2.0

zones:
  - {{type: SCHOOL_ZONE, s_start: {zone_start:.1f}, s_end: {zone_end:.1f}, speed_limit: 8.33}}

rule_stops:
  - {{kind: CROSSWALK, s: {r['stop_s']}, dwell: 2.0}}
"""
    with open(path, 'w') as f:
        f.write(text)
    print(f'WROTE {path} (spawn {spawn}, stop_s {r["stop_s"]})')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario')
    ap.add_argument('--town')
    ap.add_argument('--scan', type=float, default=0.0, help='route length for --scan of all spawns')
    ap.add_argument('--stop-gap', type=float, default=1.0, help='stop line distance before the crosswalk')
    ap.add_argument('--write', help='with --scan: write an S5 scenario yaml for the first candidate')
    args = ap.parse_args()
    scn = yaml.safe_load(open(args.scenario)) if args.scenario else {}
    town = args.town or scn.get('town')
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(120.0)
    world = client.get_world()
    if town and not world.get_map().name.endswith(town):
        world = client.load_world(town)
    cmap = world.get_map()
    polys, stops = polygons(cmap), light_stops(world)
    print(f'map {cmap.name}: {len(polys)} crosswalks, {len(stops)} traffic-light stop lines')
    spawns = cmap.get_spawn_points()
    if args.scan:
        found = []
        for i, sp in enumerate(spawns):
            try:
                route = Route(carla, cmap, sp.location, args.scan)
            except RuntimeError:
                continue
            if route.length < args.scan-5:
                continue
            for r in crossings(route, polys, stops, args.stop_gap):
                if r['signal'] is None and 60.0 <= r['near'] <= args.scan-25:
                    print(f'spawn {i:3d}: unsignalled crosswalk {r["index"]} at s {r["near"]}..{r["far"]}'
                          f' -> stop_s {r["stop_s"]}')
                    found.append((i, r))
        print(f'SCAN_FOUND {len(found)}')
        if args.write and found:
            write_s5(args.write, cmap.name.split('/')[-1], args.scan, *found[0])
        return
    rc = scn['route']
    route = Route(carla, cmap, spawns[rc['start_spawn_index']].location, rc['length'],
                  rc.get('step', 2.0), lane_shift=int(rc.get('lane_shift', 0)))
    rows = crossings(route, polys, stops, args.stop_gap)
    if not rows:
        print('NO_CROSSWALK_ON_ROUTE')
    for r in rows:
        print(f'crosswalk {r["index"]}: s {r["near"]}..{r["far"]}, stop_s {r["stop_s"]}, '
              f'traffic light {r["signal"] if r["signal"] is not None else "none"}')
    unsignalled = [r for r in rows if r['signal'] is None]
    if unsignalled:
        print('rule_stops:')
        for r in unsignalled:
            print(f'  - {{kind: CROSSWALK, s: {r["stop_s"]}, dwell: 2.0}}   # crosswalk {r["near"]}..{r["far"]}')


if __name__ == '__main__':
    main()
