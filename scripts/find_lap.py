#!/usr/bin/env python3
"""Plan the one-lap demo route on one map (Kim Jaewon 12/14).

Tries turn sequences (route.turns) from a spawn point and prints, per candidate: length, branch
points, straight sections (no junction, heading change < 10 deg) with the lanes next to them,
crosswalks (signalled or not) and speed-limit-30 signs on the route, and how close the end comes
back to the start. The chosen candidate's numbers go into scenarios/lap_town10.yaml.

    python3 scripts/find_lap.py --town Town10HD_Opt --spawn 10 --length 700 --depth 4 --top 8
CARLA must be running.
"""
import argparse
import itertools
import json
import math
import os
import sys

import carla

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'pp_bridge'))
sys.path.insert(0, HERE)
from pp_bridge.route import Route  # noqa: E402
from find_crosswalks import crossings, light_stops, polygons  # noqa: E402


def sections(route, min_len=40.0):
    out, start, yaw0 = [], None, None
    for w, c in zip(route.wps, route.cum):
        yaw = w.transform.rotation.yaw
        straight = not w.is_junction and (yaw0 is None or abs((yaw-yaw0+180) % 360-180) < 10)
        if straight and start is None:
            start, yaw0 = c, yaw
        elif not straight and start is not None:
            if c-start >= min_len:
                out.append((start, c))
            start, yaw0 = (None, None) if w.is_junction else (c, yaw)
    if start is not None and route.cum[-1]-start >= min_len:
        out.append((start, route.cum[-1]))
    return out


def lanes_at(route, s):
    w = route.waypoint_at(s)
    left, right = w.get_left_lane(), w.get_right_lane()
    same = lambda n: n is not None and n.lane_type == carla.LaneType.Driving and (n.lane_id > 0) == (w.lane_id > 0)
    return dict(left=same(left), right=same(right), width=round(w.lane_width, 2), road=w.road_id, lane=w.lane_id)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--town', default='Town10HD_Opt')
    ap.add_argument('--spawn', type=int, nargs='+', default=[10])
    ap.add_argument('--length', type=float, default=700.0)
    ap.add_argument('--depth', type=int, default=4)
    ap.add_argument('--top', type=int, default=8)
    ap.add_argument('--json')
    a = ap.parse_args()
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(180.0)
    world = client.get_world()
    if not world.get_map().name.endswith(a.town):
        world = client.load_world(a.town)
    cmap = world.get_map()
    polys, stops = polygons(cmap), light_stops(world)
    signs = list(world.get_actors().filter('traffic.speed_limit.30'))
    spawns = cmap.get_spawn_points()
    results = []
    for spawn in a.spawn:
        for turns in itertools.product(['right', 'left', 'straight'], repeat=a.depth):
            try:
                route = Route(carla, cmap, spawns[spawn].location, a.length, turns=list(turns))
            except RuntimeError:
                continue
            secs = sections(route)
            two = [(round(s0), round(s1)) for s0, s1 in secs
                   if lanes_at(route, (s0+s1)/2)['left'] or lanes_at(route, (s0+s1)/2)['right']]
            cw = crossings(route, polys, stops)
            sg = []
            for sign in signs:
                trig = sign.get_transform().transform(sign.trigger_volume.location)
                x, y = trig.x, trig.y
                d, s = min((math.hypot(x-px, y-py), c) for (px, py), c in zip(route.xy, route.cum))
                if d < 3.0:
                    sg.append(round(s))
            back = math.dist(route.xy[0], route.xy[-1])
            usable = sum(s1-s0 for s0, s1 in secs)
            results.append(dict(spawn=spawn, turns=list(turns), used=route.turns_used,
                                length=round(route.length), back_to_start_m=round(back),
                                straight=[(round(s0), round(s1)) for s0, s1 in secs], two_lane=two,
                                crosswalks=[(r['near'], 'signal' if r['signal'] else 'none') for r in cw],
                                signs30=sg, score=usable+100*len(two)+80*len(sg)
                                + 60*sum(r['signal'] is None for r in cw) - back))
    seen, best = set(), []
    for r in sorted(results, key=lambda r: -r['score']):
        key = (r['spawn'], tuple(t for _, t in r['used']))
        if key in seen:
            continue
        seen.add(key)
        best.append(r)
    for r in best[:a.top]:
        print(json.dumps(r))
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(best[:50], f, indent=1)


if __name__ == '__main__':
    main()
