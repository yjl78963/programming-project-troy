#!/usr/bin/env python3
"""Print spawn points with the straight distance ahead and draw their indices in CARLA.

    python3 scripts/list_spawn_points.py                # current map
    python3 scripts/list_spawn_points.py --town Town02 --min-straight 100
Look at the CARLA window (numbers float above the road for --seconds) and pick
route.start_spawn_index for the scenario yaml.
"""
import argparse
import math

import carla


def straight_ahead(wp, step=2.0, limit=300.0):
    """Distance ahead (m) until a junction or the road bends more than 15 deg."""
    yaw0 = wp.transform.rotation.yaw
    d = 0.0
    while d < limit:
        nxt = wp.next(step)
        if not nxt or nxt[0].is_junction:
            break
        dy = abs((nxt[0].transform.rotation.yaw - yaw0 + 180) % 360 - 180)
        if dy > 15:
            break
        wp = nxt[0]
        d += step
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--town', default=None)
    ap.add_argument('--min-straight', type=float, default=0.0)
    ap.add_argument('--seconds', type=float, default=60.0)
    args = ap.parse_args()
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(60.0)
    world = client.load_world(args.town) if args.town else client.get_world()
    cmap = world.get_map()
    print(f'map {cmap.name}')
    print(f'{"idx":>4} {"x":>8} {"y":>8} {"yaw":>7} {"straight":>8} {"lane_w":>6}  road/lane  right lane type')
    for i, tf in enumerate(cmap.get_spawn_points()):
        wp = cmap.get_waypoint(tf.location)
        st = straight_ahead(wp)
        if st < args.min_straight:
            continue
        right = wp.get_right_lane()
        rtype = str(right.lane_type) if right else '-'
        print(f'{i:4d} {tf.location.x:8.1f} {tf.location.y:8.1f} {tf.rotation.yaw:7.1f} '
              f'{st:8.0f} {wp.lane_width:6.2f}  {wp.road_id}/{wp.lane_id}  {rtype}')
        world.debug.draw_string(tf.location + carla.Location(z=2.0), str(i),
                                color=carla.Color(255, 0, 0), life_time=args.seconds)
        end = tf.location + tf.get_forward_vector() * min(st, 30.0)
        world.debug.draw_arrow(tf.location + carla.Location(z=0.5), end + carla.Location(z=0.5),
                               thickness=0.1, arrow_size=0.5, color=carla.Color(0, 255, 0),
                               life_time=args.seconds)
    if not world.get_settings().synchronous_mode:
        print(f'\nindices drawn in the CARLA window for {args.seconds:.0f} s')
    else:
        world.tick()
        print('\nworld is in synchronous mode: drawings appear only while something ticks')


if __name__ == '__main__':
    main()
