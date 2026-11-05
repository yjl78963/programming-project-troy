#!/usr/bin/env python3
"""Per-pedestrian visibility timeline from a recorded bag (needs gt:=true when recording).

For every walker in /sim/gt/actors: distance to the ego, visible pixels in camera_front, and the
scenario events (/sim/events: pedestrian_trigger, collision). Answers "was the child hidden until
it stepped out?" (S2, S6, S7 second child) and gives the raw data for the detection-timeline plot.

    python3 scripts/gt_timeline.py ~/pp_bags/20261105_s7/20261105_S7_d8m_vp2_n2_seed1
    python3 scripts/gt_timeline.py <bag> --csv ~/pp_runs/s7_timeline.csv --every 1
"""
import argparse
import csv
import math
import os

import yaml


def read(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    with open(os.path.join(path, 'metadata.yaml')) as f:
        storage = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in ('/sim/gt/actors', '/sim/events', '/ego/state') if t in types]
    if '/sim/gt/actors' not in want:
        raise SystemExit(f'{path}: no /sim/gt/actors (record with gt:=true)')
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    actors, events, ego = {}, [], {}
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == '/sim/gt/actors':
            actors[m.tick] = m.actors
        elif topic == '/sim/events':
            events.append(m)
        else:
            ego[m.tick] = m
    return actors, events, ego


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--csv', default='')
    ap.add_argument('--every', type=int, default=5, help='print every N-th tick (CSV has all)')
    ap.add_argument('--window', type=float, default=3.0, help='s printed before/after each trigger')
    args = ap.parse_args()
    actors, events, ego = read(os.path.expanduser(args.bag))
    ticks = sorted(actors)
    t0 = ticks[0]
    walkers = sorted({a.carla_id for t in ticks for a in actors[t] if a.type == 'walker'})
    trig = {e.actor_id: e.tick for e in events if e.event == 'pedestrian_trigger'}
    print(f'{len(ticks)} ticks, walkers {walkers}')
    for e in events:
        print(f'  event t={(e.tick - t0) * 0.05:6.2f} s  {e.event:20s} actor {e.actor_id}  {e.detail}')
    rows = []
    for t in ticks:
        es = ego.get(t)
        for a in actors[t]:
            if a.type != 'walker':
                continue
            d = (math.hypot(a.pose.position.x - es.pose.position.x, a.pose.position.y - es.pose.position.y)
                 if es is not None else float('nan'))
            rows.append(dict(t=round((t - t0) * 0.05, 2), tick=t, walker=a.carla_id, dist=round(d, 2),
                             visible_px=a.visible_pixels, ego_v=round(es.speed, 2) if es else '',
                             since_trigger=round((t - trig[a.carla_id]) * 0.05, 2) if a.carla_id in trig else ''))
    for w in walkers:
        rw = [r for r in rows if r['walker'] == w]
        vis = [r for r in rw if r['visible_px'] > 0]
        tt = trig.get(w)
        before = [r for r in vis if tt is not None and r['tick'] < tt]
        print(f'\nwalker {w}: trigger {"-" if tt is None else f"t={(tt - t0) * 0.05:.2f} s"}, '
              f'visible ticks {len(vis)}, visible BEFORE trigger {len(before)}'
              + (f' (max {max(r["visible_px"] for r in before)} px, first t={before[0]["t"]} s)' if before else '')
              + (f', first visible t={vis[0]["t"]} s at {vis[0]["dist"]} m' if vis else ''))
        if tt is not None:
            win = [r for r in rw if abs(r['tick'] - tt) * 0.05 <= args.window]
            for r in win[::args.every]:
                print(f'   t={r["t"]:6.2f} (trig {r["since_trigger"]:+5.2f} s)  dist {r["dist"]:5.1f} m  '
                      f'visible {r["visible_px"]:5d} px  ego {r["ego_v"]} m/s')
    if args.csv:
        with open(os.path.expanduser(args.csv), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print('csv:', args.csv)


if __name__ == '__main__':
    main()
