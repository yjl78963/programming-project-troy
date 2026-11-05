#!/usr/bin/env python3
"""Controller comparison metrics from recorded bags (lp vs own), offline.

Reads /ego/state, /map/route, /control/target_speed and /control/cmd from each bag:
  lateral error   base_link distance to the route polyline (signed, m), while v > 1 m/s
  speed           RMS speed error once settled (1 s after first reaching the target), overshoot
  accel / jerk    from /ego/state accel smoothed over 5 ticks; emergency ticks are excluded
  steer           RMS steering rate (1/s, normalized steer units)
  stops           time and distance from each target drop to 0 until v < 0.1 m/s

    python3 scripts/control_metrics.py ~/pp_bags/20261105_ctl/*_lp_* ~/pp_bags/20261105_ctl/*_own_*
    python3 scripts/control_metrics.py <bags> --csv ~/pp_runs/control_metrics.csv
"""
import argparse
import csv
import math
import os

import numpy as np
import yaml

DT = 0.05


def read(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    with open(os.path.join(path, 'metadata.yaml')) as f:
        storage = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = ['/ego/state', '/map/route', '/control/target_speed', '/control/cmd']
    miss = [t for t in want if t not in types]
    if miss:
        raise RuntimeError(f'{path}: missing {miss}')
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    ego, tgt, cmd, route = {}, {}, {}, None
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == '/map/route':
            route = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        elif topic == '/ego/state':
            ego[m.tick] = m
        elif topic == '/control/target_speed':
            tgt[m.tick] = m
        else:
            cmd[m.tick] = m
    return route, ego, tgt, cmd


def lateral(route, x, y):
    best = (float('inf'), 0.0)
    for (x0, y0), (x1, y1) in zip(route[:-1], route[1:]):
        dx, dy = x1 - x0, y1 - y0
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / seg2))
        px, py = x0 + t * dx, y0 + t * dy
        d2 = (x - px) ** 2 + (y - py) ** 2
        if d2 < best[0]:
            side = math.copysign(1.0, dx * (y - y0) - dy * (x - x0))   # + = left of the route (ROS)
            best = (d2, side * math.sqrt(d2))
    return best[1]


def metrics(path, series_dir=''):
    route, ego, tgt, cmd = read(path)
    ticks = sorted(t for t in ego if t in tgt)
    v = np.array([ego[t].speed for t in ticks])
    a_raw = np.array([ego[t].accel for t in ticks])
    a = np.convolve(a_raw, np.ones(5) / 5, mode='same')
    jerk = np.gradient(a, DT)
    ref = np.array([tgt[t].speed for t in ticks])
    em = np.array([tgt[t].emergency for t in ticks])
    steer = np.array([cmd[t].steer if t in cmd else 0.0 for t in ticks])
    e = np.array([lateral(route, ego[t].pose.position.x, ego[t].pose.position.y) for t in ticks])
    # settled = more than 3 s after the last target change
    # settled = target first reached (within 0.3 m/s) after its last change, plus 1 s
    settled = np.zeros(len(ticks), bool)
    reached = None
    for i in range(len(ticks)):
        if i and (ref[i] != ref[i - 1] or em[i] != em[i - 1]):
            reached = None
        if reached is None and abs(v[i] - ref[i]) < 0.3:
            reached = i
        settled[i] = reached is not None and i - reached > 1.0 / DT
    moving = v > 1.0
    settled &= ~em & (ref > 0)
    ok = ~em
    # exclude ticks around emergency onset (jerk of the brake step is by design)
    near_em = np.convolve(em.astype(float), np.ones(11), mode='same') > 0
    stops = []
    for i in range(1, len(ticks)):
        if ref[i] == 0 and ref[i - 1] > 0:
            j = i
            dist = 0.0
            while j < len(ticks) and v[j] > 0.1:
                dist += v[j] * DT
                j += 1
            stops.append(('E' if em[i] else 'N', (j - i) * DT, dist, v[i]))
    # second estimate from the speed signal (CARLA get_acceleration is noisy at stops / gear shifts)
    av = np.convolve(np.gradient(v, DT), np.ones(5) / 5, mode='same')
    jv = np.gradient(av, DT)
    t_s = np.arange(len(ticks)) * DT

    def peak(x, mask, sign=1.0):
        idx = np.flatnonzero(mask)
        if not len(idx):
            return float('nan'), float('nan')
        k = idx[np.argmax(sign * x[idx])]
        return float(sign * x[k]), float(t_s[k])
    pk = dict(acc=peak(a, ok), dec=peak(a, ok, -1.0), jerk=peak(np.abs(jerk), ~near_em),
              acc_v=peak(av, ok), dec_v=peak(av, ok, -1.0), jerk_v=peak(np.abs(jv), ~near_em))
    if series_dir:  # per-tick values, for plots and for finding what caused a peak
        thr = np.array([cmd[t].throttle if t in cmd else 0.0 for t in ticks])
        brk = np.array([cmd[t].brake if t in cmd else 0.0 for t in ticks])
        os.makedirs(series_dir, exist_ok=True)
        fn = os.path.join(series_dir, os.path.basename(path.rstrip('/')) + '.csv')
        with open(fn, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'target', 'emergency', 'v', 'a_state', 'a_speed', 'throttle', 'brake',
                        'steer', 'lateral'])
            for k in range(len(ticks)):
                w.writerow([round(t_s[k], 2), round(ref[k], 3), int(em[k]), round(v[k], 3), round(a[k], 3),
                            round(av[k], 3), round(thr[k], 3), round(brk[k], 3), round(steer[k], 3),
                            round(e[k], 3)])
        print('series:', fn)
    out = dict(
        bag=os.path.basename(path.rstrip('/')),
        ticks=len(ticks),
        lat_rms=float(np.sqrt(np.mean(e[moving] ** 2))) if moving.any() else float('nan'),
        lat_max=float(np.max(np.abs(e[moving]))) if moving.any() else float('nan'),
        v_rms=float(np.sqrt(np.mean((v - ref)[settled] ** 2))) if settled.any() else float('nan'),
        overshoot=float(np.max((v - ref)[ok & (ref > 0)])) if (ok & (ref > 0)).any() else float('nan'),
        acc_max=float(np.max(a[ok])), dec_max=float(-np.min(a[ok])),
        jerk_max=float(np.max(np.abs(jerk[~near_em]))), jerk_rms=float(np.sqrt(np.mean(jerk[~near_em] ** 2))),
        steer_rate_rms=float(np.sqrt(np.mean((np.diff(steer) / DT) ** 2))),
        acc_max_v=pk['acc_v'][0], dec_max_v=pk['dec_v'][0], jerk_max_v=pk['jerk_v'][0],
        jerk_rms_v=float(np.sqrt(np.mean(jv[~near_em] ** 2))),
        peaks=' '.join(f'{k} {val:.2f}@{tt:.1f}s' for k, (val, tt) in pk.items()),
        stops='; '.join(f'{k} {tt:.1f} s {d:.1f} m from {v0:.1f} m/s' for k, tt, d, v0 in stops))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--csv', default='')
    ap.add_argument('--series', default='', help='folder: per-tick CSV per bag (t, target, v, accel, cmd)')
    args = ap.parse_args()
    rows = [metrics(os.path.expanduser(b), os.path.expanduser(args.series)) for b in args.bags]
    hdr = ('lat_rms', 'lat_max', 'v_rms', 'overshoot', 'acc_max', 'dec_max', 'jerk_max', 'jerk_rms', 'steer_rate_rms')
    print(f'{"bag":44s} ' + ' '.join(f'{h:>9s}' for h in hdr))
    for r in rows:
        print(f'{r["bag"][:44]:44s} ' + ' '.join(f'{r[h]:9.3f}' for h in hdr))
        print(f'{"":44s} from speed: acc_max {r["acc_max_v"]:.3f} dec_max {r["dec_max_v"]:.3f} '
              f'jerk_max {r["jerk_max_v"]:.3f} jerk_rms {r["jerk_rms_v"]:.3f}')
        print(f'{"":44s} peaks (value@time since first tick): {r["peaks"]}')
        print(f'{"":44s} stops: {r["stops"] or "-"}')
    print('units: m, m/s, m/s^2, m/s^3, 1/s.  jerk excludes 0.25 s around emergency onsets.\n'
          'acc/dec/jerk columns use /ego/state accel (CARLA get_acceleration); "from speed" = d(speed)/dt')
    if args.csv:
        with open(os.path.expanduser(args.csv), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print('csv:', args.csv)


if __name__ == '__main__':
    main()
