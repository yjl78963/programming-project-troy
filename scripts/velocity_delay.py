#!/usr/bin/env python3
"""How many ticks after the first detection does fusion publish a walker (velocity filled)?

Reads integ_watch CSVs (pp_integration). For every walker (gt_walkers column; older CSVs: the
single gt_child_* walker):
  visible   = GT visible pixels >= --min-px and distance <= --max-dist (same rule as eval_detector)
  first det = first visible tick with at least one detection box
  first pub = first tick from there with fusion PUBLISHED and a person object within --match m
              of the walker's GT distance
  delay     = first pub - first det (ticks, s at 0.05 s/tick), and why the ticks between were held

With the fusion_tracks column (11/08 pp_integration) the window ticks also show the tracker
state, so a held tick can be split into "position not confirmed" and "position confirmed but the
track restarted / speed rejected" (association gate, max speed).

    python3 scripts/velocity_delay.py ~/pp_runs/integ/vel_*.csv
    python3 scripts/velocity_delay.py run.csv --table     # per-tick table of the window
"""

import argparse
import csv
from collections import Counter
import math
import re
import sys

TICK = 0.05


def short(reason):
    if not reason:
        return '(none)'
    if reason.startswith('POSITION_UNCONFIRMED'):
        inner = re.findall(r"'([A-Z_]+)'", reason)
        return 'POSITION_UNCONFIRMED[' + ','.join(sorted(set(inner))) + ']'
    return reason


def walkers(row):
    """{walker_id: (dist, px)} for one CSV row."""
    if row.get('gt_walkers'):
        out = {}
        for part in row['gt_walkers'].split(';'):
            i, d, p = part.split(':')
            out[i] = (float(d), int(p))
        return out
    if row.get('gt_child_dist'):
        return {'child': (float(row['gt_child_dist']), int(row['gt_child_px'] or 0))}
    return {}


def tracks(row):
    """[(id, hits, observed, x, y, points)] or None when the CSV has no fusion_tracks."""
    if 'fusion_tracks' not in row or row['fusion_tracks'] == '':
        return None
    out = []
    for part in row['fusion_tracks'].split(';'):
        if part:
            i, h, o, x, y, n = part.split(':')
            out.append((int(i), int(h), o == '1', float(x), float(y), int(n)))
    return out


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def analyse(path, a):
    rows = list(csv.DictReader(open(path, newline='')))
    for r in rows:
        r['tick'] = int(r['tick'])
    ids = sorted({i for r in rows for i in walkers(r)})
    print(f'\n### {path}  ({len(rows)} ticks)')
    if not ids:
        print('  no walker GT in this CSV')
        return []
    results = []
    for wid in ids:
        seq = [(r, walkers(r).get(wid)) for r in rows]
        vis = [(r, g) for r, g in seq if g and g[1] >= a.min_px and g[0] <= a.max_dist]
        if not vis:
            print(f'  walker {wid}: never visible (>= {a.min_px} px, <= {a.max_dist} m)')
            continue
        det = next(((r, g) for r, g in vis if int(r['n_det'] or 0) > 0), None)
        vis_ticks = {r['tick'] for r, _ in vis}

        def published(r, g):
            return (r['fusion'] == 'PUBLISHED'
                    and abs(fnum(r['obj_dist']) - g[0]) <= a.match)

        line = (f'  walker {wid}: visible from tick {vis[0][0]["tick"]} at {vis[0][1][0]:.1f} m '
                f'({len(vis)} visible ticks)')
        if det is None:
            print(line + ', never detected')
            continue
        t_det = det[0]['tick']
        pub = next(((r, g) for r, g in seq if r['tick'] >= t_det and g and published(r, g)), None)
        n_pub_vis = sum(1 for r, g in vis if published(r, g))
        held = Counter(short(r['fusion']) for r, g in vis if not published(r, g)
                       and int(r['n_det'] or 0) > 0)
        print(line)
        print(f'    first detection tick {t_det} at {det[1][0]:.1f} m')
        if pub is None:
            print('    never published')
            delay = None
        else:
            delay = pub[0]['tick'] - t_det
            window = [(r, g) for r, g in seq if t_det <= r['tick'] < pub[0]['tick']]
            why = Counter(short(r['fusion']) for r, _ in window)
            print(f'    first publish  tick {pub[0]["tick"]} at {pub[1][0]:.1f} m '
                  f'(object {fnum(pub[0]["obj_dist"]):.2f} m)')
            print(f'    DELAY {delay} ticks = {delay * TICK:.2f} s, '
                  f'{det[1][0] - pub[1][0]:.1f} m travelled by the ego-child gap')
            if why:
                print('    held in window: ' + ', '.join(f'{n}x {k}' for k, n in why.most_common()))
            table(window + [pub], a.table)
        print(f'    visible & detected ticks published: {n_pub_vis}/{sum(1 for r, _ in vis if int(r["n_det"] or 0) > 0)}'
              + (', held: ' + ', '.join(f'{n}x {k}' for k, n in held.most_common()) if held else ''))
        results.append((path, wid, t_det, delay))
    return results


def table(window, full):
    """Per-tick window; with tracker state, explain velocity rejection."""
    prev = None
    restart = speed = 0
    lines = []
    for r, g in window:
        tr = tracks(r)
        note = ''
        if tr is not None:
            obs = [t for t in tr if t[2]]
            note = ' '.join(f'#{t[0]}h{t[1]}p{t[5]}' for t in obs) or '-'
            if prev is not None and obs:
                # nearest previously observed track -> step and implied speed
                best = min(((math.dist(t[3:5], p[3:5]), t, p) for t in obs for p in prev),
                           key=lambda k: k[0])
                step, t, p = best
                note += f'  step {step:.2f} m ({step / TICK:.1f} m/s)'
                if t[0] != p[0]:
                    note += ' NEW_ID'
                    restart += 1
                elif t[1] <= 1:
                    note += ' NO_VELOCITY'
                    speed += 1
            prev = obs or None
        lines.append(f'      {r["tick"]}  {g[0]:6.2f} m {g[1]:6d} px  det {r["n_det"] or 0}  '
                     f'{short(r["fusion"]):<44} {note}')
    has_tracks = tracks(window[0][0]) is not None
    if full or has_tracks:
        print('\n'.join(lines))
    if has_tracks:
        print(f'    window: {restart} ticks new track id after a confirmed position (gate 0.25 m + '
              f'5 m/s x dt), {speed} ticks same id but no velocity (speed > 5 m/s or previous tick lost)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--min-px', type=int, default=40)
    ap.add_argument('--max-dist', type=float, default=30.0)
    ap.add_argument('--match', type=float, default=1.5, help='object vs GT distance match (m)')
    ap.add_argument('--table', action='store_true', help='per-tick table even without fusion_tracks')
    a = ap.parse_args()
    res = []
    for p in a.csv:
        res += analyse(p, a)
    if len(res) > 1:
        print('\n### summary (first detection -> first publish)')
        for p, w, t, d in res:
            print(f'  {p.split("/")[-1]:<36} walker {w:<6} ' +
                  (f'{d:3d} ticks = {d * TICK:.2f} s' if d is not None else 'never published'))


if __name__ == '__main__':
    sys.exit(main())
