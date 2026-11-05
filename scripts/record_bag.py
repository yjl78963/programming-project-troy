#!/usr/bin/env python3
"""Record a rosbag with the naming rule and meta.yaml from docs/interfaces.md §7.

    python3 scripts/record_bag.py --scenario scenarios/s2_parked_crossing.yaml
    python3 scripts/record_bag.py --scenario ... --cond d8m_vp2.0 --all
    python3 scripts/record_bag.py --scenario scenarios/s5_night_rain.yaml   # -> ..._S5_night_rain_d8m_vp2_seed1
Start this FIRST, then `ros2 launch pp_bringup s2.launch.py` in another terminal.
Stop with Ctrl+C after the bridge prints "route finished".
Name: YYYYMMDD_<scenario>_<condition>_seed<N>, saved under --out (default ~/pp_bags).
"""
import argparse
import datetime
import os
import subprocess
import sys

import yaml

DEV_TOPICS = r'^(/clock|/tf|/tf_static|/ego/.*|/map/.*|/sim/.*|/control/.*)$'
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def git(*args):
    try:
        return subprocess.check_output(['git', '-C', REPO, *args], text=True).strip()
    except Exception:
        return 'unknown'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', required=True)
    ap.add_argument('--cond', default=None, help='condition label, default d<trigger>m_vp<speed>')
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--out', default='~/pp_bags')
    ap.add_argument('--all', action='store_true', help='experiment run: record all topics')
    ap.add_argument('--sensors', default=os.path.join(REPO, 'src/pp_bringup/config/sensors.yaml'))
    args = ap.parse_args()

    with open(args.scenario) as f:
        scn = yaml.safe_load(f)
    seed = args.seed if args.seed is not None else scn.get('seed', 0)
    ped = scn.get('pedestrian') or (scn.get('pedestrians') or [{}])[0] or {}
    if args.cond:
        cond = args.cond
    elif ped.get('enabled', True) and ped:
        cond = f'd{ped["trigger_distance"]:g}m_vp{ped["speed"]:g}'
        if len(scn.get('pedestrians') or []) > 1:
            cond += f'_n{len(scn["pedestrians"])}'
    else:
        cond = 'noped'
    if not args.cond:
        for f in scn.get('faults') or []:
            cond += f'_{f["id"]}'
        if scn.get('variant'):  # S5 weather / S6 occluder type: e.g. S5_night_rain_d8m_vp2
            cond = f'{scn["variant"]}_{cond}'
    name = f'{datetime.date.today():%Y%m%d}_{scn["id"]}_{cond}_seed{seed}'
    out_dir = os.path.expanduser(args.out)
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, name)
    if os.path.exists(path):
        sys.exit(f'{path} already exists (delete it or use --cond / --seed)')

    cmd = ['ros2', 'bag', 'record', '-s', 'mcap', '-o', path]
    cmd += ['-a'] if args.all else ['-e', DEV_TOPICS]
    print('recording ->', path)
    print(' '.join(cmd))
    proc = subprocess.Popen(cmd)
    try:
        proc.wait()
    except KeyboardInterrupt:
        proc.wait()

    with open(args.sensors) as f:
        sensors = yaml.safe_load(f)
    meta = {
        'name': name,
        'recorded_at': datetime.datetime.now().isoformat(timespec='seconds'),
        'scenario_file': os.path.relpath(os.path.abspath(args.scenario), REPO),
        'scenario': scn,
        'seed': seed,
        'map': scn.get('town'),
        'sensors': sensors,
        'topics': 'all' if args.all else DEV_TOPICS,
        'git_commit': git('rev-parse', 'HEAD'),
        'git_branch': git('rev-parse', '--abbrev-ref', 'HEAD'),
        'git_dirty': bool(git('status', '--porcelain')),
        'variant': scn.get('variant'),
        'weather': scn.get('weather', 'server default (not set in scenario)'),
        'note': 'trigger tick / sim time: /sim/events "pedestrian_trigger" '
                '(bridge log "[<id>] pedestrian triggered"); applied weather: /sim/events "weather"',
    }
    if os.path.isdir(path):
        with open(os.path.join(path, 'meta.yaml'), 'w') as f:
            yaml.safe_dump(meta, f, allow_unicode=True, sort_keys=False)
        print('wrote', os.path.join(path, 'meta.yaml'))


if __name__ == '__main__':
    main()
