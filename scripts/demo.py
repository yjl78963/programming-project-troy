#!/usr/bin/env python3
"""Live demo runner: `demo.py <scenario number>` starts that scenario right away (Kim Jaewon 12/14).

Same launch arguments as the final collector (run_final_carla_validation.commands), through
pp_bringup/launch/demo.launch.py (rule stops, school bus, lane change), but for watching: no bag,
no GT camera (evaluation only), RViz on, real-time rate 1.0 by default. CARLA must be running;
the bridge loads the scenario town. When the town changes the script restarts CARLA (project
rule: restart CARLA on a map change) if --carla-root is given.

    python3 scripts/demo.py 6                 # stopped school bus
    python3 scripts/demo.py all               # 1..8 one after another on Town10 (3 last: Town01)
    python3 scripts/demo.py 2 --method aeb    # baseline comparison
    python3 scripts/demo.py lap               # one continuous lap of Town10 (all events in a row)
    python3 scripts/demo.py list

Numbers follow the scenario table of the final presentation (11/16 plan, section 2).
"""
import argparse
import importlib.util
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SCENARIOS = {
    '1': ('child crossing from behind a parked van (yield, restart)', 's2_parked_crossing_zone.yaml'),
    '2': ('passing a parked van, nobody comes out (occlusion creep)', 's3_occlusion_only_zone.yaml'),
    '3': ('school-zone entry: 30 km/h sign + map zone', 's3_sign_school_entry_zone.yaml'),
    '4': ('camera failure while driving (safe stop)', 's2_f1_camera_drop_zone.yaml'),
    '5': ('unsignalled crosswalk in a school zone: stop, then go', 's5_crosswalk_stop_zone.yaml'),
    '6': ('stopped school bus: stop, check, pass at 10 km/h', 's6_school_bus_zonelite.yaml'),
    '7': ('two pedestrians one after another (yield, restart, yield)', 's7_consecutive_demo_zone.yaml'),
    '8': ('vehicle blocking the lane: lane change to the left', 's8_lane_blocked_zone.yaml'),
    'van': ('child behind a van stopped at the kerb (presentation S5; s6_van + far sidewalk + dressing)', 's5_van_demo.yaml'),
    's4': ('presentation S4: demo 1 at night in heavy rain', 's4_night_rain_demo.yaml'),
    's4n': ('presentation S4: demo 1 at night', 's4_night_demo.yaml'),
    's4r': ('presentation S4: demo 1 in heavy daytime rain', 's4_rain_demo.yaml'),
    'lap': ('one lap of Town10: lane change, 2 crosswalks, school bus',
            'lap_town10.yaml'),
    'lap_school': ('the same lap dressed as a school street (props, children on the sidewalk)',
                   'lap_town10_school.yaml'),
    'lap_school_props': ('the dressed lap without children (props only)',
                         'lap_town10_school_props.yaml'),
    'lap_zone': ('the dressed lap with the school-zone package (boards, yellow fence)',
                 'lap_town10_zone.yaml'),
    'lap_zone_red': ('lap_zone plus red pavement at the zone entrances',
                     'lap_town10_zone_red.yaml'),
    'lap_zone6': ('lap with the full school-zone package v6 (red lanes, road marks, boards)',
                  'lap_town10_zone6.yaml'),
    'lap_zone50': ('lap_zone6 with a 50 km/h road first: school zone (and red paint) from s 110',
                   'lap_town10_zone50.yaml'),
}
ORDER = ['1', '2', '4', '5', '6', '7', '8', '3']   # Town10 first, the Town01 sign scenario last


def load_collector():
    spec = importlib.util.spec_from_file_location('final_collector', HERE/'run_final_carla_validation.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def creep_speed(scenario, a):
    """Occlusion creep speed (m/s). 2.0 in the demo scenes (experiments: 1.0; the 1 m/s creep past the van
    after the child took ~11 s in demo S2/S6, 12/17; 2.0 = the restart pass speed past a vehicle front), except on the lap routes without people
    (lap, lap_zone*; not lap_school / lap_kids): there the car passes the stopped school bus / the van at the school-bus pass
    speed (10 km/h, the legal 'slow') instead of crawling at 3.6 km/h (12/17 lab rehearsal)."""
    if a.creep_speed is not None:
        return a.creep_speed
    name = Path(scenario).name
    no_people = name.startswith('lap_') and not any(k in name for k in ('school', 'kids'))
    if 'consecutive' in name:
        # demo S6: the second child steps in only after the first one has crossed (7 s) and only while
        # the ego front is still before the crossing line; at 2.0 m/s the car was past it first and the
        # second child never came (dorm 12/17). 1.0 as in the experiments.
        return 1.0
    if name.startswith('s4_') and name.endswith('_demo.yaml'):
        # demo S4 (night/rain): the 2 m/s creep after the child ran 52.7 -> 64 m (~6 s) to the zone end;
        # 2.78 (10 km/h, the restart and school-pass speed) there (dorm 12/17)
        return 2.78
    return 2.78 if no_people else 2.0


def launch_command(collector, scenario, a):
    args = collector.parser().parse_args([
        '--case', 'custom', '--scenario', str(scenario), '--method', a.method,
        '--output', '/tmp/demo_unused', '--carla-root', str(a.carla_root),
        '--realtime-rate', str(a.rate), '--half', a.half, '--creep-speed', str(creep_speed(scenario, a))])
    _, _, launch, _ = collector.commands(args)
    launch = list(launch)
    i = [k for k, x in enumerate(launch) if x.endswith('presentation_trial.launch.py')][0]
    launch[i] = str(ROOT/'src/pp_bringup/launch/demo.launch.py')
    swap = {'gt:=true': 'gt:=false', 'rviz:=false': 'rviz:=' + ('true' if a.rviz else 'false'),
            'start_delay:=30.0': f'start_delay:={a.start_delay}'}
    launch = [swap.get(x, x) for x in launch]
    launch.append('rule_stops:=' + ('false' if a.no_rules else 'true'))
    return launch


def environment(collector):
    env = dict(os.environ, ROS_DOMAIN_ID='97', ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1')
    env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(ROOT/'scripts/fastdds_local.xml')
    env['FASTDDS_DEFAULT_PROFILES_FILE'] = env['FASTRTPS_DEFAULT_PROFILES_FILE']
    env['PYTHONPATH'] = ':'.join(str(x) for x in (ROOT/'src').iterdir() if (x/x.name).is_dir()) \
        + ':' + env.get('PYTHONPATH', '')
    return env


def current_town():
    import carla
    c = carla.Client('127.0.0.1', 2000)
    c.set_timeout(20.0)
    return c.get_world().get_map().name.split('/')[-1]


def restart_carla(root):
    subprocess.run(['pkill', '-9', '-f', 'CarlaUE4'])
    time.sleep(5)
    subprocess.Popen(['./CarlaUE4.sh', '-RenderOffScreen', '-prefernvidia', '-quality-level=Epic'],
                     cwd=str(root), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     start_new_session=True)
    for _ in range(90):
        time.sleep(2)
        try:
            print('CARLA_OK', current_town(), flush=True)
            return
        except Exception:
            pass
    raise SystemExit('CARLA did not come up')


def run_one(collector, number, a):
    title, name = SCENARIOS[number]
    scenario = ROOT/'scenarios'/name
    if not scenario.is_file():
        print(f'[{number}] {name} not found (scenario 5 is written by find_crosswalks.py --scan --write)')
        return 1
    town = yaml.safe_load(scenario.read_text())['town']
    if a.carla_root is not None:
        try:
            now = current_town()
        except Exception:
            now = None
        if now is not None and now != town and a.restart:
            print(f'[{number}] map {now} -> {town}: restarting CARLA', flush=True)
            restart_carla(a.carla_root)
    print(f'\n[{number}] {title}\n    {name} ({town}), method {a.method}, rate {a.rate}', flush=True)
    cleaner = Path(__file__).resolve().parent/'carla_clean.py'
    if not cleaner.exists():
        cleaner = Path.home()/'pp_runs/carla_clean.py'
    subprocess.run(['python3', str(cleaner)], stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL)
    proc = subprocess.Popen(launch_command(collector, scenario, a), env=environment(collector),
                            start_new_session=True)
    try:
        return proc.wait()
    except KeyboardInterrupt:
        os.killpg(proc.pid, signal.SIGINT)
        return proc.wait()


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('which', help='1..8, lap, all, or list')
    p.add_argument('--method', choices=['proposed', 'aeb', 'fixed_slow'], default='proposed')
    p.add_argument('--rate', type=float, default=1.0, help='real-time rate (1.0 = real time)')
    p.add_argument('--half', choices=['true', 'false'], default='false')
    p.add_argument('--start-delay', type=float, default=10.0)
    p.add_argument('--no-rviz', dest='rviz', action='store_false')
    p.add_argument('--no-rules', action='store_true', help='presentation_trial as delivered')
    p.add_argument('--carla-root', type=Path, default=Path.home()/'carla')
    p.add_argument('--no-restart', dest='restart', action='store_false')
    p.add_argument('--creep-speed', type=float, default=None,
                   help='occlusion creep m/s (default 2.78 on lap routes, 1.0 elsewhere)')
    a = p.parse_args()
    if a.which == 'list':
        for k in sorted(SCENARIOS):
            print(f'{k}: {SCENARIOS[k][0]}  [{SCENARIOS[k][1]}]')
        return 0
    collector = load_collector()
    todo = ORDER if a.which == 'all' else [a.which]
    if any(k not in SCENARIOS for k in todo):
        raise SystemExit(f'unknown scenario {a.which}; use 1..8, lap, all or list')
    codes = {}
    for k in todo:
        codes[k] = run_one(collector, k, a)
    print('exit codes:', codes)
    return max(codes.values()) if codes else 0


if __name__ == '__main__':
    raise SystemExit(main())
