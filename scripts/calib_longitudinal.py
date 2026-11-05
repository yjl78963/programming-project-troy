#!/usr/bin/env python3
"""Measure the ego vehicle's longitudinal response in CARLA: acceleration for fixed throttle / brake.

Why (11/05): the own controller assumed full brake ~8 m/s^2 and a small coasting drag, but the
ctl_route runs showed coasting (throttle 0, brake 0) at -3.3 m/s^2 and brake 0.1-0.2 reaching
-12..-21 m/s^2 with the default MKZ 2020. This script maps command -> acceleration so the
controller feed-forward and the offline model (scripts/tune_controller.py) can use real values.

No ROS. Run with CARLA up (any quality; no sensors):
    python3 scripts/calib_longitudinal.py                       # default grid, ~1-2 min
    python3 scripts/calib_longitudinal.py --speeds 8.3 --brakes 0.05 0.1 --throttles 0
Each trial: teleport to the start of a straight (Town10 spawn 10, same as S2), set the speed,
hold it for --warm s with a simple throttle loop (gear settles), then apply the fixed command for
--hold s. Steering follows the lane with the own Stanley controller.
Output: --out folder (default ~/pp_runs/calib_long): summary.csv (one row per trial),
ticks.csv (every tick), physics.txt (vehicle physics control).
"""
import argparse
import csv
import math
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'pp_bridge'))

DT = 0.05


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=2000)
    ap.add_argument('--town', default='Town10HD_Opt')
    ap.add_argument('--spawn', type=int, default=10, help='spawn index with a long straight ahead')
    ap.add_argument('--blueprint', default='vehicle.lincoln.mkz_2020')
    ap.add_argument('--speeds', nargs='+', type=float, default=[3.0, 5.5, 8.3])
    ap.add_argument('--throttles', nargs='+', type=float, default=[0.0, 0.1, 0.2, 0.3, 0.4, 0.6])
    ap.add_argument('--brakes', nargs='+', type=float, default=[0.02, 0.05, 0.1, 0.2, 0.3, 0.5, 1.0])
    ap.add_argument('--warm', type=float, default=2.0, help='s holding the start speed')
    ap.add_argument('--hold', type=float, default=1.5, help='s of the fixed command')
    ap.add_argument('--out', default='~/pp_runs/calib_long')
    args = ap.parse_args()

    import carla
    from pp_bridge.controller import OwnController
    from pp_bridge.route import Route

    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)
    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if not world.get_map().name.endswith(args.town):
        print(f'loading {args.town} ...', flush=True)
        world = client.load_world(args.town)
    cmap = world.get_map()
    orig = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, DT
    s.substepping, s.max_substep_delta_time, s.max_substeps = True, 0.01, 10   # same as the bridge
    world.apply_settings(s)

    ego = None
    try:
        route = Route(carla, cmap, cmap.get_spawn_points()[args.spawn].location, 100.0, 2.0)
        start = route.wps[0].transform
        bp = world.get_blueprint_library().find(args.blueprint)
        bp.set_attribute('role_name', 'calib')
        ego = world.spawn_actor(bp, carla.Transform(start.location + carla.Location(z=0.5), start.rotation))
        world.tick()
        pc = ego.get_physics_control()
        with open(os.path.join(out, 'physics.txt'), 'w') as f:
            f.write(f'blueprint {args.blueprint}\nmass {pc.mass}\nmax_rpm {pc.max_rpm}\n'
                    f'final_ratio {pc.final_ratio}\nuse_gear_autobox {pc.use_gear_autobox}\n'
                    f'gear_switch_time {pc.gear_switch_time}\nclutch_strength {pc.clutch_strength}\n'
                    f'drag_coefficient {pc.drag_coefficient}\n'
                    f'damping_rate_zero_throttle_clutch_engaged {pc.damping_rate_zero_throttle_clutch_engaged}\n'
                    f'damping_rate_zero_throttle_clutch_disengaged {pc.damping_rate_zero_throttle_clutch_disengaged}\n'
                    f'forward_gears {[(g.ratio, g.up_ratio, g.down_ratio) for g in pc.forward_gears]}\n'
                    f'torque_curve {[(p.x, p.y) for p in pc.torque_curve]}\n'
                    f'wheels max_brake_torque {[w.max_brake_torque for w in pc.wheels]}\n'
                    f'wheels tire_friction {[w.tire_friction for w in pc.wheels]}\n')
        print(open(os.path.join(out, 'physics.txt')).read(), flush=True)
        w = pc.wheels  # same wheelbase / max steer as the bridge (positions in cm, front pair first)
        wb = math.hypot((w[0].position.x + w[1].position.x - w[2].position.x - w[3].position.x) / 2,
                        (w[0].position.y + w[1].position.y - w[2].position.y - w[3].position.y) / 2) / 100.0
        steer_ctl = OwnController(route.xy, DT, wb, float(w[0].max_steer_angle))

        def speed_fwd():
            tf = ego.get_transform()
            f, v = tf.get_forward_vector(), ego.get_velocity()
            return tf, v.x * f.x + v.y * f.y + v.z * f.z

        def drive(thr, brk, v0_hold=None):
            tf, v = speed_fwd()
            yr = math.radians(ego.get_angular_velocity().z)
            _, _, st = steer_ctl.step(tf.location.x, tf.location.y, tf.rotation.yaw, v, yr, v)
            if v0_hold is not None:   # simple hold loop for the warm-up
                thr = max(0.0, min(0.8, 0.35 + 0.02 * v0_hold + 0.4 * (v0_hold - v)))
                brk = 0.0
            ego.apply_control(carla.VehicleControl(throttle=thr, brake=brk, steer=st))
            world.tick()
            tf, v2 = speed_fwd()
            a = ego.get_acceleration()
            f = tf.get_forward_vector()
            return v2, a.x * f.x + a.y * f.y + a.z * f.z, ego.get_control().gear

        cmds = [('throttle', t) for t in args.throttles] + [('brake', b) for b in args.brakes]
        rows = []
        with open(os.path.join(out, 'ticks.csv'), 'w', newline='') as ft:
            wt = csv.writer(ft)
            wt.writerow(['v0', 'kind', 'value', 'phase', 't', 'v', 'a_state', 'gear'])
            for v0 in args.speeds:
                for kind, val in cmds:
                    # reset: teleport to the start, stand still, then set the start speed
                    ego.set_target_velocity(carla.Vector3D())
                    ego.set_transform(carla.Transform(start.location + carla.Location(z=0.3), start.rotation))
                    ego.apply_control(carla.VehicleControl(brake=1.0))
                    for _ in range(10):
                        world.tick()
                    steer_ctl._hint = 0
                    f = start.get_forward_vector()
                    ego.set_target_velocity(carla.Vector3D(f.x * v0, f.y * v0, 0.0))
                    for k in range(int(args.warm / DT)):
                        v, a, g = drive(0, 0, v0_hold=v0)
                        wt.writerow([v0, kind, val, 'warm', round(k * DT, 2), round(v, 3), round(a, 3), g])
                    v_start, vs, gears = v, [], []
                    thr, brk = (val, 0.0) if kind == 'throttle' else (0.0, val)
                    for k in range(int(args.hold / DT)):
                        v, a, g = drive(thr, brk)
                        vs.append(v)
                        gears.append(g)
                        wt.writerow([v0, kind, val, 'hold', round((k + 1) * DT, 2), round(v, 3), round(a, 3), g])
                        if v < 0.05 and kind == 'brake':
                            break
                    # accel from speed: 0.2..1.0 s window (or until standing), and the fastest 0.25 s
                    seq = [v_start] + vs
                    i0, i1 = 4, min(len(seq) - 1, 20)
                    mean_a = (seq[i1] - seq[i0]) / ((i1 - i0) * DT) if i1 > i0 else float('nan')
                    win = 5
                    peak = min(((seq[j + win] - seq[j]) / (win * DT) for j in range(len(seq) - win)),
                               key=lambda x: x if kind == 'brake' else -x) if len(seq) > win else float('nan')
                    row = dict(v0=v0, kind=kind, value=val, v_start=round(v_start, 3),
                               a_mean=round(mean_a, 3), a_peak=round(peak, 3),
                               gear_start=gears[0] if gears else '', gear_end=gears[-1] if gears else '',
                               gear_changes=sum(1 for x, y in zip(gears, gears[1:]) if x != y),
                               stop_time=round(len(vs) * DT, 2) if vs and vs[-1] < 0.05 else '')
                    rows.append(row)
                    print(f'v0 {v0:4.1f}  {kind:8s} {val:4.2f}  start {v_start:5.2f} m/s  '
                          f'a_mean {mean_a:+7.2f}  a_peak {peak:+7.2f} m/s^2  gear {row["gear_start"]}->'
                          f'{row["gear_end"]} ({row["gear_changes"]} changes)'
                          + (f'  stop {row["stop_time"]} s' if row['stop_time'] != '' else ''), flush=True)
        with open(os.path.join(out, 'summary.csv'), 'w', newline='') as fs:
            w = csv.DictWriter(fs, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f'\n-> {out}/summary.csv, ticks.csv, physics.txt')
    finally:
        if ego is not None:
            ego.destroy()
            world.tick()
        world.apply_settings(orig)


if __name__ == '__main__':
    main()
