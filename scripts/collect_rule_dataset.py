#!/usr/bin/env python3
"""Rule-object dataset straight from CARLA: speed-limit-30 signs and buses (Kim Jaewon 12/14).

For scenario 3 (school-zone sign -> 30 km/h) and 6 (stopped school bus) the camera has to find
"speed limit 30" signs and buses. No bag is needed: this script places a camera (same image size,
FOV and height as camera_front) at many viewpoints on the road in front of every sign actor and
behind parked buses it spawns, and labels each RGB image from an instance-segmentation image taken
at the same pose (same idea as export_yolo_labels.py: boxes cover the visible pixels).

Classes: 0 bus (tag 16), 1 speed_limit_30 (tag 8 segment matched to a traffic.speed_limit.30
actor), 2 traffic_sign (every other tag-8 segment: other limits, stop, yield, map-placed signs),
so the detector has to read the digits instead of "round sign = 30".
Matching a tag-8 segment to the sign actor: the actor location and a 0.3..4.0 m column above it
are projected; the segment whose box overlaps that column (nearest first) is the actor's.

    python3 scripts/collect_rule_dataset.py --out ~/pp_datasets/rule_v1 \
        --towns Town10HD_Opt Town01 Town02 Town03 Town05 --val-town Town02 --preview 40
    yolo detect train data=~/pp_datasets/rule_v1/data.yaml model=yolo11n.pt imgsz=1280 epochs=40
CARLA must be running (the script loads each town, synchronous 20 Hz, restores settings).
"""
import argparse
import json
import math
import os
import queue
import random
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'pp_bridge'))
from pp_bridge import gt_vis  # noqa: E402

NAMES = ['bus', 'speed_limit_30', 'traffic_sign']
W, H, FOV = 1280, 720, 90.0
CAM_Z = 1.6 + 0.0   # camera_front z above base_link; base_link ~ ground
WEATHERS = ['ClearNoon', 'CloudyNoon', 'WetCloudyNoon', 'HardRainNoon', 'ClearSunset', 'ClearNight']
BUS_BP = 'vehicle.mitsubishi.fusorosa'


def yolo_line(cls, b):
    x0, y0, x1, y1 = max(0., b[0]), max(0., b[1]), min(W-1., b[2]), min(H-1., b[3])
    bw, bh = x1-x0+1, y1-y0+1
    return f'{cls} {(x0+bw/2)/W:.6f} {(y0+bh/2)/H:.6f} {bw/W:.6f} {bh/H:.6f}'


def overlap_x(a, b):
    return min(a[2], b[2])-max(a[0], b[0])


class Rig:
    def __init__(self, carla, world):
        self.carla, self.world = carla, world
        lib = world.get_blueprint_library()
        self.q = {}
        self.sensors = []
        for name, bp_name in (('rgb', 'sensor.camera.rgb'), ('inst', 'sensor.camera.instance_segmentation')):
            bp = lib.find(bp_name)
            bp.set_attribute('image_size_x', str(W))
            bp.set_attribute('image_size_y', str(H))
            bp.set_attribute('fov', str(FOV))
            bp.set_attribute('sensor_tick', '0.0')
            s = world.spawn_actor(bp, carla.Transform(carla.Location(z=200)))
            q = queue.Queue()
            s.listen(q.put)
            self.q[name], self.sensors = q, self.sensors+[s]
        self.f = W/(2*math.tan(math.radians(FOV)/2))

    def shoot(self, tf):
        for s in self.sensors:
            s.set_transform(tf)
        frame = None
        for _ in range(3):      # let the move and streaming settle
            frame = self.world.tick()
        out = {}
        for name, q in self.q.items():
            while True:
                d = q.get(timeout=10.0)
                if d.frame == frame:
                    out[name] = d
                    break
        return out['rgb'], out['inst']

    def destroy(self):
        for s in self.sensors:
            s.stop()
            s.destroy()


def viewpoints(carla, wp, dists, lats, rng):
    """Camera transforms on the road behind waypoint wp (looking along the lane)."""
    out = []
    for d in dists:
        prev = wp.previous(d)
        if not prev:
            continue
        p = prev[0]
        for lat in lats:
            lane = p
            if lat == 'left':
                lane = p.get_left_lane()
            elif lat == 'right':
                lane = p.get_right_lane()
            if lane is None or lane.lane_type != carla.LaneType.Driving or (lane.lane_id > 0) != (p.lane_id > 0):
                continue
            tf = lane.transform
            r = tf.get_right_vector()
            jitter = rng.uniform(-0.6, 0.6)
            loc = carla.Location(tf.location.x+r.x*jitter, tf.location.y+r.y*jitter, tf.location.z+CAM_Z)
            rot = carla.Rotation(pitch=rng.uniform(-1.5, 1.5), yaw=tf.rotation.yaw+rng.uniform(-4, 4))
            out.append(carla.Transform(loc, rot))
    return out


def label(rgb, inst, sign_cols, bus_ids, f, min_px, min_h):
    """-> (lines, boxes for preview, ignore boxes, n_30)"""
    segs = gt_vis.segments(inst.raw_data, H, W, tags=(8, 16))
    w2c = np.array(inst.transform.get_inverse_matrix())
    cols = []
    for kind, corners in sign_cols:
        b = gt_vis.project_box(corners, w2c, f, W/2, H/2, W, H)
        if b is not None:
            cols.append((kind, b))
    lines, boxes, ignore, n30 = [], [], [], 0
    used = set()
    # speed limit 30 columns -> nearest overlapping tag-8 segment
    for kind, col in cols:
        cand = [(-overlap_x(s['bbox'], col), i) for i, s in enumerate(segs)
                if s['tag'] == 8 and i not in used and overlap_x(s['bbox'], col) > 0
                and s['bbox'][3] >= col[1] and s['bbox'][1] <= col[3]]
        if cand:
            i = min(cand)[1]
            used.add(i)
            segs[i]['cls'] = 1 if kind == 'traffic.speed_limit.30' else 2
    for i, s in enumerate(segs):
        b = s['bbox']
        cls = 0 if s['tag'] == 16 else s.get('cls', 2)
        small = s['pixels'] < min_px or b[3]-b[1]+1 < min_h
        if small:
            ignore.append(b)
            continue
        lines.append(yolo_line(cls, b))
        boxes.append((cls, b))
        n30 += cls == 1
    return lines, boxes, ignore, n30


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', required=True)
    ap.add_argument('--towns', nargs='+', default=['Town10HD_Opt', 'Town01', 'Town02', 'Town03', 'Town05'])
    ap.add_argument('--val-town', default='Town02')
    ap.add_argument('--buses', type=int, default=12, help='parked buses per town')
    ap.add_argument('--weathers', type=int, default=3, help='random weathers per viewpoint set')
    ap.add_argument('--min-px', type=int, default=60)
    ap.add_argument('--min-h', type=float, default=12.0)
    ap.add_argument('--neg', type=int, default=60, help='negative viewpoints per town')
    ap.add_argument('--preview', type=int, default=30)
    ap.add_argument('--seed', type=int, default=7)
    args = ap.parse_args()
    import carla
    import cv2
    rng = random.Random(args.seed)
    out = os.path.abspath(os.path.expanduser(args.out))
    if os.path.exists(out) and os.listdir(out):
        sys.exit(f'{out} is not empty')
    for s in ('train', 'val'):
        os.makedirs(f'{out}/images/{s}', exist_ok=True)
        os.makedirs(f'{out}/labels/{s}', exist_ok=True)
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(180.0)
    stats, previews = {}, []
    for town in args.towns:
        world = client.load_world(town)
        original = world.get_settings()
        st = world.get_settings()
        st.synchronous_mode, st.fixed_delta_seconds = True, 0.05
        world.apply_settings(st)
        cmap = world.get_map()
        split = 'val' if town == args.val_town else 'train'
        rig = Rig(carla, world)
        spawned = []
        tstat = dict(split=split, signs={}, images=0, boxes=[0, 0, 0], neg=0)
        try:
            signs = [a for a in world.get_actors() if a.type_id.startswith('traffic.')
                     and a.type_id not in ('traffic.traffic_light', 'traffic.unknown')]
            for a in signs:
                tstat['signs'][a.type_id] = tstat['signs'].get(a.type_id, 0)+1
            print(f'{town}: sign actors {tstat["signs"]}', flush=True)
            sign_cols = []
            for a in signs:
                loc = a.get_location()
                c = [(loc.x+dx, loc.y+dy, loc.z+dz) for dx in (-0.4, 0.4) for dy in (-0.4, 0.4) for dz in (0.3, 4.0)]
                sign_cols.append((a.type_id, c))
            jobs = []   # (kind, transforms)
            for a in signs:
                tf = a.get_transform()
                trig = tf.transform(a.trigger_volume.location)
                wp = cmap.get_waypoint(trig, project_to_road=True, lane_type=carla.LaneType.Driving)
                if wp is None:
                    continue
                many = a.type_id == 'traffic.speed_limit.30'
                dists = [4, 7, 10, 14, 18, 23, 28, 34, 40] if many else [8, 16, 26]
                jobs.append(('sign', viewpoints(carla, wp, dists, ['own', 'left', 'right'] if many else ['own'], rng)))
            # parked buses (hand brake) at random spawn points; a car/van/truck nearby as negatives
            lib = world.get_blueprint_library()
            spawns = cmap.get_spawn_points()
            rng.shuffle(spawns)
            others = [b for b in lib.filter('vehicle.*') if b.get_attribute('base_type').as_str() in ('car', 'van', 'truck')]
            for sp in spawns[:args.buses]:
                bus = world.try_spawn_actor(lib.find(BUS_BP), sp)
                if bus is None:
                    continue
                spawned.append(bus)
                bus.apply_control(carla.VehicleControl(hand_brake=True))
                wp = cmap.get_waypoint(sp.location)
                nb = wp.next(14.0)
                if nb and others:
                    o = world.try_spawn_actor(rng.choice(others), carla.Transform(nb[0].transform.location+carla.Location(z=0.5), nb[0].transform.rotation))
                    if o is not None:
                        spawned.append(o)
                jobs.append(('bus', viewpoints(carla, wp, [8, 12, 17, 23, 30, 38, 46], ['own', 'left', 'right'], rng)))
            for _ in range(5):
                world.tick()
            negs = [carla.Transform(s.location+carla.Location(z=CAM_Z), s.rotation) for s in spawns[args.buses:args.buses+args.neg]]
            jobs.append(('neg', negs))
            for kind, tfs in jobs:
                for weather in rng.sample(WEATHERS, args.weathers if kind != 'neg' else 1):
                    world.set_weather(getattr(carla.WeatherParameters, weather))
                    for tf in tfs:
                        try:
                            rgb, inst = rig.shoot(tf)
                        except queue.Empty:
                            continue
                        lines, boxes, ignore, n30 = label(rgb, inst, sign_cols, None, rig.f, args.min_px, args.min_h)
                        if kind != 'neg' and not lines:
                            continue
                        img = np.frombuffer(rgb.raw_data, np.uint8).reshape(H, W, 4)[:, :, :3].copy()
                        for b in ignore:
                            x0, y0, x1, y1 = int(b[0]), int(b[1]), int(b[2])+1, int(b[3])+1
                            ring = img[max(0, y0-4):y1+4, max(0, x0-4):x1+4].reshape(-1, 3)
                            img[y0:y1, x0:x1] = ring.mean(axis=0).astype(np.uint8)
                        stem = f'{town}_{kind}_{rgb.frame}'
                        cv2.imwrite(f'{out}/images/{split}/{stem}.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 92])
                        with open(f'{out}/labels/{split}/{stem}.txt', 'w') as fh:
                            fh.write('\n'.join(lines)+('\n' if lines else ''))
                        tstat['images'] += 1
                        tstat['neg'] += not lines
                        for c, _ in boxes:
                            tstat['boxes'][c] += 1
                        if boxes and (n30 or rng.random() < 0.3):
                            previews.append((split, stem, boxes))
                print(f'  {town} {kind}: images so far {tstat["images"]}, boxes bus/30/other {tstat["boxes"]}', flush=True)
        finally:
            for a in spawned:
                a.destroy()
            rig.destroy()
            world.apply_settings(original)
        stats[town] = tstat
    if previews and args.preview:
        os.makedirs(f'{out}/preview', exist_ok=True)
        rng.shuffle(previews)
        col = [(0, 165, 255), (0, 0, 255), (255, 255, 0)]
        for split, stem, boxes in previews[:args.preview]:
            im = cv2.imread(f'{out}/images/{split}/{stem}.jpg')
            for c, b in boxes:
                cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), col[c], 2)
                cv2.putText(im, NAMES[c], (int(b[0]), max(10, int(b[1])-3)), cv2.FONT_HERSHEY_SIMPLEX, .5, col[c], 1)
            cv2.imwrite(f'{out}/preview/{stem}.jpg', im)
    has_val = any(s['split'] == 'val' and s['images'] for s in stats.values())
    with open(f'{out}/data.yaml', 'w') as fh:
        fh.write(f'path: {out}\ntrain: images/train\nval: {"images/val" if has_val else "images/train"}\n'
                 f'names:\n' + ''.join(f'  {i}: {n}\n' for i, n in enumerate(NAMES)))
    with open(f'{out}/collect_meta.json', 'w') as fh:
        json.dump(dict(args=vars(args), stats=stats), fh, indent=1)
    tot = [sum(s['boxes'][i] for s in stats.values()) for i in range(3)]
    print(f'DONE images {sum(s["images"] for s in stats.values())}, boxes bus {tot[0]}, '
          f'speed_limit_30 {tot[1]}, traffic_sign {tot[2]}, val town {args.val_town}: '
          f'{stats.get(args.val_town, {}).get("images", 0)} images')


if __name__ == '__main__':
    main()
