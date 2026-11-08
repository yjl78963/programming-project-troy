#!/usr/bin/env python3
"""Offline detector comparison on recorded bags (same images for every model).

For each bag and model: run the detector on /ego/camera/front/image_raw with the same settings
and box filters as pp_detection/yolo_detector.py, then score person detections against the
hidden pedestrian's GT visibility exactly like scripts/probe_detection.py (GT mode):
  recall      ticks with the walker visible (>= MIN_VIS_PX px) within 30 m that have a matching box
  first det   GT distance at the first visible tick with a match
  background  person boxes that match no walker and do not touch one
  zone FP     background boxes whose foot point (bottom center, flat ground, camera 1.6 m, pitch 0)
              is within --zone-dist ahead and --zone-half-width of the ego lane center: the ones a
              planner could brake for
Several walkers (S7: two children): every walker is scored on its own (walker-ticks are summed
in recall), and a per-walker line shows first visible -> first detection (ticks, distances).
Unmatched pedestrian pixels (11/08): the bridge matches instance-segmentation segments to actors by
3D box projection (>= 50 % of the segment inside the box). Very close walkers (S7 second child at
~2.7 m, arms out, box cut by the image bottom) can fail that test on some ticks, so the actor shows
0 visible pixels while the camera clearly sees it. When the bag has /sim/gt/segments, any
pedestrian-tag segment (matched or not) also counts as a walker box for the background / zone FP
count, and the ticks with an unmatched pedestrian segment are reported ("GT gaps"). Recall still
uses the actor visibility (those ticks are left out of its denominator).
Ground truth: evaluation only. Bags need gt:=true (/sim/gt/actors with visibility) + /ego/state.

    python3 scripts/eval_detector.py ~/pp_bags/20261103_epic \\
        --models ~/pp_models/yolo11n.pt ~/pp_runs/c1_test/weights/best.pt
Sanity check: the original model should reproduce the live probe numbers of the same bags.
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from probe_detection import MAX_RANGE, MIN_VIS_PX, iou, same  # noqa: E402  (identical scoring)

IMAGE, GT, EGO = '/ego/camera/front/image_raw', '/sim/gt/actors', '/ego/state'
SEG = '/sim/gt/segments'
WALKER_TAGS = (12, 13)
SEGS = {}   # tick -> [(bbox, actor_id)] pedestrian-tag segments, filled by read_frames when present


def find_bags(paths):
    bags = []
    for p in paths:
        p = os.path.abspath(os.path.expanduser(p.rstrip('/')))
        if os.path.isfile(os.path.join(p, 'metadata.yaml')):
            bags.append(p)
        elif os.path.isdir(p):
            bags += sorted(os.path.join(p, d) for d in os.listdir(p)
                           if os.path.isfile(os.path.join(p, d, 'metadata.yaml')))
    if not bags:
        sys.exit(f'no bags in {paths}')
    return bags


def read_frames(path):
    """-> list of (image_bgr, actors_msg, ego_msg) per tick, in order."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    with open(os.path.join(path, 'metadata.yaml')) as f:
        storage = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    for t in (IMAGE, GT, EGO):
        if t not in types:
            raise RuntimeError(f'{path}: no {t}')
    topics = [IMAGE, GT, EGO] + ([SEG] if SEG in types else [])
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    cls = {t: get_message(types[t]) for t in topics}
    slot = {IMAGE: 0, GT: 1, EGO: 2}
    fr = {}
    SEGS.clear()
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == SEG:
            SEGS[m.tick] = [(list(sg.bbox), sg.actor_id) for sg in m.segments
                            if sg.semantic_tag in WALKER_TAGS and sg.pixels > 0]
            continue
        fr.setdefault((m.header.stamp.sec, m.header.stamp.nanosec), [None, None, None])[slot[topic]] = m
    out = []
    for k in sorted(fr):
        img, gt, ego = fr[k]
        if img is None or gt is None or ego is None:
            continue
        a = np.frombuffer(img.data, dtype=np.uint8).reshape(img.height, img.step)
        a = a[:, :img.width * 3].reshape(img.height, img.width, 3)
        out.append((a[:, :, ::-1] if img.encoding == 'rgb8' else a, gt, ego))
    return out


def filter_boxes(xyxy, confs, cls, min_h, contain):
    """Same as YoloDetector.filter_boxes."""
    h = xyxy[:, 3] - xyxy[:, 1]
    keep = []
    for i in [i for i in np.argsort(-confs) if h[i] >= min_h]:
        x1, y1, x2, y2 = xyxy[i]
        area = max(1e-6, (x2 - x1) * (y2 - y1))
        dup = False
        for j in keep:
            if cls[j] != cls[i]:
                continue
            X1, Y1, X2, Y2 = xyxy[j]
            iw, ih = max(0.0, min(x2, X2) - max(x1, X1)), max(0.0, min(y2, Y2) - max(y1, Y1))
            if iw * ih / area >= contain:
                dup = True
                break
        if not dup:
            keep.append(i)
    return keep


CAM_H, FX, CX, CY = 1.6, 640.0, 640.0, 360.0   # sensors.yaml: z 1.6 m, 1280x720, fov 90
ZONE = [30.0, 3.5]                               # set from args


def in_zone(b):
    """Foot point of a box -> (distance ahead, lateral) on flat ground; True if inside ZONE."""
    v = b[3] - CY
    if v <= 1.0:          # at or above the horizon: far away
        return False
    d = FX * CAM_H / v
    lat = ((b[0] + b[2]) / 2.0 - CX) * d / FX
    return d <= ZONE[0] and abs(lat) <= ZONE[1]


def score(frames, boxes_per_frame, dump=None, per_walker=None):
    """dump: None or (dir, prefix, max_images) -> frames with background FPs saved as jpg
    (red = background FP, green = GT visible box of the walker, yellow = other detections).
    per_walker: None or a dict filled with {carla_id: stats} (several walkers, S7).
    Returns totals over walkers; first = first detection distance of the lowest-id walker."""
    vis, hit, fp, zfp = 0, 0, 0, 0
    stats = {} if per_walker is None else per_walker
    stats['_gt_gaps'] = 0
    dumped = 0
    for (img, gt, ego), boxes in zip(frames, boxes_per_frame):
        walkers = sorted((a for a in gt.actors if a.type == 'walker'), key=lambda a: a.carla_id)
        if not walkers:
            continue
        for w in walkers:
            st = stats.setdefault(w.carla_id, dict(vis=0, hit=0, first=None, vis_tick=None,
                                                   vis_d=None, hit_tick=None))
            d = math.hypot(w.pose.position.x - ego.pose.position.x,
                           w.pose.position.y - ego.pose.position.y)
            vb = list(w.visible_bbox)
            matched = w.visible_pixels > 0 and any(same(b, vb) for b in boxes)
            if w.visible_pixels >= MIN_VIS_PX and d <= MAX_RANGE:
                vis += 1
                hit += matched
                st['vis'] += 1
                st['hit'] += matched
                if st['vis_tick'] is None:
                    st['vis_tick'], st['vis_d'] = gt.tick, d
                if matched and st['first'] is None:
                    st['first'], st['hit_tick'] = d, gt.tick
        wboxes = [list(a.visible_bbox) for a in walkers if a.visible_pixels > 0]
        segs = SEGS.get(gt.tick, [])
        wboxes += [b for b, _ in segs]
        stats['_gt_gaps'] += any(aid == 0 for _, aid in segs)
        unmatched = [b for b in boxes if not any(same(b, x) for x in wboxes)]
        bg = [b for b in unmatched if not any(iou(b, x) > 0.0 for x in wboxes)]
        fp += len(bg)
        zfp += sum(1 for b in bg if in_zone(b))
        if dump and bg and dumped < dump[2]:
            import cv2
            im = img.copy()
            for b in boxes:
                if b not in bg:
                    cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 255, 255), 1)
            for x in wboxes:
                cv2.rectangle(im, (int(x[0]), int(x[1])), (int(x[2]), int(x[3])), (0, 255, 0), 1)
            for b in bg:
                cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 0, 255), 2)
            os.makedirs(dump[0], exist_ok=True)
            cv2.imwrite(os.path.join(dump[0], f'{dump[1]}_t{gt.tick}.jpg'), im)
            dumped += 1
    first = next((st['first'] for _, st in sorted((k, v) for k, v in stats.items() if k != '_gt_gaps')
                  if st['vis']), None)
    return vis, hit, first, fp, zfp


def walker_lines(stats):
    """Per-walker summary lines (only when a bag has more than one walker that was visible)."""
    out = []
    if stats.get('_gt_gaps'):
        out.append(f'    GT gaps: {stats["_gt_gaps"]} ticks with a pedestrian segment not matched to an actor '
                   '(not counted as background FP, not in the recall denominator)')
    seen = [(i, st) for i, st in sorted((k, v) for k, v in stats.items() if k != '_gt_gaps') if st['vis']]
    if len(seen) < 2:
        return out
    for n, (i, st) in enumerate(seen, 1):
        line = (f'    walker {n} (id {i}): recall {st["hit"]}/{st["vis"]} = '
                f'{100.0 * st["hit"] / st["vis"]:5.1f}%  visible from {st["vis_d"]:.1f} m')
        if st['hit_tick'] is None:
            line += ', never detected'
        else:
            k = st['hit_tick'] - st['vis_tick']
            line += f', first det {st["first"]:.1f} m after {k} ticks ({k * 0.05:.2f} s)'
        out.append(line)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--models', nargs='+', required=True)
    ap.add_argument('--imgsz', type=int, default=1280)
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--iou', type=float, default=0.5)
    ap.add_argument('--min-h', type=float, default=15.0)
    ap.add_argument('--contain', type=float, default=0.7)
    ap.add_argument('--device', default='cuda:0')
    ap.add_argument('--no-half', action='store_true')
    ap.add_argument('--dump-fp', default=None,
                    help='folder: save frames with background false positives (per bag and model)')
    ap.add_argument('--dump-max', type=int, default=15, help='max saved frames per bag and model')
    ap.add_argument('--zone-dist', type=float, default=30.0, help='m ahead for zone FP')
    ap.add_argument('--zone-half-width', type=float, default=3.5, help='m left/right of lane center')
    ap.add_argument('--sweep', nargs='+', type=float, default=None,
                    help='score several confidence thresholds from one detection pass, e.g. '
                         '--sweep 0.1 0.2 0.3 0.4 0.5 0.6 0.7 (writes --csv)')
    ap.add_argument('--csv', default='eval_sweep.csv', help='output of --sweep')
    args = ap.parse_args()

    ZONE[0], ZONE[1] = args.zone_dist, args.zone_half_width
    import logging
    from ultralytics import YOLO
    from ultralytics.utils import LOGGER
    LOGGER.setLevel(logging.ERROR)

    models = []
    for mp in args.models:
        m = YOLO(os.path.expanduser(mp))
        ids = [i for i, n in m.names.items() if n == 'person']
        if not ids:
            sys.exit(f'{mp}: no "person" class')
        label = os.path.relpath(os.path.expanduser(mp), os.path.expanduser('~'))
        models.append((label, m, ids))

    bags = find_bags(args.bags)
    rows = []
    sweep_rows = []
    for bag in bags:
        name = os.path.basename(bag)
        frames = read_frames(bag)
        if not any(a.visible_pixels > 0 for _, gt, _ in frames for a in gt.actors):
            print(f'{name}: no GT visibility (recorded without gt:=true?) - skipped')
            continue
        for label, m, ids in models:
            raw = []   # per frame: (xyxy, conf, cls) at the lowest threshold
            lo = min(args.sweep) if args.sweep else args.conf
            for img, _, _ in frames:
                r = m.predict(img, imgsz=args.imgsz, conf=lo, iou=args.iou, classes=ids,
                              device=args.device, half=not args.no_half, verbose=False)[0]
                b = r.boxes
                if b is None or not len(b):
                    raw.append((np.zeros((0, 4)), np.zeros(0), np.zeros(0, int)))
                else:
                    raw.append((b.xyxy.cpu().numpy(), b.conf.cpu().numpy(), b.cls.cpu().numpy().astype(int)))

            def boxes_at(th):
                out = []
                for xyxy, cf, cl in raw:
                    k = cf >= th
                    xyxy_k, cf_k, cl_k = xyxy[k], cf[k], cl[k]
                    out.append([tuple(xyxy_k[i]) for i in
                                filter_boxes(xyxy_k, cf_k, cl_k, args.min_h, args.contain)])
                return out
            if args.sweep:
                for th in sorted(args.sweep):
                    stats = {}
                    v, h, f, fp, zfp = score(frames, boxes_at(th), per_walker=stats)
                    sweep_rows.append((name, label, th, v, h, f, fp, zfp))
                    print(f'{name:44s} {label:40s} conf {th:.2f} recall {h}/{v} = '
                          f'{100.0 * h / max(v, 1):5.1f}%  first {"-" if f is None else f"{f:.1f} m"}  '
                          f'background FP {fp} (zone {zfp})', flush=True)
                    for line in walker_lines(stats):
                        print(line, flush=True)
                continue
            per = boxes_at(args.conf)
            dump = None
            if args.dump_fp:
                mp = os.path.expanduser(label)
                tag = (os.path.basename(os.path.dirname(os.path.dirname(mp)))
                       if os.path.basename(os.path.dirname(mp)) == 'weights'
                       else os.path.splitext(os.path.basename(mp))[0])
                dump = (os.path.expanduser(args.dump_fp), f'{name}__{tag}', args.dump_max)
            stats = {}
            rows.append((name, label) + score(frames, per, dump, stats))
            v, h, f, fp, zfp = rows[-1][2:]
            print(f'{name:44s} {label:40s} recall {h}/{v} = {100.0 * h / max(v, 1):5.1f}%  '
                  f'first {"-" if f is None else f"{f:.1f} m"}  background FP {fp} (zone {zfp})',
                  flush=True)
            for line in walker_lines(stats):
                print(line, flush=True)

    if args.sweep:
        import csv
        with open(os.path.expanduser(args.csv), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['bag', 'model', 'conf', 'visible_ticks', 'hits', 'recall', 'first_det_m',
                        'background_fp', 'zone_fp'])
            for name, label, th, v, h, fd, fp, zfp in sweep_rows:
                w.writerow([name, label, th, v, h, round(h / max(v, 1), 4),
                            '' if fd is None else round(fd, 2), fp, zfp])
        print(f'\nsweep -> {args.csv}')
        print(f'{"model":40s} {"conf":>5s} {"recall (all bags)":>18s} {"background FP":>14s} '
              f'{"zone FP":>8s}')
        for label in dict.fromkeys(r[1] for r in sweep_rows):
            for th in sorted(args.sweep):
                rs = [r for r in sweep_rows if r[1] == label and r[2] == th]
                v, h = sum(r[3] for r in rs), sum(r[4] for r in rs)
                fp, zfp = sum(r[6] for r in rs), sum(r[7] for r in rs)
                print(f'{label[-40:]:40s} {th:5.2f} {100.0 * h / max(v, 1):17.1f}% {fp:14d} {zfp:8d}')
        return
    print('\n===== summary: recall (first detection, background FP / zone FP) =====')
    labels = [lb for lb, _, _ in models]
    print(f'{"bag":44s} ' + ' | '.join(f'{lb[-30:]:>30s}' for lb in labels))
    for name in dict.fromkeys(r[0] for r in rows):
        cells = []
        for lb in labels:
            r = next(x for x in rows if x[0] == name and x[1] == lb)
            v, h, f, fp, zfp = r[2:]
            cells.append(f'{100.0 * h / max(v, 1):5.1f}% ({"-" if f is None else f"{f:4.1f}m"}, '
                         f'{fp:3d}/{zfp:2d})'.rjust(30))
        print(f'{name:44s} ' + ' | '.join(cells))


if __name__ == '__main__':
    main()
