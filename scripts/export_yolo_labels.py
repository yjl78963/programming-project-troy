#!/usr/bin/env python3
"""Auto-labeling: rosbag (mcap) -> YOLO dataset (images + label txt + data.yaml).

Labels come from the ground-truth instance-segmentation camera (bridge gt:=true; same mount /
FOV as camera_front), paired with /ego/camera/front/image_raw of the same tick (header stamp).
Boxes cover the VISIBLE part of each object. Ground truth is used for training data and
evaluation only, never in the driving stack.

Two sources, chosen per bag:
  segments  /sim/gt/segments (bridge with projection matching, 2026-11-03 or later): every visible
            object, any number of them, classes person / bicycle / car / motorcycle / bus / truck
            (CARLA tags 12+13 / 19 / 14 / 18 / 16 / 15), including map-placed parked cars.
            Objects below --min-px / --min-h (and with --min-contrast, boxes too dark to see)
            are painted out with the surrounding mean colour (--fill gray: 114) so the model is
            not taught that they are background (unless they overlap a labeled box).
  actors    older bags (only /sim/gt/actors): person only; frames with a small visible walker or
            > 1 walker are skipped (single-walker semantic-tag rule).
Negatives (no labeled object): every --neg-every-th one is kept. Frames without an image (F1
camera drop) are skipped. Split: per bag (consecutive frames are nearly identical).

    python3 scripts/export_yolo_labels.py ~/pp_bags/20261104_epic --out ~/pp_datasets/v1 \\
        --val S5_night_rain --preview 20 [--classes person car]
    # train: yolo detect train data=~/pp_datasets/v1/data.yaml model=yolo11n.pt imgsz=1280
"""
import argparse
import datetime
import fnmatch
import os
import random
import subprocess
import sys

import numpy as np
import yaml

IMAGE_TOPIC = '/ego/camera/front/image_raw'
GT_TOPIC = '/sim/gt/actors'
SEG_TOPIC = '/sim/gt/segments'
CLASS_NAMES = ('person', 'bicycle', 'car', 'motorcycle', 'bus', 'truck')  # COCO order subset
TAG2NAME = {12: 'person', 13: 'person', 19: 'bicycle', 14: 'car', 18: 'motorcycle', 16: 'bus',
            15: 'truck'}
GRAY = 114
# COCO-80 ids for --coco-ids (keeps a COCO-pretrained head intact when fine-tuning)
COCO_ID = {'person': 0, 'bicycle': 1, 'car': 2, 'motorcycle': 3, 'bus': 5, 'truck': 7}
COCO_NAMES = ['person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat',
              'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat',
              'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe', 'backpack',
              'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee', 'skis', 'snowboard', 'sports ball',
              'kite', 'baseball bat', 'baseball glove', 'skateboard', 'surfboard', 'tennis racket',
              'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple',
              'sandwich', 'orange', 'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair',
              'couch', 'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
              'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
              'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear', 'hair drier',
              'toothbrush']
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


# ── pure helpers (unit-testable without ROS) ─────────────────────────────
def yolo_line(cls, box, w, h):
    """box = [x0, y0, x1, y1] inclusive pixel coords -> 'cls cx cy bw bh' normalized."""
    x0, y0, x1, y1 = (float(v) for v in box)
    x0, y0 = max(0.0, x0), max(0.0, y0)
    x1, y1 = min(w - 1.0, x1), min(h - 1.0, y1)
    bw, bh = x1 - x0 + 1.0, y1 - y0 + 1.0
    cx, cy = x0 + bw / 2.0, y0 + bh / 2.0
    return f'{cls} {cx / w:.6f} {cy / h:.6f} {bw / w:.6f} {bh / h:.6f}'


def classify_frame(actors, min_px, min_h):
    """actors: iterable with .type, .visible_pixels, .visible_bbox.
    Returns ('pos', [boxes]) | ('neg', []) | ('skip', reason)."""
    walkers = [a for a in actors if a.type == 'walker']
    if len(walkers) > 1:
        return 'skip', 'multi_walker'
    boxes = []
    for a in walkers:
        if a.visible_pixels <= 0:
            continue
        b = [float(v) for v in a.visible_bbox]
        if a.visible_pixels < min_px or (b[3] - b[1] + 1.0) < min_h:
            return 'skip', 'small'
        boxes.append(b)
    return ('pos', boxes) if boxes else ('neg', [])


def classify_segments(segs, cls_id, min_px, min_h):
    """segs: iterable with .semantic_tag, .pixels, .bbox. cls_id: {name: id} of selected classes.
    Returns (kind 'pos'|'neg', [(cls, box)], [ignore boxes])."""
    boxes, small = [], []
    for sg in segs:
        name = TAG2NAME.get(sg.semantic_tag)
        if name not in cls_id:
            continue
        b = [float(v) for v in sg.bbox]
        if sg.pixels < min_px or (b[3] - b[1] + 1.0) < min_h:
            small.append(b)
        else:
            boxes.append((cls_id[name], b))
    ignore = [b for b in small if not any(_overlap(b, x) for _, x in boxes)]
    return ('pos' if boxes else 'neg'), boxes, ignore


def low_contrast(gray, b, min_std):
    """True if the box region is too flat to show anything (e.g. a walker in an unlit area)."""
    x0, y0, x1, y1 = (int(round(v)) for v in b)
    patch = gray[max(0, y0):y1 + 1, max(0, x0):x1 + 1]
    return patch.size == 0 or float(patch.std()) < min_std


def _overlap(a, b):
    return a[0] <= b[2] and b[0] <= a[2] and a[1] <= b[3] and b[1] <= a[3]


def image_to_bgr(msg):
    if msg.encoding not in ('bgr8', 'rgb8'):
        raise ValueError(f'unsupported image encoding {msg.encoding}')
    a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    a = a[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return a[:, :, ::-1] if msg.encoding == 'rgb8' else a


# ── bag reading ──────────────────────────────────────────────────────────
def read_bag(path):
    """Yields (stamp_key, image, actors, segments) per tick in stamp order (None if missing).
    The first item yielded is a bool: True if the bag has /sim/gt/segments."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta_file = os.path.join(path, 'metadata.yaml')
    with open(meta_file) as f:
        storage = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for t in (IMAGE_TOPIC, GT_TOPIC):
        if t not in types:
            raise RuntimeError(f'{path}: topic {t} not in the bag')
    topics = [IMAGE_TOPIC, GT_TOPIC] + ([SEG_TOPIC] if SEG_TOPIC in types else [])
    yield SEG_TOPIC in types
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    cls = {t: get_message(types[t]) for t in topics}
    slot = {t: i for i, t in enumerate(topics)}
    frames = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        m = deserialize_message(data, cls[topic])
        k = (m.header.stamp.sec, m.header.stamp.nanosec)
        frames.setdefault(k, [None, None, None])[slot[topic]] = m
    for k in sorted(frames):
        yield (k, *frames[k])


def find_bags(paths):
    """Bag dirs from the arguments: a bag dir itself, or a folder containing bag dirs."""
    bags, bad = [], []
    for p in paths:
        p = os.path.abspath(os.path.expanduser(p.rstrip('/')))
        if os.path.isfile(os.path.join(p, 'metadata.yaml')):
            bags.append(p)
        elif os.path.isdir(p):
            found = sorted(os.path.join(p, d) for d in os.listdir(p)
                           if os.path.isfile(os.path.join(p, d, 'metadata.yaml')))
            if found:
                bags += found
            else:
                bad.append(f'{p} (folder without bags)')
        else:
            bad.append(f'{p} (not found)')
    if bad:
        sys.exit('no bag at:\n  ' + '\n  '.join(bad) +
                 '\nfind bags with: find ~ -name metadata.yaml 2>/dev/null')
    return bags


def git(*a):
    try:
        return subprocess.check_output(['git', '-C', REPO, *a], text=True,
                                       stderr=subprocess.DEVNULL).strip()
    except Exception:  # noqa: BLE001
        return 'unknown'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bags', nargs='+', help='bag directories (with metadata.yaml) or folders of bags')
    ap.add_argument('--out', required=True, help='dataset directory (created)')
    ap.add_argument('--val', nargs='*', default=[],
                    help='bags whose name contains one of these strings (or glob) go to val')
    ap.add_argument('--classes', nargs='+', default=list(CLASS_NAMES), choices=CLASS_NAMES,
                    help='classes to label (ids follow this order)')
    ap.add_argument('--coco-ids', action='store_true',
                    help='write COCO-80 class ids/names (fine-tune a COCO model without a new head)')
    ap.add_argument('--min-contrast', type=float, default=0.0,
                    help='grayscale std inside a box below this -> not labeled, grayed (dark scenes); 0 = off')
    ap.add_argument('--fill', choices=('mean', 'gray'), default='mean',
                    help='how ignored objects are painted out: surrounding mean colour or gray 114')
    ap.add_argument('--min-px', type=int, default=40, help='min visible pixels (probe MIN_VIS_PX)')
    ap.add_argument('--min-h', type=float, default=10.0, help='min visible box height (px)')
    ap.add_argument('--neg-every', type=int, default=5, help='keep every N-th negative frame (0 = none)')
    ap.add_argument('--every', type=int, default=1, help='keep every N-th positive frame')
    ap.add_argument('--jpg-quality', type=int, default=95)
    ap.add_argument('--preview', type=int, default=0, help='draw boxes on N random positives -> preview/')
    ap.add_argument('--force', action='store_true', help='write into an existing --out')
    args = ap.parse_args()

    import cv2  # opencv (comes with ultralytics)

    bags = find_bags(args.bags)
    print(f'{len(bags)} bag(s): ' + ', '.join(os.path.basename(b) for b in bags))

    out = os.path.abspath(os.path.expanduser(args.out))
    if os.path.exists(out) and os.listdir(out) and not args.force:
        sys.exit(f'{out} is not empty (use --force to add to it)')
    for s in ('train', 'val'):
        os.makedirs(os.path.join(out, 'images', s), exist_ok=True)
        os.makedirs(os.path.join(out, 'labels', s), exist_ok=True)

    names = [c for c in CLASS_NAMES if c in args.classes]
    cls_id = {n: i for i, n in enumerate(names)}
    out_names = names
    if args.coco_ids:
        cls_id = {n: COCO_ID[n] for n in names}
        out_names = COCO_NAMES

    def is_val(name):
        return any(p in name or fnmatch.fnmatch(name, p) for p in args.val)

    stats = {}
    previews = []
    for bag in bags:
        name = os.path.basename(bag)
        split = 'val' if is_val(name) else 'train'
        st = dict(split=split, source='', ticks=0, no_image=0, no_gt=0, pos=0, neg=0, neg_dropped=0,
                  skip_small=0, skip_multi_walker=0, pos_dropped=0, boxes=0, ignored=0, dark=0,
                  per_class={n: 0 for n in names}, gt_seen=False)
        n_pos = n_neg = 0
        it = read_bag(bag)
        seg_mode = next(it)
        st['source'] = 'segments' if seg_mode else 'actors'
        if not seg_mode and 'person' not in cls_id:
            print(f'WARNING {name}: old bag (person labels only) but person not in --classes',
                  file=sys.stderr)
        for (sec, nsec), img, gt, seg in it:
            st['ticks'] += 1
            if img is None:
                st['no_image'] += 1
                continue
            ignore = []
            if seg_mode:
                if seg is None:
                    st['no_gt'] += 1
                    continue
                if seg.segments:
                    st['gt_seen'] = True
                kind, val, ignore = classify_segments(seg.segments, cls_id, args.min_px, args.min_h)
                tick = seg.tick
            else:
                if gt is None:
                    st['no_gt'] += 1
                    continue
                if any(a.visible_pixels > 0 for a in gt.actors):
                    st['gt_seen'] = True
                kind, val = classify_frame(gt.actors, args.min_px, args.min_h)
                if kind == 'skip':
                    st[f'skip_{val}'] += 1
                    continue
                val = [(cls_id['person'], b) for b in val] if 'person' in cls_id else []
                kind = 'pos' if val else 'neg'
                tick = gt.tick
            if kind == 'pos':
                n_pos += 1
                if (n_pos - 1) % max(1, args.every):
                    st['pos_dropped'] += 1
                    continue
            else:
                n_neg += 1
                if args.neg_every <= 0 or (n_neg - 1) % args.neg_every:
                    st['neg_dropped'] += 1
                    continue
            stem = f'{name}_t{tick}'
            bgr = image_to_bgr(img)
            if args.min_contrast > 0 and val:
                g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                dark = [b for _, b in val if low_contrast(g, b, args.min_contrast)]
                if dark:
                    val = [(c, b) for c, b in val if not low_contrast(g, b, args.min_contrast)]
                    ignore = list(ignore) + [b for b in dark if not any(_overlap(b, x) for _, x in val)]
                    st['dark'] += len(dark)
                    if not val:
                        kind = 'neg'

            if ignore:
                bgr = bgr.copy()
                for b in ignore:
                    x0, y0, x1, y1 = int(b[0]), int(b[1]), int(b[2]) + 1, int(b[3]) + 1
                    if args.fill == 'gray':
                        bgr[y0:y1, x0:x1] = GRAY
                    else:  # mean colour of a ring around the box: blends in at night too
                        m = 4
                        ring = bgr[max(0, y0 - m):y1 + m, max(0, x0 - m):x1 + m].reshape(-1, 3)
                        bgr[y0:y1, x0:x1] = ring.mean(axis=0).astype(np.uint8) if ring.size else GRAY
                st['ignored'] += len(ignore)
            cv2.imwrite(os.path.join(out, 'images', split, stem + '.jpg'), bgr,
                        [cv2.IMWRITE_JPEG_QUALITY, args.jpg_quality])
            lines = [yolo_line(c, b, img.width, img.height) for c, b in val]
            for c, _ in val:
                st['per_class'][out_names[c]] += 1
            with open(os.path.join(out, 'labels', split, stem + '.txt'), 'w') as f:
                f.write('\n'.join(lines) + ('\n' if lines else ''))
            st[kind] += 1
            st['boxes'] += len(lines)
            if kind == 'pos':
                previews.append((split, stem, val))
        if not st['gt_seen']:
            print(f'WARNING {name}: no visible_pixels > 0 in any tick -> recorded without gt:=true? '
                  f'(all frames became negatives)', file=sys.stderr)
        stats[name] = st
        pc = ', '.join(f'{k} {v}' for k, v in st['per_class'].items() if v)
        print(f'{name} [{split}, {st["source"]}]: ticks {st["ticks"]}, positives {st["pos"]} '
              f'({st["boxes"]} boxes: {pc or "-"}), negatives {st["neg"]} (+{st["neg_dropped"]} '
              f'dropped), small ignored {st["ignored"]}, dark {st["dark"]}, skipped small {st["skip_small"]} / '
              f'multi-walker {st["skip_multi_walker"]}, no image {st["no_image"]}')

    if args.preview and previews:
        pdir = os.path.join(out, 'preview')
        os.makedirs(pdir, exist_ok=True)
        random.Random(0).shuffle(previews)
        colors = [(0, 255, 0), (255, 255, 0), (0, 165, 255), (255, 0, 255), (0, 0, 255), (255, 0, 0)]
        for split, stem, boxes in previews[:args.preview]:
            im = cv2.imread(os.path.join(out, 'images', split, stem + '.jpg'))
            for c, b in boxes:
                p0, p1 = (int(b[0]), int(b[1])), (int(b[2]), int(b[3]))
                cv2.rectangle(im, p0, p1, colors[c % len(colors)], 2)
                cv2.putText(im, out_names[c], (p0[0], max(10, p0[1] - 3)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.4, colors[c % len(colors)], 1)
            cv2.imwrite(os.path.join(pdir, stem + '.jpg'), im)
        print(f'preview: {min(args.preview, len(previews))} images in {pdir}')

    n_val = sum(s['pos'] + s['neg'] for s in stats.values() if s['split'] == 'val')
    data = {'path': out, 'train': 'images/train', 'val': 'images/val' if n_val else 'images/train',
            'names': {i: n for i, n in enumerate(out_names)}}
    with open(os.path.join(out, 'data.yaml'), 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    if not n_val:
        print('WARNING: no val bags (--val) -> data.yaml val = train (scores will be optimistic)',
              file=sys.stderr)
    meta = {
        'created': datetime.datetime.now().isoformat(timespec='seconds'),
        'git_commit': git('rev-parse', 'HEAD'),
        'args': {k: v for k, v in vars(args).items() if k != 'bags'},
        'classes': names,
        'note': 'segments bags: all selected classes; actors (old) bags: person only',
        'bags': stats,
    }
    with open(os.path.join(out, 'export_meta.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False, allow_unicode=True)
    tot = {k: sum(s[k] for s in stats.values()) for k in ('pos', 'neg', 'boxes')}
    pc = {n: sum(s['per_class'].get(n, 0) for s in stats.values()) for n in names}
    print(f'done: {tot["pos"]} positive + {tot["neg"]} negative images, {tot["boxes"]} boxes '
          f'({", ".join(f"{k} {v}" for k, v in pc.items())}) -> {out}')


if __name__ == '__main__':
    main()
