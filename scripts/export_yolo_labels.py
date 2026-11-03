#!/usr/bin/env python3
"""Auto-labeling: rosbag (mcap) -> YOLO dataset (images + label txt + data.yaml).

Labels come from the ground-truth visibility in /sim/gt/actors (bridge gt:=true: instance-
segmentation camera with the same mount / FOV as camera_front). The box is the VISIBLE part of
the actor (visible_bbox), paired with /ego/camera/front/image_raw of the same tick (header stamp).
Ground truth is used for training data and evaluation only, never in the driving stack.

Classes: person only for now. Vehicle visibility is not matched to actor ids yet (CARLA 0.9.15
instance id != actor id; TODO: 3D->2D projection matching), so vehicles get no labels.
Re-export from the bags once that is done (the bags are the source of truth).

Frame rules
  - positive: every visible walker has visible_pixels >= --min-px and box height >= --min-h
  - skipped (ambiguous): a walker is visible but below those thresholds (an unlabeled small
    person would teach the model "this is background"), or > 1 walker in the scene (the bridge
    matches walker visibility by semantic tag, valid for a single walker only)
  - negative (no visible walker): every --neg-every-th one is kept
  - frames without an image (F1 camera drop) are skipped
Split: per bag (consecutive frames are nearly identical, a per-frame split would leak).

    python3 scripts/export_yolo_labels.py ~/pp_bags/20261104_* --out ~/pp_datasets/v1 \\
        --val S5_night_rain --preview 20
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
CLASSES = {'person': 0}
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


def image_to_bgr(msg):
    if msg.encoding not in ('bgr8', 'rgb8'):
        raise ValueError(f'unsupported image encoding {msg.encoding}')
    a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    a = a[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return a[:, :, ::-1] if msg.encoding == 'rgb8' else a


# ── bag reading ──────────────────────────────────────────────────────────
def read_bag(path):
    """Yields (stamp_key, image_msg or None, actors_msg or None) per tick, in stamp order."""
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
    reader.set_filter(rosbag2_py.StorageFilter(topics=[IMAGE_TOPIC, GT_TOPIC]))
    cls = {t: get_message(types[t]) for t in (IMAGE_TOPIC, GT_TOPIC)}
    frames = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        m = deserialize_message(data, cls[topic])
        k = (m.header.stamp.sec, m.header.stamp.nanosec)
        frames.setdefault(k, [None, None])[0 if topic == IMAGE_TOPIC else 1] = m
    for k in sorted(frames):
        yield k, frames[k][0], frames[k][1]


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

    def is_val(name):
        return any(p in name or fnmatch.fnmatch(name, p) for p in args.val)

    stats = {}
    previews = []
    for bag in bags:
        name = os.path.basename(bag)
        split = 'val' if is_val(name) else 'train'
        st = dict(split=split, ticks=0, no_image=0, no_gt=0, pos=0, neg=0, neg_dropped=0,
                  skip_small=0, skip_multi_walker=0, pos_dropped=0, boxes=0, gt_seen=False)
        n_pos = n_neg = 0
        for (sec, nsec), img, gt in read_bag(bag):
            st['ticks'] += 1
            if img is None:
                st['no_image'] += 1
                continue
            if gt is None:
                st['no_gt'] += 1
                continue
            if any(a.visible_pixels > 0 for a in gt.actors):
                st['gt_seen'] = True
            kind, val = classify_frame(gt.actors, args.min_px, args.min_h)
            if kind == 'skip':
                st[f'skip_{val}'] += 1
                continue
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
            stem = f'{name}_t{gt.tick}'
            bgr = image_to_bgr(img)
            cv2.imwrite(os.path.join(out, 'images', split, stem + '.jpg'), bgr,
                        [cv2.IMWRITE_JPEG_QUALITY, args.jpg_quality])
            lines = [yolo_line(CLASSES['person'], b, img.width, img.height) for b in val]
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
        print(f'{name} [{split}]: ticks {st["ticks"]}, positives {st["pos"]} ({st["boxes"]} boxes), '
              f'negatives {st["neg"]} (+{st["neg_dropped"]} dropped), skipped small '
              f'{st["skip_small"]} / multi-walker {st["skip_multi_walker"]}, no image {st["no_image"]}')

    if args.preview and previews:
        pdir = os.path.join(out, 'preview')
        os.makedirs(pdir, exist_ok=True)
        random.Random(0).shuffle(previews)
        for split, stem, boxes in previews[:args.preview]:
            im = cv2.imread(os.path.join(out, 'images', split, stem + '.jpg'))
            for b in boxes:
                cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 255, 0), 2)
            cv2.imwrite(os.path.join(pdir, stem + '.jpg'), im)
        print(f'preview: {min(args.preview, len(previews))} images in {pdir}')

    n_val = sum(s['pos'] + s['neg'] for s in stats.values() if s['split'] == 'val')
    data = {'path': out, 'train': 'images/train', 'val': 'images/val' if n_val else 'images/train',
            'names': {v: k for k, v in CLASSES.items()}}
    with open(os.path.join(out, 'data.yaml'), 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    if not n_val:
        print('WARNING: no val bags (--val) -> data.yaml val = train (scores will be optimistic)',
              file=sys.stderr)
    meta = {
        'created': datetime.datetime.now().isoformat(timespec='seconds'),
        'git_commit': git('rev-parse', 'HEAD'),
        'args': {k: v for k, v in vars(args).items() if k != 'bags'},
        'classes': CLASSES,
        'note': 'person only; vehicles unlabeled until GT projection matching (TODO)',
        'bags': stats,
    }
    with open(os.path.join(out, 'export_meta.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False, allow_unicode=True)
    tot = {k: sum(s[k] for s in stats.values()) for k in ('pos', 'neg', 'boxes')}
    print(f'done: {tot["pos"]} positive + {tot["neg"]} negative images, {tot["boxes"]} boxes -> {out}')


if __name__ == '__main__':
    main()
