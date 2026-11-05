#!/usr/bin/env python3
"""Latency of detector models (PyTorch .pt, TensorRT .engine, ...) on the same images.

Same predict call as the detection node / eval_detector.py (imgsz, conf, person class, FP16).
Reports per-image wall time and Ultralytics' preprocess / inference / postprocess split.

    python3 scripts/bench_detector.py --models m.pt m_fp16.engine m_int8.engine \
        --images ~/pp_datasets/c3_coco/images/val --n 300 --csv ~/pp_runs/bench.csv
Engines are GPU-specific: build and time them on the GPU that will run them (lab 2080 Ti for the
demo). Numbers from another GPU are only comparisons between formats.
"""
import argparse
import csv
import glob
import os
import statistics
import time


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p / 100.0 * (len(xs) - 1))))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--models', nargs='+', required=True)
    ap.add_argument('--images', required=True, help='folder of .jpg/.png (e.g. a dataset val split)')
    ap.add_argument('--n', type=int, default=300, help='timed images (cycled if fewer)')
    ap.add_argument('--warmup', type=int, default=30)
    ap.add_argument('--imgsz', type=int, default=1280)
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--device', default='cuda:0')
    ap.add_argument('--no-half', action='store_true')
    ap.add_argument('--csv', default='')
    args = ap.parse_args()

    import cv2
    import torch
    from ultralytics import YOLO

    files = sorted(glob.glob(os.path.join(os.path.expanduser(args.images), '*.jpg')) +
                   glob.glob(os.path.join(os.path.expanduser(args.images), '*.png')))
    if not files:
        raise SystemExit(f'no images in {args.images}')
    imgs = [cv2.imread(f) for f in files[:min(len(files), args.n)]]
    print(f'{len(imgs)} images ({imgs[0].shape[1]}x{imgs[0].shape[0]}), GPU {torch.cuda.get_device_name(0)}')
    rows = []
    for mp in args.models:
        m = YOLO(os.path.expanduser(mp), task='detect')
        kw = dict(imgsz=args.imgsz, conf=args.conf, classes=[0], device=args.device,
                  half=not args.no_half, verbose=False)
        for i in range(args.warmup):
            m.predict(imgs[i % len(imgs)], **kw)
        wall, pre, inf, post = [], [], [], []
        for i in range(args.n):
            if torch.cuda.is_available():
                torch.cuda.synchronize()
            t0 = time.perf_counter()
            r = m.predict(imgs[i % len(imgs)], **kw)[0]
            if torch.cuda.is_available():
                torch.cuda.synchronize()
            wall.append((time.perf_counter() - t0) * 1000.0)
            pre.append(r.speed['preprocess'])
            inf.append(r.speed['inference'])
            post.append(r.speed['postprocess'])
        row = dict(model=mp, size_mb=round(os.path.getsize(os.path.expanduser(mp)) / 1e6, 1),
                   wall_mean=round(statistics.mean(wall), 2), wall_p50=round(pct(wall, 50), 2),
                   wall_p95=round(pct(wall, 95), 2), infer_mean=round(statistics.mean(inf), 2),
                   pre_mean=round(statistics.mean(pre), 2), post_mean=round(statistics.mean(post), 2))
        rows.append(row)
        print(f'{mp:55s} {row["size_mb"]:6.1f} MB  wall mean {row["wall_mean"]:6.2f} / p50 {row["wall_p50"]:6.2f} / '
              f'p95 {row["wall_p95"]:6.2f} ms   (pre {row["pre_mean"]:.2f}, infer {row["infer_mean"]:.2f}, '
              f'post {row["post_mean"]:.2f})', flush=True)
    if args.csv:
        with open(os.path.expanduser(args.csv), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print('csv:', args.csv)


if __name__ == '__main__':
    main()
