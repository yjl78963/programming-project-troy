#!/usr/bin/env python3
"""Side-by-side demo video from two closed-loop recordings (e.g. proposed vs fixed slow).

Each panel: /perception/debug_image (camera + detector boxes) + an info bar from the integ_watch CSV
(speed, target, risk reason, supervisor reason, GT distance to the child). The two runs are aligned
on the pedestrian_trigger event, so the child starts walking at the same moment in both panels.
Scenarios without a child (S3) can be aligned on route position instead: --align-s 45 puts the
first tick with route_s >= 45 m of each run at t = 0. A collision event turns the panel border red.

    python3 scripts/make_demo_video.py \
        --left  ~/pp_runs/integ/video_s2_d45_prop_det --left-csv  ~/pp_runs/integ/video_s2_d45_prop.csv \
        --left-label "PROPOSED: occlusion-aware" \
        --right ~/pp_runs/integ/video_s2_d45_slow_det --right-csv ~/pp_runs/integ/video_s2_d45_slow.csv \
        --right-label "BASELINE B: fixed slow 2 m/s" \
        --out ~/pp_runs/integ/demo_s2_d45.mp4

    # S3 (no child): align on route s, e.g. creep on vs off in front of the van
    python3 scripts/make_demo_video.py --align-s 45 --before 4 --after 20 \
        --left  ~/pp_runs/integ/video_s3_creep_c322_det   --left-csv  ~/pp_runs/integ/video_s3_creep_c322.csv \
        --right ~/pp_runs/integ/video_s3_nocreep_c322_det --right-csv ~/pp_runs/integ/video_s3_nocreep_c322.csv \
        --out ~/pp_runs/integ/demo_s3_creep.mp4

Needs ROS 2 Humble (rosbag2_py, pp_msgs sourced), OpenCV, numpy. Text is ASCII (cv2.putText).
"""
import argparse
import csv
import os
import shutil
import subprocess

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

DT = 0.05


def reader(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.expanduser(bag), storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic]))


def stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class Run:
    def __init__(self, bag, csv_path, label, before, after, scale, align_s=None):
        self.label = label
        self.rows = {int(r['tick']): r for r in csv.DictReader(open(os.path.expanduser(csv_path)))}
        self.tick_of, self.events = {}, []
        for topic, m in reader(bag, ['/ego/state', '/sim/events']):
            if topic == '/ego/state':
                self.tick_of[stamp(m)] = m.tick
            else:
                self.events.append((m.tick, m.event, m.detail))
        if align_s is None:
            trig = [t for t, e, _ in self.events if e == 'pedestrian_trigger']
            if not trig:
                raise SystemExit(f'{bag}: no pedestrian_trigger event (use --align-s for S3)')
            self.trigger = trig[0]
        else:
            past = [t for t, r in sorted(self.rows.items())
                    if r.get('route_s') not in (None, '', 'nan') and float(r['route_s']) >= align_s]
            if not past:
                raise SystemExit(f'{csv_path}: route_s never reaches {align_s} m')
            self.trigger = past[0]
        self.collision = min((t for t, e, _ in self.events if e == 'collision'), default=None)
        lo, hi = self.trigger - round(before / DT), self.trigger + round(after / DT)
        self.frames = {}
        for _, m in reader(bag, ['/perception/debug_image']):
            tick = self.tick_of.get(stamp(m))
            if tick is None or not lo <= tick <= hi:
                continue
            img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
            img = img.reshape(m.height, m.width, 3)
            if m.encoding == 'rgb8':
                img = img[:, :, ::-1]
            self.frames[tick] = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        self.last = None
        self.anchor = 'child start' if align_s is None else f's = {align_s:g} m'
        print(f'{label}: anchor ({self.anchor}) tick {self.trigger}, collision {self.collision}, '
              f'{len(self.frames)} frames in window')

    def panel(self, k, bar_h):
        tick = self.trigger + k
        img = self.frames.get(tick)
        if img is None:
            img = self.last
        if img is None:
            img = np.zeros_like(next(iter(self.frames.values())))
        self.last = img
        h, w = img.shape[:2]
        bar = np.full((bar_h, w, 3), 30, np.uint8)
        r = self.rows.get(tick, {})
        f = lambda key, nd=2: (f'{float(r[key]):.{nd}f}' if r.get(key) not in (None, '', 'nan') else '-')
        em = r.get('target_em') in ('1', 'True', 'true')
        lines = [
            (self.label, (255, 255, 255)),
            (f't = {k * DT:+.2f} s from {self.anchor}    speed {f("ego_speed")} m/s    '
             f'target {f("target_v")} m/s' + ('  EMERGENCY' if em else ''),
             (80, 80, 255) if em else (220, 220, 220)),
            (f'risk: {r.get("risk_reason") or "-"}    supervisor: {r.get("mode_reason") or "-"}',
             (200, 200, 200)),
            (f'child (GT): {f("gt_child_dist")} m, {r.get("gt_child_px") or "-"} px visible    '
             f'route s {f("route_s", 1)} m', (200, 200, 200)),
        ]
        for i, (text, color) in enumerate(lines):
            cv2.putText(bar, text, (10, 24 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX,
                        0.62 if i == 0 else 0.5, color, 2 if i == 0 else 1, cv2.LINE_AA)
        out = np.vstack([img, bar])
        hit = self.collision is not None and tick >= self.collision
        if hit:
            cv2.rectangle(out, (0, 0), (w - 1, out.shape[0] - 1), (0, 0, 255), 10)
            cv2.putText(out, 'COLLISION', (w // 2 - 120, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.6,
                        (0, 0, 255), 4, cv2.LINE_AA)
        return out


def main():
    ap = argparse.ArgumentParser()
    for side in ('left', 'right'):
        ap.add_argument(f'--{side}', required=True, help='bag folder (mcap) with /perception/debug_image')
        ap.add_argument(f'--{side}-csv', required=True, help='integ_watch CSV of the same run')
        ap.add_argument(f'--{side}-label', default=side)
    ap.add_argument('--out', required=True)
    ap.add_argument('--before', type=float, default=8.0, help='s before the anchor (child start)')
    ap.add_argument('--after', type=float, default=8.0, help='s after the anchor (child start)')
    ap.add_argument('--align-s', type=float, default=None,
                    help='align on the first tick with route_s >= this [m] instead of pedestrian_trigger')
    ap.add_argument('--scale', type=float, default=0.5, help='image scale (1280x720 -> 640x360)')
    ap.add_argument('--speed', type=float, default=1.0, help='playback speed (1 = real time)')
    a = ap.parse_args()
    runs = [Run(a.left, a.left_csv, a.left_label, a.before, a.after, a.scale, a.align_s),
            Run(a.right, a.right_csv, a.right_label, a.before, a.after, a.scale, a.align_s)]
    out = os.path.expanduser(a.out)
    raw = out + '.mp4v.mp4'
    first = np.hstack([r.panel(-round(a.before / DT), 110) for r in runs])
    writer = cv2.VideoWriter(raw, cv2.VideoWriter_fourcc(*'mp4v'), 20.0 * a.speed,
                             (first.shape[1], first.shape[0]))
    for k in range(-round(a.before / DT), round(a.after / DT) + 1):
        frame = np.hstack([r.panel(k, 110) for r in runs])
        cv2.line(frame, (frame.shape[1] // 2, 0), (frame.shape[1] // 2, frame.shape[0]), (0, 0, 0), 3)
        writer.write(frame)
    writer.release()
    if shutil.which('ffmpeg'):  # H.264 plays everywhere (PowerPoint, browsers)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', raw, '-c:v', 'libx264',
                        '-preset', 'veryfast', '-crf', '20', '-pix_fmt', 'yuv420p', out], check=True)
        os.remove(raw)
    else:
        os.replace(raw, out)
        print('ffmpeg not found: mp4v codec (may not play in PowerPoint)')
    print('video:', out)


if __name__ == '__main__':
    main()
