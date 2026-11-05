#!/usr/bin/env python3
"""LiDAR points on the pedestrian per tick (evaluation only: uses ground truth).

Counts /ego/lidar/points that fall on the first walker in /sim/gt/actors (same body test as
scripts/probe_detection.py: radius 0.45 m around the walker center, between 0.15 m above its
feet and 0.1 m above its head). No detector needed. Used to compare LiDAR channel counts.

    python3 scripts/lidar_hits.py --csv ~/pp_runs/lidar32.csv     # during a run or bag playback
    # Ctrl+C after the run ends -> summary by distance bin
"""
import argparse
import csv
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

from pp_msgs.msg import ActorArray, EgoState

QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
LIDAR_Z = 2.0      # lidar_top z in base_link (sensors.yaml)
BODY_R = 0.45      # m
BINS = (30, 25, 20, 16, 14, 12, 10, 8, 6, 4, 0)   # m, distance bin edges (far -> near)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LidarHits(Node):
    def __init__(self, csv_path):
        super().__init__('lidar_hits')
        self.ego, self.gt, self.pts, self.stamp_tick = {}, {}, {}, {}
        self.rows = []
        self.csv_path = csv_path
        self.create_subscription(EgoState, '/ego/state', self.on_ego, QOS)
        self.create_subscription(ActorArray, '/sim/gt/actors', lambda m: self.put(self.gt, m.tick, m), QOS)
        self.create_subscription(PointCloud2, '/ego/lidar/points', self.on_points, QOS)

    def on_ego(self, m):
        k = (m.header.stamp.sec, m.header.stamp.nanosec)
        self.stamp_tick[k] = m.tick
        self.put(self.ego, m.tick, m)
        if k in self.pts:
            self.put(self.pts, m.tick, self.pts.pop(k))

    def on_points(self, m):
        k = (m.header.stamp.sec, m.header.stamp.nanosec)
        arr = np.frombuffer(m.data, dtype=np.float32).reshape(-1, 4)[:, :3].copy()
        if k in self.stamp_tick:
            self.put(self.pts, self.stamp_tick[k], arr)
        else:
            self.pts[k] = arr

    def put(self, d, tick, m):
        d[tick] = m
        if all(tick in dd for dd in (self.ego, self.gt, self.pts)):
            self.evaluate(tick, self.ego.pop(tick), self.gt.pop(tick), self.pts.pop(tick))
        for dd in (self.ego, self.gt, self.pts):
            for k in [k for k in dd if isinstance(k, int) and k < tick - 40]:
                del dd[k]

    def evaluate(self, tick, ego, gt, pts):
        walkers = [a for a in gt.actors if a.type == 'walker']
        if not walkers:
            return
        w = walkers[0]
        yaw = yaw_of(ego.pose.orientation)
        dx = w.pose.position.x - ego.pose.position.x
        dy = w.pose.position.y - ego.pose.position.y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        wz = w.pose.position.z - ego.pose.position.z
        px, py, pz = pts[:, 0], pts[:, 1], pts[:, 2] + LIDAR_Z
        on_body = ((px - lx) ** 2 + (py - ly) ** 2 < BODY_R ** 2) & \
                  (pz > wz + 0.15) & (pz < wz + w.size.z + 0.1)
        nhit = int(on_body.sum())
        dist = math.hypot(lx, ly)
        self.rows.append((tick, round(dist, 2), nhit, int(w.visible_pixels), len(pts), round(lx, 2)))
        if dist < 32 and lx > 0:
            self.get_logger().info(f'tick {tick}: GT {dist:5.1f} m  lidar_hits={nhit:3d}  '
                                   f'vis_px={w.visible_pixels:5d}  scan_pts={len(pts)}')

    def summary(self):
        if self.csv_path and self.rows:
            os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)), exist_ok=True)
            with open(self.csv_path, 'w', newline='') as f:
                wr = csv.writer(f)
                wr.writerow(['tick', 'dist_m', 'lidar_hits', 'visible_pixels', 'scan_points', 'ahead_x_m'])
                wr.writerows(self.rows)
        print('\n===== LiDAR hits on the pedestrian =====')
        print(f'ticks: {len(self.rows)}, mean scan points: '
              f'{np.mean([r[4] for r in self.rows]) if self.rows else 0:.0f}')
        ahead = [r for r in self.rows if r[5] > 0]     # pedestrian in front of the ego only
        print('distance bin (ahead)   ticks  hits min / mean / max')
        for far, near in zip(BINS[:-1], BINS[1:]):
            hs = [r[2] for r in ahead if near <= r[1] < far]
            if hs:
                print(f'  {near:2d}-{far:2d} m           {len(hs):5d}   {min(hs):4d} / {np.mean(hs):5.1f} / {max(hs):4d}')
        first = next((r for r in sorted(ahead, key=lambda r: -r[1]) if r[2] >= 5), None)
        if first:
            print(f'farthest tick ahead with >= 5 hits: {first[1]:.1f} m')
        if self.csv_path:
            print(f'csv: {self.csv_path}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', default='', help='per-tick output (tick, dist, hits, visible px, scan points)')
    args = ap.parse_args()
    rclpy.init()
    node = LidarHits(args.csv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
