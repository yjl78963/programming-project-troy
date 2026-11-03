#!/usr/bin/env python3
"""Evaluation probe (uses ground truth -> evaluation only, never feed into control).

Per tick: ground-truth distance from base_link to the pedestrian, whether it is VISIBLE in the
camera, and the person detections from YOLO.
  - visibility: /sim/gt/actors visible_pixels (instance-segmentation camera, run with gt:=true).
    Bags without it fall back to a LiDAR proxy (points hitting the body).
  - hit: a person box overlapping the pedestrian's visible box (IoU >= 0.3; LiDAR mode: any box)
  - false positive: a person box not overlapping any pedestrian (GT mode only)
Summary = recall over visible ticks within 30 m (README §7) and false positives.

    python3 scripts/probe_detection.py            # during rosbag playback or a live run; Ctrl+C for summary
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

from pp_msgs.msg import ActorArray, Detection2DArray, EgoState

QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
HALF_FOV = math.radians(45.0)
CAM_X = 1.5        # camera x in base_link (sensors.yaml)
LIDAR_Z = 2.0      # lidar_top z in base_link (sensors.yaml)
BODY_R = 0.45      # m, horizontal radius around the pedestrian center
MIN_POINTS = 5     # LiDAR hits on the body to count as visible
MAX_RANGE = 30.0
MIN_VIS_PX = 40    # GT visible pixels to count as visible (main metric)
VIS_LEVELS = (20, 40, 100, 300)  # recall reported per visibility level
IOU_MATCH = 0.3
COVER_MATCH = 0.5  # or: the box covers >= 50% of the visible GT box (partly hidden pedestrian)


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def cover(det, gt):
    """Fraction of the GT box covered by the detection box."""
    ix = max(0.0, min(det[2], gt[2]) - max(det[0], gt[0]))
    iy = max(0.0, min(det[3], gt[3]) - max(det[1], gt[1]))
    ga = (gt[2] - gt[0]) * (gt[3] - gt[1])
    return ix * iy / ga if ga > 0 else 0.0


def same(det, gt):
    return iou(det, gt) >= IOU_MATCH or cover(det, gt) >= COVER_MATCH


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Probe(Node):
    def __init__(self):
        super().__init__('detection_probe')
        self.ego, self.gt, self.det, self.pts = {}, {}, {}, {}
        self.stamp_tick = {}
        self.create_subscription(EgoState, '/ego/state', self.on_ego, QOS)
        self.create_subscription(ActorArray, '/sim/gt/actors', lambda m: self.put(self.gt, m.tick, m), QOS)
        self.create_subscription(Detection2DArray, '/perception/detections',
                                 lambda m: self.put(self.det, m.tick, m), QOS)
        self.create_subscription(PointCloud2, '/ego/lidar/points', self.on_points, QOS)
        self.first = None
        self.rows = []
        self.gt_mode = False
        self.fp_boxes = 0
        self.fp_ticks = 0
        self.fp_near = 0     # unmatched boxes touching a pedestrian's visible box

    def on_ego(self, m):
        self.stamp_tick[(m.header.stamp.sec, m.header.stamp.nanosec)] = m.tick
        self.put(self.ego, m.tick, m)
        k = (m.header.stamp.sec, m.header.stamp.nanosec)
        if k in self.pts:  # point cloud arrived before its ego state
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
        if all(tick in dd for dd in (self.ego, self.gt, self.det, self.pts)):
            self.evaluate(tick, self.ego.pop(tick), self.gt.pop(tick), self.det.pop(tick),
                          self.pts.pop(tick))
        for dd in (self.ego, self.gt, self.det, self.pts):
            for k in [k for k in dd if isinstance(k, int) and k < tick - 40]:
                del dd[k]
        for k in [k for k in self.stamp_tick if self.stamp_tick[k] < tick - 40]:
            del self.stamp_tick[k]

    def evaluate(self, tick, ego, gt, det, pts):
        walkers = [a for a in gt.actors if a.type == 'walker']
        if not walkers:
            return
        w = walkers[0]
        ex, ey = ego.pose.position.x, ego.pose.position.y
        yaw = yaw_of(ego.pose.orientation)
        dx, dy = w.pose.position.x - ex, w.pose.position.y - ey
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy          # base_link frame
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        wz = w.pose.position.z - ego.pose.position.z           # walker bottom, base_link z
        dist = math.hypot(lx, ly)
        in_fov = lx > CAM_X and abs(math.atan2(ly, lx - CAM_X)) < HALF_FOV
        # LiDAR hits on the body (lidar_top -> base_link: +z)
        px, py, pz = pts[:, 0], pts[:, 1], pts[:, 2] + LIDAR_Z
        on_body = ((px - lx) ** 2 + (py - ly) ** 2 < BODY_R ** 2) & \
                  (pz > wz + 0.15) & (pz < wz + w.size.z + 0.1)
        nhit = int(on_body.sum())
        if any(a.visible_pixels > 0 for a in gt.actors):
            self.gt_mode = True
        persons = [d for d in det.detections if d.class_name == 'person']
        boxes = [(d.x_min, d.y_min, d.x_max, d.y_max) for d in persons]
        if self.gt_mode:
            visible = w.visible_pixels >= MIN_VIS_PX
            vb = list(w.visible_bbox)
            matched = w.visible_pixels > 0 and any(same(b, vb) for b in boxes)
            wboxes = [list(a.visible_bbox) for a in walkers if a.visible_pixels > 0]
            unmatched = [b for b in boxes if not any(same(b, x) for x in wboxes)]
            near = [b for b in unmatched if any(iou(b, x) > 0.0 for x in wboxes)]
            fp = len(unmatched)
            self.fp_boxes += fp
            self.fp_near += len(near)
            self.fp_ticks += 1 if fp else 0
            vis_txt = f'vis_px={w.visible_pixels:5d}'
        else:
            visible = in_fov and nhit >= MIN_POINTS
            matched = visible and bool(persons)
            fp = 0
            vis_txt = f'lidar_hits={nhit:3d}'
        best = max((d.score for d in persons), default=0.0)
        self.rows.append((tick, dist, in_fov, visible, 1 if matched else 0, w.visible_pixels))
        if matched and visible and self.first is None:
            self.first = (tick, dist, best)
            self.get_logger().info(f'FIRST detection while visible: tick {tick}, GT {dist:.1f} m, '
                                   f'score {best:.2f}')
        if in_fov and dist < 35:
            self.get_logger().info(
                f'tick {tick}: GT {dist:5.1f} m  {vis_txt} '
                f'{"VISIBLE" if visible else "hidden "}  persons={len(persons)} '
                f'matched={"Y" if matched else "n"} fp={fp} best={best:.2f}')

    def summary(self):
        vis = [r for r in self.rows if r[3] and r[1] <= MAX_RANGE]
        hit = [r for r in vis if r[4] > 0]
        print('\n===== detection probe =====')
        print(f'visibility source: {"GT instance segmentation" if self.gt_mode else "LiDAR proxy"}')
        print(f'ticks evaluated: {len(self.rows)}')
        if vis:
            print(f'first visible: tick {vis[0][0]}, GT {vis[0][1]:.1f} m')
        if self.first:
            print(f'first detection while visible: tick {self.first[0]}, GT {self.first[1]:.1f} m')
        else:
            print('pedestrian never detected while visible')
        if vis:
            print(f'recall (visible, <= {MAX_RANGE:.0f} m): {len(hit)}/{len(vis)} = '
                  f'{100.0 * len(hit) / len(vis):.0f}%  (README target >= 90%)')
        if vis and self.first:
            print(f'detection delay after first visible: {self.first[0] - vis[0][0]} ticks')
        if self.gt_mode:
            print('recall by visible pixels (<= 30 m):')
            for lv in VIS_LEVELS:
                rr = [r for r in self.rows if r[5] >= lv and r[1] <= MAX_RANGE]
                if rr:
                    print(f'  >= {lv:4d} px: {sum(r[4] for r in rr)}/{len(rr)} = '
                          f'{100.0 * sum(r[4] for r in rr) / len(rr):.0f}%')
            print(f'unmatched person boxes: {self.fp_boxes} in {self.fp_ticks} ticks '
                  f'(touching the pedestrian: {self.fp_near}, background: {self.fp_boxes - self.fp_near})')


def main():
    rclpy.init()
    node = Probe()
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
