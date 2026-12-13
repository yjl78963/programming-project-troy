#!/usr/bin/env python3
"""yolo_detector — /ego/camera/front/image_raw -> /perception/detections (docs/interfaces.md).

- Ultralytics YOLO (COCO pretrained), GPU FP16. Classes from the `classes` parameter (default: person).
- tick: images carry no tick, so it is taken from /ego/state with the same header.stamp.
- Logs per-frame processing time (host monotonic clock): mean / p95 every `log_every` frames.
- Optional /perception/debug_image (boxes drawn) for RViz / demo videos.
"""
import array
from pp_tracking.pipeline_timing import measure
import logging
import os
import time
from collections import OrderedDict

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from pp_msgs.msg import Detection2D, Detection2DArray, EgoState

QOS_TICK = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST)


def _key(stamp):
    return (stamp.sec, stamp.nanosec)


class YoloDetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        P = self.declare_parameter
        P('model', '~/pp_models/yolo11n.pt')   # downloaded on first use
        P('device', 'cuda:0')
        P('half', True)
        P('imgsz', 1280)                         # keep full width: a child at 30 m is ~20-30 px
        P('conf', 0.25)
        P('iou', 0.5)
        P('classes', ['person'])
        P('min_box_height', 15.0)        # px; a child at 30 m is ~23 px tall
        P('contain_thresh', 0.7)         # drop a box mostly inside a higher-score box of the same class
        P('publish_debug_image', False)
        P('log_every', 100)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p

        from ultralytics import YOLO  # import here so ROS param errors show first
        from ultralytics.utils import LOGGER
        LOGGER.setLevel(logging.ERROR)  # silence per-frame deprecation warnings
        path = os.path.expanduser(p('model'))
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if not os.path.exists(path) and not os.path.basename(path).startswith('yolo'):
            # only stock weights (yolo11n.pt ...) are downloaded; our fine-tuned ones are not in git
            raise RuntimeError(f'model {path} not found: copy the fine-tuned weights there '
                               f'(c3: pp_runs/c3_coco/weights/best.pt -> ~/pp_models/carla_c3_v1.pt) '
                               f'or run with model:=~/pp_models/yolo11n.pt')
        self.model = YOLO(path)
        names = self.model.names
        want = set(p('classes'))
        self.class_ids = [i for i, n in names.items() if n in want]
        missing = want - {names[i] for i in self.class_ids}
        if missing:
            raise RuntimeError(f'classes not in model: {missing}')
        # warm-up so the first real frame is not slow
        self.model.predict(np.zeros((p('imgsz') * 9 // 16, p('imgsz'), 3), np.uint8),
                           imgsz=p('imgsz'), device=p('device'), half=p('half'), verbose=False)
        self.get_logger().info(f'model {path} on {p("device")} half={p("half")} imgsz={p("imgsz")}, '
                               f'classes {sorted(want)}')

        self.pub = self.create_publisher(Detection2DArray, '/perception/detections', QOS_TICK)
        self.pub_dbg = (self.create_publisher(Image, '/perception/debug_image', QOS_TICK)
                        if p('publish_debug_image') else None)
        self.create_subscription(Image, '/ego/camera/front/image_raw', self.on_image, QOS_TICK)
        self.create_subscription(EgoState, '/ego/state', self.on_state, QOS_TICK)
        self.ticks = OrderedDict()     # stamp -> tick (from /ego/state)
        self.pending = OrderedDict()   # stamp -> Image waiting for its tick
        self.times = []
        self.n = 0

    # images and ego state of the same tick share header.stamp
    def on_state(self, msg):
        k = _key(msg.header.stamp)
        self.ticks[k] = msg.tick
        while len(self.ticks) > 100:
            self.ticks.popitem(last=False)
        img = self.pending.pop(k, None)
        if img is not None:
            self.process(img, msg.tick)

    def on_image(self, msg):
        k = _key(msg.header.stamp)
        if k in self.ticks:
            self.process(msg, self.ticks[k])
            return
        self.pending[k] = msg
        while len(self.pending) > 5:  # no /ego/state for these: process with tick 0
            _, old = self.pending.popitem(last=False)
            self.process(old, 0)

    @measure('detector.process')
    def process(self, msg, tick):
        p = self.p
        t0 = time.monotonic()
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        res = self.model.predict(img, imgsz=p('imgsz'), conf=p('conf'), iou=p('iou'),
                                 classes=self.class_ids, device=p('device'), half=p('half'),
                                 verbose=False)[0]
        out = Detection2DArray()
        out.header = msg.header
        out.tick = int(tick)
        boxes = res.boxes
        if boxes is not None and len(boxes):
            xyxy = boxes.xyxy.cpu().numpy()
            confs = boxes.conf.cpu().numpy()
            cls = boxes.cls.cpu().numpy().astype(int)
            for i in self.filter_boxes(xyxy, confs, cls):
                x1, y1, x2, y2 = xyxy[i]
                out.detections.append(Detection2D(
                    class_name=self.model.names[cls[i]], score=float(confs[i]),
                    x_min=float(x1), y_min=float(y1), x_max=float(x2), y_max=float(y2)))
        self.pub.publish(out)
        dt = (time.monotonic() - t0) * 1000.0
        self.times.append(dt)

        if self.pub_dbg is not None:
            self.pub_dbg.publish(self.debug_image(msg, res))

        self.n += 1
        if self.n % p('log_every') == 0:
            a = np.array(self.times)
            self.get_logger().info(f'{self.n} frames, detect+publish mean {a.mean():.1f} ms, '
                                   f'p95 {np.percentile(a, 95):.1f} ms, max {a.max():.1f} ms '
                                   f'(target <= 50 ms incl. tracking/planning)')
            self.times.clear()

    def filter_boxes(self, xyxy, confs, cls):
        """Indices to keep: drop tiny boxes (far background false positives) and boxes mostly
        contained in a higher-score box of the same class (partial duplicates of one person)."""
        h = xyxy[:, 3] - xyxy[:, 1]
        cand = [i for i in np.argsort(-confs) if h[i] >= self.p('min_box_height')]
        keep = []
        thr = self.p('contain_thresh')
        for i in cand:
            x1, y1, x2, y2 = xyxy[i]
            area = max(1e-6, (x2 - x1) * (y2 - y1))
            dup = False
            for j in keep:
                if cls[j] != cls[i]:
                    continue
                X1, Y1, X2, Y2 = xyxy[j]
                iw = max(0.0, min(x2, X2) - max(x1, X1))
                ih = max(0.0, min(y2, Y2) - max(y1, Y1))
                if iw * ih / area >= thr:
                    dup = True
                    break
            if not dup:
                keep.append(i)
        return keep

    def debug_image(self, msg, res):
        drawn = np.ascontiguousarray(res.plot())  # BGR
        im = Image()
        im.header = msg.header
        im.height, im.width = drawn.shape[:2]
        im.encoding = 'bgr8'
        im.step = im.width * 3
        buf = array.array('B')  # bytes -> uint8[] is very slow in rclpy otherwise
        buf.frombytes(drawn.tobytes())
        im.data = buf
        return im


def main():
    rclpy.init()
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
