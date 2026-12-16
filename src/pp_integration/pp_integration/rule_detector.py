"""Camera rule detector (bus, speed-limit-30 sign) that stays off the critical path (Kim Jaewon 12/14).

The second yolo_detector (rule_v1 weights) ran on every image at the same moment as the C3
person detector, so the two shared the GPU and the C3 -> fusion -> risk chain got slower
(12/14 runs: perception-to-judgment p95 56 ms without it, 66-80 ms with it; design target 50 ms).
Bus and sign decisions do not need the image of this very tick, so this node keeps the image and
runs the rule model only after fusion has finished that tick (/perception/fusion_status, same
header stamp): the GPU is free again and the person chain is not delayed. If fusion stays silent
for `max_lag` images, the oldest image is processed anyway (rule detections never stop).

    python3 -m pp_integration.rule_detector --ros-args -p model:=... -r /perception/detections:=...
Same parameters and output as pp_detection yolo_detector.
"""
from collections import OrderedDict

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, ReliabilityPolicy

from pp_detection.yolo_detector import YoloDetector, _key


class RuleDetector(YoloDetector):
    def __init__(self):
        super().__init__()
        self.declare_parameter('max_lag', 3)
        self.max_lag = int(self.get_parameter('max_lag').value)
        self.images = OrderedDict()      # stamp -> (Image, tick)
        self.create_subscription(DiagnosticArray, '/perception/fusion_status', self.on_fusion,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

    # YoloDetector.on_image / on_state call process() as soon as image and tick are paired:
    # park the pair here instead and run it when fusion reports the same stamp.
    def process(self, msg, tick):
        self.images[_key(msg.header.stamp)] = (msg, tick)
        while len(self.images) > self.max_lag:
            _, (old, old_tick) = self.images.popitem(last=False)
            YoloDetector.process(self, old, old_tick)

    def on_fusion(self, msg):
        item = self.images.pop(_key(msg.header.stamp), None)
        if item is not None:
            YoloDetector.process(self, *item)
        # older images than this tick will not get a fusion report any more
        k = _key(msg.header.stamp)
        for old in [s for s in self.images if s < k]:
            YoloDetector.process(self, *self.images.pop(old))


def main():
    rclpy.init()
    node = RuleDetector()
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
