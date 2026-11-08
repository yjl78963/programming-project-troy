"""Opt-in AEB adapter for tiny negative ego speed and explicit unknown velocity."""
from copy import deepcopy
from dataclasses import replace
import json
import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .aeb_node import AebNode


class SpeedToleranceAeb(AebNode):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.declare_parameter('ego_speed_negative_tolerance', .05)
        self.speed_tolerance = self.get_parameter('ego_speed_negative_tolerance').value
        if (type(self.speed_tolerance) not in (int, float)
                or not math.isfinite(self.speed_tolerance) or not 0 <= self.speed_tolerance <= .05):
            raise ValueError('INVALID_AEB_SPEED_TOLERANCE')
        self.speed_normalizations = 0
        self.speed_pub = self.create_publisher(String, '/planning/aeb_ego_speed_normalization',
                                              QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        self.add_on_set_parameters_callback(lambda values: SetParametersResult(
            successful=not any(p.name == 'ego_speed_negative_tolerance' for p in values),
            reason='Restart AEB to change speed tolerance'))

    def on_ego(self, msg):
        if (msg.tick, self.stamp(msg)) == self.last:
            return
        negative_zero = msg.speed == 0. and math.copysign(1., msg.speed) < 0
        if math.isfinite(msg.speed) and (-self.speed_tolerance <= msg.speed < 0 or negative_zero):
            raw_speed = msg.speed
            msg = deepcopy(msg)
            msg.speed = 0.
            self.speed_normalizations += 1
            self.speed_pub.publish(String(data=json.dumps(dict(
                reason='AEB_EGO_SPEED_NORMALIZED', tick=msg.tick, stamp_ns=self.stamp(msg),
                raw_speed=raw_speed, used_speed=msg.speed), allow_nan=False)))
        super().on_ego(msg)

    def people(self, ego, objects):
        people = super().people(ego, objects)
        # Legacy Object has no quality flag. If a newer producer explicitly marks
        # velocity unknown, retain that uncertainty rather than reading its zeros.
        unknown = {obj.track_id for obj in objects.objects if getattr(obj, 'velocity_unknown', False)}
        return [replace(p, reliable=False, relative_vx=None, relative_vy=None)
                if p.track_id in unknown else p for p in people]


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SpeedToleranceAeb()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
