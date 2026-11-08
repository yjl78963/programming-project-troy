"""Team Fusion providers with the narrowly validated outside-range omission trial."""
import rclpy
from diagnostic_msgs.msg import KeyValue
from pp_integration.fusion_ctx import FusionTrackerCtx
from pp_integration.context import flat_ground

from .presentation_range import RangeLimitedFusion


class RangeStatus:
    def __init__(self, publisher, node):
        self.publisher, self.node = publisher, node

    def __getattr__(self, name):
        publisher = self.publisher
        while hasattr(publisher, 'pub'):
            publisher = publisher.pub
        return getattr(publisher, name)

    def publish(self, msg):
        core = self.node.core
        for status in msg.status:
            tick = next((int(v.value) for v in status.values if v.key == 'tick'), None)
            stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            excluded = core.range_excluded if getattr(core,'range_excluded_key',None) == (tick,stamp) else ()
            status.values.extend([KeyValue(key='range_excluded_count',value=str(len(excluded))),
                KeyValue(key='range_excluded',value=';'.join(str(i)+':'+str(d) for i,d in excluded)),
                KeyValue(key='range_excluded_reason',value='VALIDATED_POSITION_OUTSIDE_RANGE' if excluded else '')])
        self.publisher.publish(msg)


class PresentationFusion(FusionTrackerCtx):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        original = self.core
        self.core = RangeLimitedFusion(original.distance_policy,original.position_policy,original.tracker.policy)
        self.status_pub = RangeStatus(self.status_pub,self)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PresentationFusion(ground_provider=flat_ground(0.),feet_provider=lambda e,d:None,
                                  scope='presentation_flat_ground_range_trial')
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
