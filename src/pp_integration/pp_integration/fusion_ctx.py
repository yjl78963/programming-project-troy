"""pp_tracking FusionTracker with the integration ground/feet providers (see context.py).

    ros2 run pp_integration fusion_tracker_ctx --ros-args \
        --params-file src/pp_bringup/config/fusion_tracker.yaml
The node name stays 'fusion_tracker' so fusion_tracker.yaml applies unchanged.
Ground plane: z = 0 in base_link (the bridge puts base_link on the ground, camera 1.6 m above).
"""

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from pp_tracking.fusion_node import FusionTracker

from .context import flat_ground, feet_on_ground


class FusionTrackerCtx(FusionTracker):
    """Also reports ticks dropped because the next /ego/state came first (integration diagnostics)."""

    def on_ego(self, msg):
        key = (msg.tick, msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        if self.pending is not None and self.done != self.last_key and key != self.last_key:
            ego = self.pending[0]
            st = DiagnosticStatus(name='fusion_tracker', hardware_id=self.scope,
                                  level=DiagnosticStatus.WARN,
                                  message='SUPERSEDED:' + str(self.wait_reason or 'NONE'),
                                  values=[KeyValue(key='tick', value=str(ego.tick))])
            out = DiagnosticArray(status=[st])
            out.header = ego.header
            self.status_pub.publish(out)
        super().on_ego(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FusionTrackerCtx(ground_provider=flat_ground(0.0), feet_provider=feet_on_ground(),
                         scope='integ_flat_ground')
    node.get_logger().info('providers: flat ground z=0 in base_link, feet visible & on ground')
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
