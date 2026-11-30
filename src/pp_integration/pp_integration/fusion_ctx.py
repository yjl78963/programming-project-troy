"""pp_tracking FusionTracker with the integration ground/feet providers (see context.py).

    ros2 run pp_integration fusion_tracker_ctx --ros-args \
        --params-file src/pp_bringup/config/fusion_tracker.yaml -p feet_margin_px:=2.0
The node name stays 'fusion_tracker' so fusion_tracker.yaml applies unchanged.
Ground plane: z = 0 in base_link (the bridge puts base_link on the ground, camera 1.6 m above).
Feet: box bottom within feet_margin_px of the image bottom (camera_info height) -> feet not
visible; feet_margin_px < 0 -> every box visible (11/07 rehearsal behaviour).

Integration diagnostics added to /perception/fusion_status (pp_tracking code unchanged):
- ticks dropped because the next /ego/state came first: message 'SUPERSEDED:<waiting for>'
- every status gets KeyValue 'tracks' = 'id:hits:observed:x:y:points;...' (tracker state after
  the tick, map frame), so the velocity delay can be explained offline (gate / speed limit).
"""

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from pp_tracking.fusion_node import FusionTracker

from .context import flat_ground, feet_bottom_edge


class _WithTracks:
    """Publisher wrapper: appends the tracker state to every fusion_status message."""

    def __init__(self, pub, value):
        self.pub, self.value = pub, value

    def publish(self, msg):
        v = self.value()
        for st in msg.status:
            st.values.append(KeyValue(key='tracks', value=v))
        self.pub.publish(msg)


class FusionTrackerCtx(FusionTracker):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        # declared after the base node: the base rejects changes to its own parameters only
        self.declare_parameter('feet_margin_px', 2.0)
        self.feet_provider = feet_bottom_edge(self.image_height,
                                              self.get_parameter('feet_margin_px').value)
        # base status publisher, wrapped so every status carries the tracker state
        self.status_pub = _WithTracks(self.status_pub, self.tracks_value)

    def image_height(self):
        info = self.caches['info']
        if not info:
            return None
        return int(info[max(info)][0].height) or None

    def tracks_value(self):
        tracker = self.core.tracker
        tick = tracker.last_key[0] if tracker.last_key else None
        out = []
        for i, s in sorted(tracker.states.items()):
            x, y = s.observation.position[:2]
            out.append(f'{i}:{s.hits}:{int(s.last_tick == tick)}:{x:.3f}:{y:.3f}:'
                       f'{s.observation.num_points}')
        return ';'.join(out)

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
    node = FusionTrackerCtx(ground_provider=flat_ground(0.0), feet_provider=lambda e, d: None,
                            scope='integ_flat_ground')
    margin = node.get_parameter('feet_margin_px').value
    node.get_logger().info('providers: flat ground z=0 in base_link, feet '
                           + ('visible for every box' if margin < 0 else
                              f'hidden when box bottom within {margin} px of image bottom'))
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
