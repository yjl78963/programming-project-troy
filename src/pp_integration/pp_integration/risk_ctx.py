"""pp_planning RiskEvaluator with the integration rule/profile/road providers (see context.py).

    ros2 run pp_integration risk_evaluator_ctx --ros-args \
        --params-file src/pp_bringup/config/risk_evaluator.yaml \
        -p lane_width:=3.5 -p left_lanes:=1 \
        -p zone_config:=src/pp_bringup/config/zone_manager.yaml

lane_width: R1/R2 4.0 m, Town10 (S2, S5, S6, S7) 3.5 m. left_lanes: lanes between the ego lane and
the left roadway edge (Town10 one-way 2 lanes: 1, R1/R2 two-way: 1 opposite lane).
profile (occlusion rear buffer, ego half width, occluder source) is read from zone_manager.yaml so
Risk and the zone manager use the same geometry, as in scripts/check_multiprocess.py.
"""

import os

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import QoSProfile, ReliabilityPolicy

from pp_planning.risk_node import RiskEvaluator

from .context import road_edge_context, road_edges

EXTRA = dict(lane_width=3.5, left_lanes=1, right_lanes=0, crosswalk_rule=False, zone_config='')


class RiskEvaluatorCtx(RiskEvaluator):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        for name, value in EXTRA.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        lane_width, left_lanes = float(p('lane_width')), int(p('left_lanes'))
        right_lanes = int(p('right_lanes'))
        if not 2.0 <= lane_width <= 5.0 or left_lanes < 0 or right_lanes < 0:
            raise ValueError('lane_width must be 2..5 m and left_lanes, right_lanes >= 0')
        path = os.path.expanduser(p('zone_config'))
        if not path or not os.path.isfile(path):
            raise ValueError(f'zone_config not found: {path!r}')
        z = yaml.safe_load(open(path))['zone_manager']['ros__parameters']
        profile = (float(z['occlusion_rear_buffer']), float(z['ego_half_width']),
                   str(z['occluder_source']))
        rule = bool(p('crosswalk_rule'))
        self.rule_provider = lambda ego: rule
        self.profile_provider = lambda ego: profile
        self.road_provider = road_edge_context(lambda: self.route, lane_width, left_lanes, right_lanes)
        right, left = road_edges(lane_width, left_lanes, right_lanes)
        # per-tick outcome (integration diagnostics only; RiskEvaluator itself is unchanged):
        # PUBLISHED / NO_REQUEST:<reason> / SUPERSEDED:<what it was waiting for when the next tick came>
        self.status_pub = self.create_publisher(
            DiagnosticArray, '/planning/risk_status',
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        self._published_tick, self._reported, self._tick_reason = None, None, None
        publish = self.request_pub.publish

        def tracked(msg):
            self._published_tick = msg.tick
            publish(msg)
        self.request_pub.publish = tracked
        self.get_logger().info(
            f'providers: rule={rule}, profile(rear={profile[0]}, half_width={profile[1]}, '
            f'source={profile[2]}), road edge right {right:.2f} m / left {left:.2f} m from lane centre')


    def _status(self, ego, reason):
        st = DiagnosticStatus(name='risk_evaluator', message=reason,
                              level=DiagnosticStatus.OK if reason == 'PUBLISHED' else DiagnosticStatus.WARN,
                              values=[KeyValue(key='tick', value=str(ego.tick))])
        out = DiagnosticArray(status=[st])
        out.header = ego.header
        self.status_pub.publish(out)
        self._reported = (ego.tick, ego.header.stamp.sec, ego.header.stamp.nanosec)

    def warn(self, reason):
        self._tick_reason = reason
        super().warn(reason)

    def on_ego(self, msg):
        key = (msg.tick, msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        if self.pending is not None and self.done != self.last_key and key != self.last_key:
            self._status(self.pending[0], 'SUPERSEDED:' + str(self.wait_reason or 'NONE'))
        super().on_ego(msg)

    def drain(self):
        before = self.done
        self._tick_reason = None
        super().drain()
        if self.pending is None or self.done != self.last_key or before == self.done:
            return
        ego = self.pending[0]
        if self._published_tick == ego.tick:
            self._status(ego, 'PUBLISHED')
        else:
            self._status(ego, 'NO_REQUEST:' + str(self._tick_reason or 'DEADLINE'))


def main(args=None):
    rclpy.init(args=args)
    node = RiskEvaluatorCtx()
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
