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

from pp_planning.risk_node import RiskEvaluator

from .context import road_edge_context, road_edges

EXTRA = dict(lane_width=3.5, left_lanes=1, crosswalk_rule=False, zone_config='')


class RiskEvaluatorCtx(RiskEvaluator):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        for name, value in EXTRA.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        lane_width, left_lanes = float(p('lane_width')), int(p('left_lanes'))
        if not 2.0 <= lane_width <= 5.0 or left_lanes < 0:
            raise ValueError('lane_width must be 2..5 m and left_lanes >= 0')
        path = os.path.expanduser(p('zone_config'))
        if not path or not os.path.isfile(path):
            raise ValueError(f'zone_config not found: {path!r}')
        z = yaml.safe_load(open(path))['zone_manager']['ros__parameters']
        profile = (float(z['occlusion_rear_buffer']), float(z['ego_half_width']),
                   str(z['occluder_source']))
        rule = bool(p('crosswalk_rule'))
        self.rule_provider = lambda ego: rule
        self.profile_provider = lambda ego: profile
        self.road_provider = road_edge_context(lambda: self.route, lane_width, left_lanes)
        right, left = road_edges(lane_width, left_lanes)
        self.get_logger().info(
            f'providers: rule={rule}, profile(rear={profile[0]}, half_width={profile[1]}, '
            f'source={profile[2]}), road edge right {right:.2f} m / left {left:.2f} m from lane centre')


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
