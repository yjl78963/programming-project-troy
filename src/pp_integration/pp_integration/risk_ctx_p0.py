"""Our current providers (risk_ctx) + PR #3 opt-in ego-speed tolerance (Lee Yongjae, 11/08).

PR #3 `pp_planning.risk_context_trial` composes the same two classes, but with a pinned copy of
risk_ctx/context from 790f8fe (`pp_planning/_integration_reference`). This entry point uses the
providers in this package instead, so provider changes (e.g. right_lanes for the S6 inner lane,
11/08) reach the trial risk. Same class order as risk_context_trial, so the behaviour is the same
for right_lanes = 0. Drop this once the speed tolerance is in the default RiskEvaluator.

    ros2 run pp_integration risk_evaluator_ctx_p0 --ros-args \\
        --params-file src/pp_bringup/config/risk_evaluator.yaml \\
        -p lane_width:=3.5 -p left_lanes:=0 -p right_lanes:=1 \\
        -p zone_config:=src/pp_bringup/config/zone_manager.yaml
"""

import rclpy

from pp_planning.risk_speed_trial import SpeedToleranceRisk

from .risk_ctx import RiskEvaluatorCtx


class RiskEvaluatorCtxP0(RiskEvaluatorCtx, SpeedToleranceRisk):
    """MRO: providers/diagnostics -> speed normalization -> pp_planning RiskEvaluator."""


def main(args=None):
    rclpy.init(args=args)
    node = RiskEvaluatorCtxP0()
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
