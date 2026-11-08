"""Opt-in P0 Risk with pinned integration providers and existing status diagnostics."""
import rclpy
from ._integration_reference.risk_ctx import RiskEvaluatorCtx
from .risk_speed_trial import SpeedToleranceRisk


class ContextSpeedToleranceRisk(RiskEvaluatorCtx, SpeedToleranceRisk):
    """Cooperative super() keeps context, normalization and status callbacks together."""


def main(args=None):
    rclpy.init(args=args)
    node=None
    try:
        node=ContextSpeedToleranceRisk()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
