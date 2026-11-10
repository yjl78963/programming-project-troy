"""Explicit partial-object trial: uncertain objects give a known stop, never free speed."""
from dataclasses import replace
import rclpy
from pp_msgs.msg import SpeedRequest
from .aeb_speed_trial import SpeedToleranceAeb


class PartialObservationAeb(SpeedToleranceAeb):
    def status(self, ego, reason, result=None):
        if result is not None and not result.request_ready and reason=='PERSON_OBSERVATION_UNCONFIRMED':
            # Model/header/freshness validation already succeeded in AebNode.drain.
            # Do not turn an unknown velocity or held position into measured motion.
            result=replace(result,request_ready=True,speed=0.,emergency=True,
                           reason='AEB_UNCONFIRMED_OBJECT_STOP')
            reason=result.reason
            self.request_pub.publish(SpeedRequest(header=ego.header,tick=ego.tick,source=result.source,
                speed=0.,emergency=True,reason=reason))
        super().status(ego,reason,result)


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=PartialObservationAeb();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
