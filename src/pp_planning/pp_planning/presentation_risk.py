"""Current team providers + P0 speed tolerance + optional timed clearance trial."""
import hashlib
import json
import math

import rclpy
from diagnostic_msgs.msg import KeyValue
from rclpy.serialization import serialize_message
from pp_integration.risk_ctx import RiskEvaluatorCtx

from .risk_speed_trial import SpeedToleranceRisk
from .presentation_yield import TimedObservationYield
from .risk_ros_adapter import stamp_ns


class ReleaseStatus:
    def __init__(self, publisher, node):
        self.pub, self.node = publisher, node

    def __getattr__(self, name):
        return getattr(self.pub, name)

    def publish(self, msg):
        state = self.node.core.pedestrians
        for item in msg.status:
            item.values.extend([KeyValue(key='released_track_ids',value=','.join(map(str,getattr(state,'released_ids',())))),
                KeyValue(key='held_track_ids',value=','.join(map(str,state.held))),
                KeyValue(key='release_evidence',value=json.dumps(getattr(state,'release_evidence',{}),allow_nan=False,sort_keys=True)),
                KeyValue(key='identity_evidence',value=json.dumps(getattr(state,'identity_evidence',[]),allow_nan=False,sort_keys=True)),
                KeyValue(key='release_model',value='LAST_OBSERVATION_NO_PREDICTION_1S')])
        self.pub.publish(msg)


class PresentationRisk(RiskEvaluatorCtx, SpeedToleranceRisk):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.rebind_policy = {}
        for name, value in dict(rebind_distance=1., rebind_gap_s=.5,
                                rebind_residual=.35, rebind_velocity=1.).items():
            self.declare_parameter(name, value)
            self.rebind_policy[name] = self.get_parameter(name).value
        self.declare_parameter('ego_lateral_offset',0.)
        self.ego_lateral_offset=float(self.get_parameter('ego_lateral_offset').value)
        if not math.isfinite(self.ego_lateral_offset) or abs(self.ego_lateral_offset)>1.:raise ValueError('INVALID_EGO_LATERAL_OFFSET')
        self.status_pub = ReleaseStatus(self.status_pub,self)

    def ensure_trial(self):
        if not isinstance(self.core.pedestrians, TimedObservationYield):
            self.core.pedestrians = TimedObservationYield(self.pedestrian, **self.rebind_policy)

    def on_ego(self, msg):
        super().on_ego(msg)
        self.ensure_trial()
        if self.last_key == (msg.tick, stamp_ns(msg)):
            self.core.pedestrians.stamp_ns = stamp_ns(msg)

    def on_route(self, msg):
        digest = hashlib.sha256(serialize_message(msg)).hexdigest()
        if hasattr(self, 'core'):
            self.ensure_trial()
            if getattr(self, 'release_route_digest', None) != digest:
                self.core.pedestrians.invalidate_context()
        self.release_route_digest = digest
        super().on_route(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PresentationRisk()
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
