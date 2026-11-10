"""Current providers/yield handling with an explicit bounded creep parameter."""
import rclpy
from diagnostic_msgs.msg import KeyValue
from rcl_interfaces.msg import SetParametersResult

from .occlusion_creep import CreepCoordinator, validate_speed
from .presentation_risk import PresentationRisk


class CreepStatus:
    def __init__(self, pub, node):
        self.pub, self.node = pub, node

    def __getattr__(self, name):
        return getattr(self.pub, name)

    def publish(self, msg):
        for item in msg.status:
            item.values.append(KeyValue(key='occlusion_creep_speed', value=str(self.node.creep_speed)))
        self.pub.publish(msg)


class PresentationCreepRisk(PresentationRisk):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.declare_parameter('occlusion_creep_speed', 0.)
        self.creep_speed = validate_speed(self.get_parameter('occlusion_creep_speed').value)
        self.ensure_trial()
        self.status_pub = CreepStatus(self.status_pub, self)
        self.add_on_set_parameters_callback(lambda values: SetParametersResult(
            successful=not any(p.name == 'occlusion_creep_speed' for p in values),
            reason='Restart risk_evaluator to change creep policy'))

    def ensure_trial(self):
        super().ensure_trial()
        if hasattr(self, 'creep_speed') and not isinstance(self.core, CreepCoordinator):
            coordinator = CreepCoordinator(self.braking, self.pedestrian, creep_speed=self.creep_speed)
            coordinator.__dict__.update(self.core.__dict__)
            self.core = coordinator


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PresentationCreepRisk(); rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
