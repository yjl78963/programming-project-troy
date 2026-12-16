"""Current providers/yield handling with an explicit bounded creep parameter."""
import rclpy
from diagnostic_msgs.msg import KeyValue
from rcl_interfaces.msg import SetParametersResult

from .occlusion_creep import CreepCoordinator, PreviewPolicy, validate_speed, validate_distance_tolerance
from .presentation_risk import PresentationRisk


class CreepStatus:
    def __init__(self, pub, node):
        self.pub, self.node = pub, node

    def __getattr__(self, name):
        return getattr(self.pub, name)

    def publish(self, msg):
        for item in msg.status:
            item.values.extend([
                KeyValue(key='occlusion_creep_speed', value=str(self.node.creep_speed)),
                KeyValue(key='occlusion_preview_distance', value=str(self.node.preview.distance)),
                KeyValue(key='occlusion_preview_deceleration', value=str(self.node.preview.deceleration)),
                KeyValue(key='occlusion_preview_step', value=str(self.node.preview.step)),
                KeyValue(key='occlusion_distance_tolerance', value=str(self.node.distance_tolerance))])
            result = getattr(self.node.core, 'last_occlusion', None)
            tick = next((v.value for v in item.values if v.key == 'tick'), None)
            if result is not None and tick == str(getattr(self.node.core, 'last_occlusion_tick', None)):
                item.values.extend([
                    KeyValue(key='occlusion_current_cap', value=str(result.stop_cap)),
                    KeyValue(key='occlusion_preview_bound', value=str(result.v_allowed)),
                    KeyValue(key='occlusion_tolerance_used', value=str(self.node.core.last_tolerance_used))])
        self.pub.publish(msg)


class PresentationCreepRisk(PresentationRisk):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.declare_parameter('occlusion_creep_speed', 0.)
        self.creep_speed = validate_speed(self.get_parameter('occlusion_creep_speed').value)
        for name, default in (('occlusion_preview_distance', 0.),
                              ('occlusion_preview_deceleration', 1.5),
                              ('occlusion_preview_step', .5)):
            self.declare_parameter(name, default)
        self.preview = PreviewPolicy(*(self.get_parameter(name).value for name in
            ('occlusion_preview_distance', 'occlusion_preview_deceleration', 'occlusion_preview_step')))
        self.declare_parameter('occlusion_distance_tolerance', 0.)
        self.distance_tolerance = validate_distance_tolerance(
            self.get_parameter('occlusion_distance_tolerance').value, self.braking)
        self.ensure_trial()
        self.status_pub = CreepStatus(self.status_pub, self)
        self.add_on_set_parameters_callback(lambda values: SetParametersResult(
            successful=not any(p.name in ('occlusion_creep_speed', 'occlusion_preview_distance',
                'occlusion_preview_deceleration', 'occlusion_preview_step',
                'occlusion_distance_tolerance') for p in values),
            reason='Restart risk_evaluator to change creep policy'))

    def ensure_trial(self):
        super().ensure_trial()
        if hasattr(self, 'preview') and not isinstance(self.core, CreepCoordinator):
            coordinator = CreepCoordinator(self.braking, self.pedestrian,
                creep_speed=self.creep_speed, preview=self.preview, distance_tolerance=self.distance_tolerance)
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
