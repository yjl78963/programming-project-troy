"""pp_tracking FusionTracker with the integration ground/feet providers (see context.py).

    ros2 run pp_integration fusion_tracker_ctx --ros-args \
        --params-file src/pp_bringup/config/fusion_tracker.yaml
The node name stays 'fusion_tracker' so fusion_tracker.yaml applies unchanged.
Ground plane: z = 0 in base_link (the bridge puts base_link on the ground, camera 1.6 m above).
"""

import rclpy

from pp_tracking.fusion_node import FusionTracker

from .context import flat_ground, feet_on_ground


def main(args=None):
    rclpy.init(args=args)
    node = FusionTracker(ground_provider=flat_ground(0.0), feet_provider=feet_on_ground(),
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
