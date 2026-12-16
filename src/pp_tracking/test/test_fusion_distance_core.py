"""Synthetic geometry/uncertainty checks. No CARLA or ROS installation needed."""

from copy import deepcopy
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_tracking.fusion_distance_core import Camera, Detection, Plane, Policy, Transform, fuse


class FusionDistanceTest(unittest.TestCase):
    camera = Camera(640, 480, 100.0, 100.0, 320.0, 240.0, (0.0,)*5)
    identity = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    lidar = Transform('lidar_top', 'base_link', identity, (0.0, 0.0, 0.0))
    optical = Transform('base_link', 'camera_front_optical',
        ((0.0, -1.0, 0.0), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0)), (0.0, 0.0, 0.0))
    ground = Plane((0.0, 0.0, 1.0), 0.0)
    policy = Policy(0.5, 50.0, 0.2, 3.0, 3, 0.75, 0.5, 0.05)
    box = Detection('person', 0.9, 300.0, 210.0, 340.0, 250.0)
    points = ((9.9, -0.1, 1.0), (10.0, 0.0, 1.0), (10.1, 0.1, 1.0))

    def run_fusion(self, **changes):
        args = dict(detections=(self.box,), points=self.points, camera=self.camera,
            lidar_to_base=self.lidar, base_to_optical=self.optical,
            ground=self.ground, policy=self.policy)
        args.update(changes)
        return fuse(**args)

    def test_single_supported_cluster_and_range_units(self):
        result = self.run_fusion()
        self.assertTrue(result.valid and result.complete)
        estimate, = result.estimates
        self.assertEqual((estimate.num_points, estimate.depth_optical), (3, 10.0))
        self.assertAlmostEqual(estimate.range_base, math.sqrt(101))
        self.assertEqual(estimate.support_base, (10.0, 0.0, 1.0))

    def test_optical_axes_and_half_open_pixel_box(self):
        points = tuple((10.0, 1.0, z) for z in (0.8, 1.0, 1.2))
        box = replace(self.box, xmin=310.0, xmax=311.0)
        self.assertTrue(self.run_fusion(points=points, detections=(box,)).complete)
        box = replace(box, xmin=309.0, xmax=310.0)
        self.assertFalse(self.run_fusion(points=points, detections=(box,)).complete)

    def test_lidar_mount_translation_is_applied(self):
        mount = replace(self.lidar, translation=(1.0, 0.0, 2.0))
        points = tuple((x-1.0, y, z-2.0) for x, y, z in self.points)
        result = self.run_fusion(points=points, lidar_to_base=mount)
        self.assertEqual(result, self.run_fusion())
        camera_mount = replace(self.optical, translation=(0.0, 1.0, -2.0))
        moved = self.run_fusion(base_to_optical=camera_mount).estimates[0]
        self.assertEqual(moved.depth_optical, 8.0)
        self.assertEqual(moved.range_base, result.estimates[0].range_base)

    def test_sensor_rotation_is_applied_once(self):
        rotated = replace(self.lidar, rotation=((-1.0, 0.0, 0.0),
            (0.0, -1.0, 0.0), (0.0, 0.0, 1.0)))
        points = tuple((-x, -y, z) for x, y, z in self.points)
        self.assertEqual(self.run_fusion(points=points, lidar_to_base=rotated), self.run_fusion())

    def test_ground_and_too_high_returns_are_removed(self):
        extra = ((10.0, 0.0, 0.0), (10.0, 0.0, 0.2), (10.0, 0.0, 4.0))
        self.assertEqual(self.run_fusion(points=self.points+extra), self.run_fusion())

    def test_ground_plane_uses_explicit_slope_and_offset(self):
        q = math.sqrt(0.5)
        ground = Plane((0.0, -q, q), 0.0)
        extra = ((10.0, 1.0, 1.0),)
        self.assertTrue(self.run_fusion(points=self.points+extra, ground=ground).complete)
        self.assertFalse(self.run_fusion(ground=Plane((0.0, 0.0, 1.0), -1.0)).complete)

    def test_behind_camera_image_bounds_and_nan_are_ignored(self):
        extra = ((-10.0, 0.0, 1.0), (0.01, 0.0, 1.0), (10.0, 100.0, 1.0),
                 (float('nan'), 0.0, 1.0), (float('inf'), 0.0, 1.0))
        self.assertEqual(self.run_fusion(points=self.points+extra), self.run_fusion())

    def test_range_gates_are_in_base_frame(self):
        result = self.run_fusion(policy=replace(self.policy, max_range=5.0))
        self.assertFalse(result.complete)
        result = self.run_fusion(policy=replace(self.policy, min_range=15.0))
        self.assertFalse(result.complete)

    def test_missing_input_is_not_successful_empty(self):
        for field in ('detections', 'points', 'camera', 'lidar_to_base', 'base_to_optical', 'ground'):
            with self.subTest(field=field):
                result = self.run_fusion(**{field: None})
                self.assertFalse(result.valid or result.complete)
                self.assertEqual(result.reason, 'INPUT_NOT_RECEIVED')

    def test_received_empty_detections_differ_from_unresolved_box(self):
        result = self.run_fusion(detections=(), points=())
        self.assertTrue(result.valid and result.complete)
        self.assertEqual(result.estimates, ())
        result = self.run_fusion(points=())
        self.assertTrue(result.valid)
        self.assertFalse(result.complete)
        self.assertEqual(len(result.estimates), 1)
        self.assertIsNone(result.estimates[0].range_base)

    def test_duplicate_points_cannot_inflate_support(self):
        result = self.run_fusion(points=(self.points[0],)*10)
        self.assertFalse(result.complete)
        self.assertEqual(result.estimates[0].reason, 'INSUFFICIENT_POINTS')

    def test_isolated_depth_outlier_does_not_move_median(self):
        self.assertEqual(self.run_fusion(points=self.points+((30.0, 0.0, 1.0),)), self.run_fusion())

    def test_competing_supported_depths_remain_unknown(self):
        extra = tuple((x+10.0, y, z) for x, y, z in self.points)
        result = self.run_fusion(points=self.points+extra)
        self.assertEqual(result.estimates[0].reason, 'AMBIGUOUS_DEPTH')
        self.assertFalse(result.complete)

    def test_connected_but_wide_depth_is_not_precise(self):
        result = self.run_fusion(points=((10.0, 0.0, 1.0), (10.6, 0.0, 1.0), (11.2, 0.0, 1.0)))
        self.assertEqual(result.estimates[0].reason, 'DEPTH_SPREAD_TOO_LARGE')
        self.assertIsNone(result.estimates[0].range_base)

    def test_overlapping_boxes_do_not_reuse_the_same_points(self):
        result = self.run_fusion(detections=(self.box, self.box))
        self.assertFalse(result.complete)
        self.assertEqual([e.reason for e in result.estimates], ['OVERLAPPING_BOXES']*2)

    def test_invalid_detection_metadata_is_not_normal(self):
        for box in (replace(self.box, score=float('nan')), replace(self.box, score=1.1),
                    replace(self.box, class_name=''), replace(self.box, xmin=-1.0),
                    replace(self.box, xmax=300.0), replace(self.box, ymax=500.0)):
            self.assertFalse(self.run_fusion(detections=(box,)).valid)

    def test_camera_requires_valid_undistorted_calibration(self):
        for camera in (replace(self.camera, fx=0.0), replace(self.camera, width=0),
                       replace(self.camera, cx=float('nan')), replace(self.camera, distortion=(0.1,)*5),
                       replace(self.camera, distortion=())):
            self.assertFalse(self.run_fusion(camera=camera).valid)

    def test_transforms_require_right_handed_rigid_rotation(self):
        transforms = (replace(self.lidar, source='map'),
            replace(self.lidar, rotation=((-1.0, 0.0, 0.0), self.identity[1], self.identity[2])),
            replace(self.lidar, rotation=((2.0, 0.0, 0.0), self.identity[1], self.identity[2])),
            replace(self.lidar, translation=(float('nan'), 0.0, 0.0)))
        for transform in transforms:
            self.assertFalse(self.run_fusion(lidar_to_base=transform).valid)

    def test_invalid_policy_ground_and_point_layout(self):
        for policy in (replace(self.policy, min_points=0), replace(self.policy, cluster_gap=0.0),
                       replace(self.policy, max_range=0.1), replace(self.policy, min_points=True),
                       replace(self.policy, max_range=10**1000)):
            with self.assertRaises(ValueError):
                self.run_fusion(policy=policy)
        for ground in (Plane((0.0, 0.0, -1.0), 0.0), Plane((0.0, 0.0, 2.0), 0.0)):
            self.assertFalse(self.run_fusion(ground=ground).valid)
        self.assertFalse(self.run_fusion(points=((1.0, 2.0),)).valid)

    def test_partial_results_preserve_low_score_and_do_not_mutate_inputs(self):
        boxes = [replace(self.box, score=0.1), replace(self.box, xmin=400.0, xmax=420.0)]
        points = [list(point) for point in self.points]
        before = deepcopy((boxes, points))
        result = self.run_fusion(detections=boxes, points=points)
        self.assertEqual((boxes, points), before)
        self.assertFalse(result.complete)
        self.assertEqual((result.estimates[0].score, result.estimates[0].num_points), (0.1, 3))
        self.assertIsNone(result.estimates[1].range_base)


if __name__ == '__main__':
    unittest.main()
