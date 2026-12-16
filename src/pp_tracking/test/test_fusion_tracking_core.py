"""Synthetic feet/ground assumptions, not actual visibility or localization accuracy."""

from copy import deepcopy
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_tracking.fusion_distance_core import Camera, Detection, Plane, Transform, Policy as DistancePolicy
from pp_tracking.tracking_core import Policy as TrackingPolicy
from pp_tracking.fusion_tracking_core import Frame, FootEvidence, PositionPolicy, FusionTracking


class FusionTrackingTest(unittest.TestCase):
    camera = Camera(640, 480, 100.0, 100.0, 320.0, 240.0, (0.0,)*5)
    identity = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    lidar = Transform('lidar_top', 'base_link', identity, (0.0, 0.0, 0.0))
    optical = Transform('base_link', 'camera_front_optical',
        ((0.0, -1.0, 0.0), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0)), (0.0, 1.5, 0.0))
    map_tf = Transform('base_link', 'map', identity, (100.0, 20.0, 0.0))
    distance_policy = DistancePolicy(0.5, 50.0, 0.2, 3.0, 3, 0.75, 0.5, 0.05)
    position_policy = PositionPolicy(0.5, 50.0, 0.01)
    tracking_policy = TrackingPolicy(0.25, 5.0, 0.01, 0.25, 2, 0.5, 0.5, 3, 64)

    def setUp(self):
        self.core = FusionTracking(self.distance_policy, self.position_policy, self.tracking_policy)

    def inputs(self, tick=1, x=10.0, map_tf=None):
        stamp = 100_000_000_000+tick*100_000_000
        def frame(name, data):
            return Frame(tick, stamp, name, data)
        box = Detection('person', 0.9, 305.0, 235.0, 335.0, 240.0+150.0/x)
        return dict(ego=frame('map', self.map_tf if map_tf is None else map_tf),
            detections=frame('camera_front_optical', [box]),
            points=frame('lidar_top', [(x-0.1, -0.1, 1.0), (x, 0.0, 1.0), (x+0.1, 0.1, 1.0)]),
            ground=frame('base_link', Plane((0.0, 0.0, 1.0), 0.0)),
            feet=frame('camera_front_optical', [FootEvidence(True, True)]),
            camera=self.camera, lidar_to_base=self.lidar, base_to_optical=self.optical)

    def test_ground_projection_is_not_the_lidar_surface_point(self):
        result = self.core.update(**self.inputs())
        self.assertTrue(result.valid and result.positions_complete)
        self.assertEqual(result.observations[0].position, (110.0, 20.0, 0.0))
        self.assertIsNone(result.tracking.tracks[0].velocity)

    def test_distance_position_and_tracking_work_together(self):
        self.core.update(**self.inputs())
        result = self.core.update(**self.inputs(2, 10.2))
        track, = result.tracking.tracks
        self.assertTrue(result.valid and track.reliable)
        self.assertEqual(track.track_id, 1)
        self.assertAlmostEqual(track.velocity[0], 2.0)

    def test_moving_ego_does_not_move_a_stationary_map_person(self):
        self.core.update(**self.inputs())
        shifted = replace(self.map_tf, translation=(100.2, 20.0, 0.0))
        result = self.core.update(**self.inputs(2, 9.8, shifted))
        track, = result.tracking.tracks
        self.assertAlmostEqual(track.position[0], 110.0)
        self.assertAlmostEqual(track.velocity[0], 0.0, places=10)

    def test_map_rotation_and_vertical_translation_are_applied(self):
        tf = replace(self.map_tf, rotation=((0.0, -1.0, 0.0),
            (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)), translation=(100.0, 20.0, 5.0))
        result = self.core.update(**self.inputs(map_tf=tf))
        self.assertEqual(result.observations[0].position, (100.0, 30.0, 5.0))

    def test_lidar_mount_height_is_not_treated_as_ground(self):
        args = self.inputs()
        args['lidar_to_base'] = replace(self.lidar, translation=(0.0, 0.0, 2.0))
        args['points'] = replace(args['points'], data=[(x, y, z-2.0) for x, y, z in args['points'].data])
        self.assertEqual(self.core.update(**args).observations[0].position, (110.0, 20.0, 0.0))
        self.setUp()
        args = self.inputs()
        args['base_to_optical'] = replace(self.optical, translation=(0.0, 1.5, -1.0))
        args['detections'] = replace(args['detections'], data=[replace(args['detections'].data[0], ymax=240.0+150.0/9.0)])
        position = self.core.update(**args).observations[0].position
        self.assertAlmostEqual(position[0], 110.0)
        self.assertAlmostEqual(position[2], 0.0)

    def test_explicit_sloped_ground_is_used(self):
        args = self.inputs()
        scale = math.sqrt(1.01)
        args['ground'] = replace(args['ground'], data=Plane((-0.1/scale, 0.0, 1.0/scale), 0.0))
        args['detections'] = replace(args['detections'], data=[replace(args['detections'].data[0], ymax=245.0)])
        args['points'] = replace(args['points'], data=[(x, y, 1.4) for x, y, _ in args['points'].data])
        result = self.core.update(**args)
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.observations[0].position[2], 1.0)

    def test_unknown_feet_or_ground_contact_never_defaults_true(self):
        for evidence in (FootEvidence(None, True), FootEvidence(True, None), FootEvidence(False, True)):
            args = self.inputs()
            args['feet'] = replace(args['feet'], data=[evidence])
            result = self.core.update(**args)
            self.assertFalse(result.valid or result.positions_complete)
            self.assertEqual(result.issues, ((0, 'FOOT_MODEL_UNCONFIRMED'),))

    def test_missing_required_frames_do_not_become_empty(self):
        for name in ('ego', 'detections', 'points', 'ground', 'feet'):
            args = self.inputs()
            args[name] = None
            self.assertFalse(self.core.update(**args).valid)

    def test_tick_stamp_and_frame_mismatches_are_rejected(self):
        for name in ('detections', 'points', 'ground', 'feet'):
            for changes in ({'tick': 99}, {'stamp_ns': 1}, {'frame_id': 'wrong'}):
                args = self.inputs()
                args[name] = replace(args[name], **changes)
                self.assertFalse(self.core.update(**args).valid)

    def test_received_empty_input_is_distinct_from_missing(self):
        args = self.inputs()
        for name in ('detections', 'points', 'feet'):
            args[name] = replace(args[name], data=[])
        result = self.core.update(**args)
        self.assertTrue(result.valid and result.positions_complete)
        self.assertEqual(result.tracking.tracks, ())

    def test_insufficient_lidar_support_stays_unknown(self):
        args = self.inputs()
        args['points'] = replace(args['points'], data=[])
        result = self.core.update(**args)
        self.assertFalse(result.valid)
        self.assertEqual(result.issues, ((0, 'INSUFFICIENT_POINTS'),))

    def test_partial_positions_are_diagnostic_only(self):
        args = self.inputs()
        boxes = args['detections'].data+[replace(args['detections'].data[0], xmin=400.0, xmax=420.0)]
        args['detections'] = replace(args['detections'], data=boxes)
        args['feet'] = replace(args['feet'], data=[FootEvidence(True, True)]*2)
        result = self.core.update(**args)
        self.assertFalse(result.valid or result.tracking.valid)
        self.assertEqual(result.observations, ())
        self.assertEqual(len(result.diagnostic_observations), 1)
        self.assertEqual(result.tracking.tracks, ())

    def test_unsupported_class_does_not_disappear_as_empty(self):
        args = self.inputs()
        args['detections'] = replace(args['detections'], data=[replace(args['detections'].data[0], class_name='car')])
        result = self.core.update(**args)
        self.assertEqual(result.issues, ((0, 'CLASS_NOT_SUPPORTED'),))
        self.assertFalse(result.valid)

    def test_clipped_feet_or_sides_are_not_confirmed_centers(self):
        for changes in ({'ymax': 480.0}, {'xmin': 0.0}):
            args = self.inputs()
            args['detections'] = replace(args['detections'], data=[replace(args['detections'].data[0], **changes)])
            self.assertEqual(self.core.update(**args).issues, ((0, 'TRUNCATED_BOX'),))

    def test_horizon_depth_disagreement_and_range_are_rejected(self):
        args = self.inputs()
        args['detections'] = replace(args['detections'], data=[replace(args['detections'].data[0], ymax=250.0)])
        self.assertEqual(self.core.update(**args).issues, ((0, 'LIDAR_DEPTH_DISAGREEMENT'),))
        args['detections'] = replace(args['detections'], data=[replace(args['detections'].data[0], ymin=230.0, ymax=240.0)])
        args['points'] = replace(args['points'], data=[(x, y, 2.0) for x, y, _ in args['points'].data])
        self.assertEqual(self.core.update(**args).issues, ((0, 'GROUND_RAY_UNCONFIRMED'),))
        self.core = FusionTracking(self.distance_policy, replace(self.position_policy, max_range=5.0), self.tracking_policy)
        self.assertEqual(self.core.update(**self.inputs()).issues, ((0, 'POSITION_RANGE_INVALID'),))

    def test_invalid_transform_calibration_and_evidence_are_rejected(self):
        args = self.inputs()
        args['ego'] = replace(args['ego'], data=replace(self.map_tf, target='base_link'))
        self.assertFalse(self.core.update(**args).valid)
        args = self.inputs()
        args['camera'] = replace(self.camera, fx=0.0)
        self.assertFalse(self.core.update(**args).valid)
        args = self.inputs()
        args['feet'] = replace(args['feet'], data=[FootEvidence(1, True)])
        self.assertFalse(self.core.update(**args).valid)

    def test_low_confidence_is_preserved_for_tracking(self):
        args = self.inputs()
        args['detections'] = replace(args['detections'], data=[replace(args['detections'].data[0], score=0.1)])
        result = self.core.update(**args)
        self.assertTrue(result.valid)
        self.assertEqual(result.tracking.tracks[0].confidence, 0.1)
        self.assertFalse(result.tracking.tracks[0].reliable)

    def test_duplicate_and_conflicting_frames_do_not_add_evidence(self):
        first = self.core.update(**self.inputs())
        duplicate = self.core.update(**self.inputs())
        self.assertIs(first.tracking, duplicate.tracking)
        changed = self.core.update(**self.inputs(x=10.1))
        self.assertFalse(changed.valid)

    def test_unknown_frame_breaks_continuity_without_fabricating_tracks(self):
        self.core.update(**self.inputs())
        args = self.inputs(2)
        args['feet'] = replace(args['feet'], data=[FootEvidence(None, None)])
        self.assertFalse(self.core.update(**args).valid)
        result = self.core.update(**self.inputs(3))
        observed = [t for t in result.tracking.tracks if t.observed]
        self.assertEqual(observed[0].track_id, 2)
        self.assertIsNone(observed[0].velocity)

    def test_configuration_and_input_immutability(self):
        for policy in (replace(self.position_policy, max_depth_error=-1.0),
                       replace(self.position_policy, min_ray_slope=0.0)):
            with self.assertRaises(ValueError):
                FusionTracking(self.distance_policy, policy, self.tracking_policy)
        args = self.inputs()
        before = deepcopy(args)
        self.core.update(**args)
        self.assertEqual(args, before)


if __name__ == '__main__':
    unittest.main()
