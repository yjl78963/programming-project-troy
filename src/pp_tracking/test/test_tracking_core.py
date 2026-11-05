"""Synthetic map bottom-center inputs; not measured sensor tracking accuracy."""

from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pp_tracking.tracking_core import Observation, Policy, Tracker


class TrackingTest(unittest.TestCase):
    policy = Policy(0.25, 5.0, 0.01, 0.25, 2, 0.5, 0.5, 3, 64)

    def setUp(self):
        self.core = Tracker(self.policy)

    @staticmethod
    def obs(x=0.0, y=0.0, *, confidence=0.9, points=5, label='person'):
        return Observation(label, (float(x), float(y), 0.0), confidence, points)

    def step(self, tick, observations, ns=None, **changes):
        args = dict(frame_id='map', position_reference='bottom_center')
        args.update(changes)
        return self.core.update(tick, 100_000_000_000+tick*100_000_000 if ns is None else ns,
                                observations, **args)

    def test_first_observation_has_id_but_unknown_velocity(self):
        result = self.step(1, [self.obs()])
        track, = result.tracks
        self.assertTrue(result.valid and track.observed)
        self.assertEqual((track.track_id, track.age, track.consecutive_hits), (1, 1, 1))
        self.assertIsNone(track.velocity)
        self.assertFalse(track.reliable)

    def test_two_real_observations_estimate_map_velocity(self):
        self.step(1, [self.obs()])
        track, = self.step(2, [self.obs(0.2, 0.1)]).tracks
        self.assertEqual(track.track_id, 1)
        self.assertAlmostEqual(track.velocity[0], 2.0)
        self.assertAlmostEqual(track.velocity[1], 1.0)
        self.assertTrue(track.reliable)

    def test_velocity_uses_timestamps_not_assumed_tick_rate(self):
        self.step(1, [self.obs()], ns=100_000_000_000)
        track, = self.step(2, [self.obs(0.2)], ns=100_200_000_000).tracks
        self.assertAlmostEqual(track.velocity[0], 1.0)

    def test_stationary_map_point_has_zero_velocity(self):
        self.step(1, [self.obs(10.0, 3.0)])
        track, = self.step(2, [self.obs(10.0, 3.0)]).tracks
        self.assertEqual(track.velocity, (0.0, 0.0, 0.0))
        self.assertTrue(track.reliable)

    def test_input_order_does_not_swap_distinct_ids(self):
        self.step(1, [self.obs(10.0), self.obs()])
        result = self.step(2, [self.obs(10.2), self.obs(0.1)])
        self.assertEqual([t.track_id for t in result.tracks], [1, 2])
        self.assertEqual([t.position[0] for t in result.tracks], [0.1, 10.2])

    def test_exact_duplicate_does_not_increment_age_or_hits(self):
        result = self.step(1, [self.obs()])
        self.assertIs(self.step(1, [self.obs()]), result)
        self.assertEqual(result.tracks[0].consecutive_hits, 1)

    def test_conflicting_duplicate_breaks_velocity_evidence(self):
        self.step(1, [self.obs()])
        self.assertFalse(self.step(1, [self.obs(0.1)]).valid)
        self.assertFalse(self.step(1, [self.obs()]).valid)
        track, = self.step(2, [self.obs(0.1)]).tracks
        self.assertIsNone(track.velocity)

    def test_low_quality_needs_two_new_strong_hits(self):
        self.step(1, [self.obs()])
        track, = self.step(2, [self.obs(0.1, confidence=0.1)]).tracks
        self.assertFalse(track.reliable)
        self.assertEqual(track.confidence, 0.1)
        self.assertIsNone(self.step(3, [self.obs(0.2)]).tracks[0].velocity)
        self.assertTrue(self.step(4, [self.obs(0.3)]).tracks[0].reliable)

    def test_missing_and_received_empty_are_different(self):
        self.assertFalse(self.step(1, None).valid)
        self.assertTrue(self.step(2, []).valid)
        self.step(3, [self.obs()])
        track, = self.step(4, []).tracks
        self.assertFalse(track.observed or track.reliable)
        self.assertEqual((track.missed_ticks, track.num_points), (1, 0))
        self.assertIsNone(track.velocity)

    def test_reacquisition_and_skipped_ticks_do_not_invent_velocity(self):
        self.step(1, [self.obs()])
        self.step(2, [])
        result = self.step(3, [self.obs(0.2)])
        track, = [t for t in result.tracks if t.observed]
        self.assertEqual((track.track_id, track.age), (2, 1))
        self.assertFalse(result.tracks[0].observed)
        self.assertIsNone(track.velocity)
        self.assertTrue(self.step(4, [self.obs(0.3)]).tracks[0].reliable)
        track, = [t for t in self.step(6, [self.obs(0.4)]).tracks if t.observed]
        self.assertEqual(track.track_id, 3)
        self.assertIsNone(track.velocity)

    def test_expired_track_id_is_retired_and_never_reused(self):
        self.step(1, [self.obs()])
        result = self.step(4, [self.obs()])
        self.assertEqual((result.retired_ids, result.tracks[0].track_id), ((1,), 2))
        self.core.reset()
        first = self.step(1, [self.obs()], ns=100_000_000_000)
        result = self.step(2, [self.obs()], ns=101_000_000_000)
        self.assertEqual(result.retired_ids, (first.tracks[0].track_id,))

    def test_two_tracks_competing_for_one_observation_are_unknown(self):
        self.step(1, [self.obs(), self.obs(1.0)])
        result = self.step(2, [self.obs(0.5)])
        self.assertEqual(result.reason, 'AMBIGUOUS_ASSOCIATION')
        self.assertFalse(result.valid or any(t.observed for t in result.tracks))
        self.assertEqual([t.position[0] for t in result.tracks], [0.0, 1.0])

    def test_one_track_competing_for_two_observations_is_unknown(self):
        self.step(1, [self.obs()])
        result = self.step(2, [self.obs(-0.1), self.obs(0.1)])
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'AMBIGUOUS_ASSOCIATION')
        self.core.reset()
        self.assertEqual(self.step(1, [self.obs()]).tracks[0].track_id, 2)

    def test_speed_outlier_and_bad_dt_remain_unconfirmed(self):
        self.step(1, [self.obs()], ns=100_000_000_000)
        track, = self.step(2, [self.obs(0.2)], ns=100_010_000_000).tracks
        self.assertEqual(track.track_id, 1)
        self.assertIsNone(track.velocity)
        for dt in (1_000_000, 400_000_000):
            self.core = Tracker(self.policy)
            self.step(1, [self.obs()], ns=100_000_000_000)
            track, = self.step(2, [self.obs()], ns=100_000_000_000+dt).tracks
            self.assertIsNone(track.velocity)

    def test_invalid_observation_and_duplicate_detection_do_not_commit(self):
        self.step(1, [self.obs()])
        bad = (replace(self.obs(), position=(float('nan'), 0.0, 0.0)),
               replace(self.obs(), confidence=1.1), replace(self.obs(), num_points=-1),
               replace(self.obs(), position=(1.0,)), replace(self.obs(), class_name=''))
        for tick, observation in enumerate(bad, 2):
            result = self.step(tick, [observation])
            self.assertFalse(result.valid)
            self.assertEqual(result.tracks[0].position, (0.0, 0.0, 0.0))
        self.assertFalse(self.step(7, [self.obs(), self.obs()]).valid)

    def test_clock_rollback_requires_reset_and_frozen_clock_is_invalid(self):
        self.step(10, [self.obs()])
        self.assertFalse(self.step(1, [self.obs()]).valid)
        self.assertEqual(self.step(11, [self.obs()]).reason, 'SESSION_RESET_REQUIRED')
        self.core.reset()
        track, = self.step(1, [self.obs()], ns=100_000_000_000).tracks
        self.assertEqual(track.track_id, 2)
        self.assertFalse(self.step(2, [self.obs()], ns=100_000_000_000).valid)
        self.assertIsNone(self.step(3, [self.obs()], ns=100_100_000_000).tracks[0].velocity)

    def test_capacity_and_uint32_id_exhaustion_do_not_partially_update(self):
        self.core = Tracker(replace(self.policy, max_tracks=1))
        self.step(1, [self.obs()])
        result = self.step(2, [self.obs(0.1), self.obs(10.0)])
        self.assertFalse(result.valid)
        self.assertEqual(result.tracks[0].position, (0.0, 0.0, 0.0))
        self.core.reset()
        self.assertEqual(self.step(1, [self.obs()]).tracks[0].track_id, 2)
        self.core = Tracker(self.policy, first_track_id=2**32-1)
        self.step(1, [self.obs()])
        result = self.step(2, [self.obs(), self.obs(10.0)])
        self.assertEqual(result.reason, 'TRACK_ID_EXHAUSTED')

    def test_invalid_configuration_and_frame_keys(self):
        for policy in (replace(self.policy, min_dt=0.0), replace(self.policy, max_speed=-1.0),
                       replace(self.policy, max_tracks=0), replace(self.policy, max_gap_ticks=True)):
            with self.assertRaises(ValueError):
                Tracker(policy)
        for tick, stamp in ((True, 1), (-1, 1), (1, 0), (2**64, 1)):
            self.assertFalse(self.core.update(tick, stamp, [], frame_id='map',
                                             position_reference='bottom_center').valid)

    def test_support_points_and_wrong_frames_are_not_bottom_centers(self):
        result = self.step(1, [self.obs()], frame_id='base_link', position_reference='support_point')
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'POSITION_PROVENANCE_UNCONFIRMED')
        self.assertFalse(self.step(2, [self.obs()], position_reference='support_point').valid)

    def test_class_change_gets_new_id_and_inputs_are_unchanged(self):
        observations = [self.obs()]
        original = deepcopy(observations)
        self.step(1, observations)
        self.assertEqual(observations, original)
        result = self.step(2, [self.obs(label='car')])
        self.assertEqual([(t.track_id, t.observed) for t in result.tracks], [(1, False), (2, True)])


if __name__ == '__main__':
    unittest.main()
